"""Unit tests of sil_triplex.py's plan and gates (no processes are started)."""

from __future__ import annotations

import copy
import sys
import tempfile
import unittest
from pathlib import Path
from typing import Any

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sil_triplex as st  # noqa: E402


def channel(name: str, state: str = "LIVE", fault: str = "-") -> dict[str, Any]:
    return {"channel": name, "state": state, "fault": fault, "isolated_tick": 0, "omissions": 0,
            "retransmissions": 0, "answer_time_max_us": 5000, "planner_wait_max_us": 40000}


def voter(**over: Any) -> dict[str, Any]:
    v: dict[str, Any] = {
        "votes": 100, "results": {"UNANIMOUS": 100, "MAJORITY": 0, "DUPLEX_AGREE": 0, "SINGLE": 0,
                                  "NO_MAJORITY": 0},
        "last_vote": "UNANIMOUS", "host_overruns": 0, "deadline_misses": 0, "downlinks_identical": True,
        "ground_command_answers": 0, "stamps_command": 0,
        "channels": [channel("A"), channel("B"), channel("C")],
    }
    v.update(over)
    return v


class SilTriplexTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = Path(tempfile.mkdtemp())
        for key in ("simplex-seed-1", "triplex-seed-1", "X1"):
            (self.tmp / key / "sim").mkdir(parents=True)
            (self.tmp / key / "sim" / "truth.csv").write_text("t,x\n0,1\n")

    def record(self, v: dict[str, Any]) -> dict[str, Any]:
        return {"sim_exit": 0, "fsw_exit": 0, "sim_pass": True, "voter": v}

    def test_plan_flies_references_then_triplex_then_cases(self) -> None:
        flights = st.plan([1, 2], st.channel_cases())
        self.assertEqual([f.key for f in flights[:4]],
                         ["simplex-seed-1", "simplex-seed-2", "triplex-seed-1", "triplex-seed-2"])
        self.assertTrue(all(f.seed == 1 for f in flights[4:]))
        self.assertEqual({f.case.name for f in flights[4:] if f.case},
                         {"X1", "X2", "X3-nav_state", "X3-nav_covariance", "X3-backup_estimator",
                          "X3-controller", "X3-guidance", "X4a", "X4b", "X4c", "X5", "X7", "RT"})
        self.assertEqual(st.parse_seeds("1-3,7"), [1, 2, 3, 7])

    def test_fault_free_passes_and_each_gate_bites(self) -> None:
        flight = st.Flight("triplex-seed-1", 1, True)
        self.assertEqual(st.score(flight, self.record(voter()), self.tmp), [])
        bad = voter(results={"UNANIMOUS": 99, "MAJORITY": 1})
        self.assertIn("votes 100, UNANIMOUS 99", st.score(flight, self.record(bad), self.tmp))
        self.assertIn("replica downlinks differ",
                      st.score(flight, self.record(voter(downlinks_identical=False)), self.tmp))
        slow = voter()
        slow["channels"][1]["answer_time_max_us"] = 100_000
        self.assertEqual(st.score(flight, self.record(slow), self.tmp), ["B: answer time 100000 us >= 100000"])
        self.assertIn("2 deadline misses, only 1 host overruns",
                      st.score(flight, self.record(voter(deadline_misses=2, host_overruns=1)), self.tmp))
        (self.tmp / "triplex-seed-1" / "sim" / "truth.csv").write_text("t,x\n0,2\n")
        self.assertIn("truth.csv differs from the simplex flight",
                      st.score(flight, self.record(voter()), self.tmp))

    def test_real_time_gates_the_landing_and_isolation_not_the_host(self) -> None:
        rt = next(c for c in st.channel_cases() if c.name == "RT")
        flight = st.Flight("RT", 1, True, rt)
        # Late answers, misses with a live answer, MAJORITY votes, a different truth.csv: reported.
        host = voter(results={"UNANIMOUS": 90, "MAJORITY": 10}, deadline_misses=3, host_overruns=1)
        host["channels"][2]["answer_time_max_us"] = 150_000
        host["channels"][2]["planner_wait_max_us"] = 1_500_000
        self.assertEqual(st.score(flight, self.record(host), self.tmp), [])
        lost = voter()
        lost["channels"][2] = channel("C", "ISOLATED", "OMISSION")
        self.assertEqual(st.score(flight, self.record(lost), self.tmp), ["C: ISOLATED OMISSION, expected LIVE"])
        self.assertEqual(st.score(flight, self.record(voter(downlinks_identical=False)), self.tmp),
                         ["replica downlinks differ"])
        crashed = self.record(voter())
        crashed["sim_pass"], crashed["sim_failed"] = False, ["landed"]
        self.assertEqual(st.score(flight, crashed, self.tmp), ["simulator verdict: landed false"])

    def test_x3_flips_the_word_hs_fsw_names(self) -> None:
        words = {region: 10 + i for i, region in enumerate(st.FLIP_FIELD)}
        for region, word in words.items():
            case = next(c for c in st.channel_cases(words) if c.name == f"X3-{region}")
            self.assertIn(f"C:bitflip:{st.T_DIVERT}:{region}:{word}:{st.FLIP_BIT}", case.voter_args)
            self.assertIn(st.FLIP_FIELD[region], case.title)

    def test_isolation_must_match_the_case(self) -> None:
        x1 = next(c for c in st.channel_cases() if c.name == "X1")
        flight = st.Flight("X1", 1, True, x1)
        ok = voter(results={"UNANIMOUS": 50, "DUPLEX_AGREE": 50}, last_vote="DUPLEX_AGREE",
                   downlinks_identical=False)
        ok["channels"][1] = channel("B", "ISOLATED", "EXITED")
        self.assertEqual(st.score(flight, self.record(ok), self.tmp), [])
        wrong = copy.deepcopy(ok)
        wrong["channels"][1]["fault"] = "OMISSION"
        self.assertEqual(st.score(flight, self.record(wrong), self.tmp),
                         ["B: ISOLATED OMISSION, expected ['EXITED']"])
        extra = copy.deepcopy(ok)
        extra["channels"][2] = channel("C", "ISOLATED", "MISCOMPARE")
        self.assertEqual(st.score(flight, self.record(extra), self.tmp), ["C: ISOLATED MISCOMPARE, expected LIVE"])
        self.assertEqual(st.score(flight, self.record(voter()), self.tmp),
                         ["B: LIVE -, expected ['EXITED']"])


if __name__ == "__main__":
    unittest.main()
