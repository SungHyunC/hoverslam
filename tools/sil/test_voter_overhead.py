"""Unit tests of tools/sil/voter_overhead.py's figures and report (no flights).

    python3 -m unittest discover -s tools/sil -p test_voter_overhead.py -v
"""

from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import voter_overhead as vo  # noqa: E402


def link(median: int, p99: int, mx: int) -> dict:
    return {"median_round_trip_us": median, "p99_round_trip_us": p99, "max_round_trip_us": mx,
            "round_trips_over_2ms": 1, "commands_received": 3700, "deadline_misses": 0, "failures": []}


def row(seed: int, simplex: tuple, triplex: tuple, answers=None, execs=None) -> dict:
    t = {**link(*triplex), "answer_max_us": answers or [], "replica_exec_max_us": execs or []}
    return vo.derive({"seed": seed, "simplex": {**link(*simplex), "exec_max_us": 120},
                      "triplex": t, "managed": {**link(*simplex), "exec_max_us": 200}})


def log(exec_max: int) -> str:
    return ("hs-fsw: exit 0, final mode LANDED\n  cycles 3715, exec time mean 54.0 us, p50 <= 54 us, "
            f"p99 <= 86 us, p99.9 <= 93 us, max {exec_max} us, overruns 0\n")


class FiguresTest(unittest.TestCase):
    def test_worst_against_the_simplex_median(self):
        # The difference of the maxima understates the worst triplex cycle: a simplex flight
        # with its own slow cycle (1205 us) takes it off.
        r = row(10, (121, 190, 1205), (288, 473, 3724))
        self.assertEqual(r["added_max_us"], 2519)
        self.assertEqual(r["worst_over_simplex_median_us"], 3603)
        self.assertEqual((r["added_median_us"], r["added_p99_us"]), (167, 283))

    def test_report_names_each_figure(self):
        rows = [row(1, (95, 145, 336), (232, 305, 2742), [2672, 2708, 2688], [113, 86, 162]),
                row(10, (121, 190, 1205), (288, 473, 3724), [3605, 3593, 3636], [1047, 1043, 164])]
        text = "\n".join(vo.report_lines(rows, "cmd", "4 logical CPUs"))
        self.assertIn("Worst triplex round trip: 3724 us (seed 10), 3603 us over that seed's simplex median.", text)
        self.assertIn("largest answers: 3593 to 3636 us; each replica's own largest cycle at most 1047 us; "
                      "every channel late while no replica's own cycle was: a host delay.", text)
        self.assertIn("Difference of the maxima (triplex max minus simplex max of the same seed): largest 2519 us "
                      "(seed 10).", text)
        self.assertIn("host: 4 logical CPUs.", text)
        self.assertIn("| 3605 / 3593 / 3636 | 1047 / 1043 / 164 |", text)

    def test_one_slow_replica_is_not_called_a_host_delay(self):
        rows = [row(5, (136, 202, 671), (251, 387, 7454), [7454, 7060, 7148], [7330, 100, 99])]
        text = "\n".join(vo.report_lines(rows, "cmd", "4 logical CPUs"))
        self.assertIn("each replica's own largest cycle at most 7330 us.", text)
        self.assertNotIn("host delay", text)

    def test_replicas_of_a_flight(self):
        with tempfile.TemporaryDirectory() as d:
            run = Path(d)
            chans = [{"channel": c, "answer_time_max_us": a} for c, a in (("A", 3605), ("B", 3593), ("C", 3636))]
            (run / "voter.json").write_text(json.dumps({"channels": chans}), encoding="utf-8")
            for c, e in (("A", 1047), ("B", 1043), ("C", 164)):
                (run / f"replica-{c}.log").write_text(log(e), encoding="utf-8")
            self.assertEqual(vo.replicas_of(run), {"answer_max_us": [3605, 3593, 3636],
                                                   "replica_exec_max_us": [1047, 1043, 164]})


if __name__ == "__main__":
    unittest.main()
