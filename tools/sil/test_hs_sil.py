"""Unit tests for hs_sil.py: python3 -m unittest discover -s tools/sil -v

The process tests use small stand-in executables for hs-fsw and hs-sim, so they
run in a second without building anything; the real pair is exercised by
scripts/sil.sh in the sil-hover CI job.
"""

from __future__ import annotations

import io
import json
import os
import stat
import sys
import tempfile
import textwrap
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hs_sil  # noqa: E402

REPO = Path(__file__).resolve().parents[2]

# Verbatim tail of a real `hs-fsw --sequence config/sequences/hover_demo.toml` run.
FSW_STDOUT = """\
hs-fsw 0.2.0 protocol 1 schema 0xc7b1bb89d0c1c437
vehicle hopper-1: dry 800 kg, propellant 400 kg, max thrust 20000 N
sequence: 2 commands, port base 48100
waiting for SimHello on 127.0.0.1:48100
hs-fsw: exit 0, final mode LANDED
  cycles 3919, exec time mean 28.7 us, p50 <= 28 us, p99 <= 46 us, p99.9 <= 109 us, max 215 us, overruns 0
  telemetry 1960, events 12, commands 0, decode errors 0, duplicate frames 0, stale 0, gaps 0, events dropped 0
"""


def summary(passed: bool = True, **flags: bool) -> dict:
    verdict = {"vehicle_intact": True, "touchdown_ok": True, "landing_position_ok": True, "hover_ok": True}
    verdict.update(flags)
    verdict["pass"] = passed and all(verdict.values())
    return {
        "end": {"kind": "landed"},
        "sim_time_s": 39.19,
        "wall_time_s": 0.35,
        "flight": {
            "max_altitude_m": 20.01,
            "hover_error_all": {"max_abs_m": 0.057},
            "hover_error_settled": {"max_abs_m": 0.048, "rms_m": 0.015},
            "hover_max_horizontal_drift_m": 0.076,
        },
        "touchdown": {
            "vertical_speed_mps": 0.509,
            "lateral_speed_mps": 0.028,
            "tilt_rad": 0.00112,
            "position_error_m": 0.087,
        },
        "touchdown_count": 1,
        "hover_time_s": 10.0,
        "propellant_used_kg": 154.87,
        "clamped_throttle_commands": 0,
        "clamped_gimbal_commands": 0,
        "link": {"retransmissions": 0, "max_round_trip_us": 264},
        "pass": verdict,
    }


class ParseSeeds(unittest.TestCase):
    def test_ranges_and_lists(self) -> None:
        self.assertEqual(hs_sil.parse_seeds("1-3,7, 10-11"), [1, 2, 3, 7, 10, 11])
        self.assertEqual(hs_sil.parse_seeds("42"), [42])

    def test_rejects_bad_input(self) -> None:
        for bad in ("", "3-1", "1,1", "1-3,2", "x", "-1"):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                hs_sil.parse_seeds(bad)


class ParseFswOutput(unittest.TestCase):
    def test_real_output(self) -> None:
        got = hs_sil.parse_fsw_output(FSW_STDOUT)
        self.assertEqual(
            got,
            {
                "exit_code": 0,
                "final_mode": "LANDED",
                "cycles": 3919,
                "exec_mean_us": 28.7,
                "exec_p50_us": 28,
                "exec_p99_us": 46,
                "exec_p999_us": 109,
                "exec_max_us": 215,
                "overruns": 0,
            },
        )

    def test_missing_statistics(self) -> None:
        self.assertIsNone(hs_sil.parse_fsw_output("hs-fsw: exit 3, final mode IDLE\n"))
        self.assertIsNone(hs_sil.parse_fsw_output(""))


class Evaluate(unittest.TestCase):
    spec = hs_sil.RunSpec(seed=7)
    fsw = hs_sil.parse_fsw_output(FSW_STDOUT)

    def test_nominal_pass_with_metrics(self) -> None:
        r = hs_sil.evaluate(self.spec, 0, 0, summary(), self.fsw, hs_sil.Criteria())
        self.assertTrue(r["pass"], r["failures"])
        m = r["metrics"]
        self.assertEqual(m["hover_error_settled_max_m"], 0.048)
        self.assertEqual(m["touchdown_vertical_mps"], 0.509)
        self.assertAlmostEqual(m["touchdown_tilt_deg"], 0.0642, places=4)
        self.assertEqual(m["exec_p999_us"], 109)
        self.assertEqual(m["propellant_used_kg"], 154.87)
        self.assertEqual(r["name"], "seed-0007")

    def test_sim_verdict_flags_fail_the_run(self) -> None:
        r = hs_sil.evaluate(self.spec, 0, 0, summary(hover_ok=False), self.fsw, hs_sil.Criteria())
        self.assertFalse(r["pass"])
        self.assertEqual(r["failures"], ["sim verdict: hover_ok false"])

    def test_overall_verdict_alone_fails_the_run(self) -> None:
        r = hs_sil.evaluate(self.spec, 0, 0, summary(passed=False), self.fsw, hs_sil.Criteria())
        self.assertEqual(r["failures"], ["sim verdict: pass false"])

    def test_exit_codes_and_missing_outputs(self) -> None:
        r = hs_sil.evaluate(self.spec, 4, 4, None, None, hs_sil.Criteria())
        self.assertEqual(
            r["failures"],
            ["hs-sim exit 4", "hs-fsw exit 4", "no summary.json", "no execution-time statistics in hs-fsw output"],
        )
        r = hs_sil.evaluate(self.spec, None, None, summary(), self.fsw, hs_sil.Criteria())
        self.assertEqual(r["failures"], ["hs-sim timed out", "hs-fsw timed out"])

    def test_overrun_limit_is_optional(self) -> None:
        fsw = dict(self.fsw, overruns=2)
        self.assertTrue(hs_sil.evaluate(self.spec, 0, 0, summary(), fsw, hs_sil.Criteria())["pass"])
        r = hs_sil.evaluate(self.spec, 0, 0, summary(), fsw, hs_sil.Criteria(max_overruns=0))
        self.assertEqual(r["failures"], ["2 fsw overruns (limit 0)"])


class AggregateAndReport(unittest.TestCase):
    def test_aggregate_and_markdown(self) -> None:
        fsw = hs_sil.parse_fsw_output(FSW_STDOUT)
        runs = [
            hs_sil.evaluate(hs_sil.RunSpec(1), 0, 0, summary(), fsw, hs_sil.Criteria()),
            hs_sil.evaluate(hs_sil.RunSpec(2), 0, 0, summary(), dict(fsw, exec_max_us=300), hs_sil.Criteria()),
            hs_sil.evaluate(hs_sil.RunSpec(3), 6, 4, None, None, hs_sil.Criteria()),
        ]
        agg = hs_sil.aggregate(runs)
        self.assertEqual((agg["runs"], agg["passed"], agg["failed"]), (3, 2, 1))
        self.assertEqual(agg["stats"]["exec_max_us"], {"n": 2, "min": 215, "median": 257.5, "max": 300})
        report = {
            "config": {"scenario": "s.toml", "sequence": "q.toml", "jobs": 2, "max_overruns": None},
            "wall_time_s": 1.0,
            "aggregate": agg,
            "runs": runs,
        }
        md = hs_sil.render_markdown(report)
        self.assertIn("**2 of 3 runs passed.**", md)
        self.assertIn("| 3 | **FAIL**: hs-sim exit 6; hs-fsw exit 4;", md)
        self.assertIn("| fsw cycle time, max | 215 µs | 258 µs | 300 µs |", md)


FAKE_FSW = """\
#!/usr/bin/env python3
import sys
print(open(sys.argv[0] + ".out").read(), end="")
"""

# Seed 1 passes, 2 fails the hover check, 3 exits 4 without a summary, 4 hangs.
FAKE_SIM = """\
#!/usr/bin/env python3
import json, os, sys, time
args = sys.argv[1:]
seed = int(args[args.index("--seed") + 1])
out = args[args.index("--out-dir") + 1]
template = json.load(open(sys.argv[0] + ".json"))
if seed == 3:
    sys.exit(4)
if seed == 4:
    time.sleep(30)
if seed == 2:
    template["pass"]["hover_ok"] = False
    template["pass"]["pass"] = False
os.makedirs(out, exist_ok=True)
json.dump(template, open(os.path.join(out, "summary.json"), "w"))
"""


@unittest.skipIf(os.name != "posix", "stand-in executables need a POSIX shebang")
class Campaign(unittest.TestCase):
    def test_campaign_against_stand_ins(self) -> None:
        with tempfile.TemporaryDirectory() as tmp_s:
            tmp = Path(tmp_s)
            fsw, sim = tmp / "fake-fsw", tmp / "fake-sim"
            fsw.write_text(FAKE_FSW)
            Path(str(fsw) + ".out").write_text(FSW_STDOUT)
            sim.write_text(FAKE_SIM)
            Path(str(sim) + ".json").write_text(json.dumps(summary()))
            for exe in (fsw, sim):
                exe.chmod(exe.stat().st_mode | stat.S_IXUSR)
            tools = hs_sil.Tools(
                fsw=fsw,
                sim=sim,
                scenario=REPO / "sim/scenarios/hover.toml",
                sequence=REPO / "config/sequences/hover_demo.toml",
                vehicle=REPO / "config/vehicle.toml",
                fsw_config=REPO / "fsw/config/fsw.toml",
            )
            specs = [hs_sil.RunSpec(s, sim_args=("--quiet",)) for s in (1, 2, 3, 4)]
            report = hs_sil.run_campaign(
                specs, tools, tmp / "out", jobs=2, port_base=45000, timeout_s=2.0,
                criteria=hs_sil.Criteria(), log=io.StringIO(),
            )
            by_seed = {r["seed"]: r for r in report["runs"]}
            self.assertEqual([r["seed"] for r in report["runs"]], [1, 2, 3, 4])
            self.assertTrue(by_seed[1]["pass"], by_seed[1]["failures"])
            self.assertEqual(by_seed[2]["failures"], ["sim verdict: hover_ok false"])
            self.assertEqual(by_seed[3]["failures"], ["hs-sim exit 4", "no summary.json"])
            self.assertIn("hs-sim timed out", by_seed[4]["failures"])
            self.assertEqual({r["port_base"] for r in report["runs"]}, {45000, 45200})
            self.assertIn("--quiet", (tmp / "out/seed-0001/commands.txt").read_text())
            self.assertEqual(report["aggregate"]["passed"], 1)

    def test_main_exit_codes(self) -> None:
        self.assertEqual(hs_sil.main(["--fsw", "/nonexistent", "--sim", "/nonexistent"]), hs_sil.EXIT_USAGE)
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(
                hs_sil.main(["--fsw", __file__, "--sim", __file__, "--seeds", "2-1", "--out", tmp]),
                hs_sil.EXIT_USAGE,
            )


if __name__ == "__main__":
    unittest.main()
