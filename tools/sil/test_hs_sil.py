"""Unit tests for hs_sil.py: python3 -m unittest discover -s tools/sil -v

The process tests use small stand-in executables for hs-fsw and hs-sim, so they
run in a second without building anything; the real pair is exercised by
scripts/sil.sh in the sil-hover CI job.
"""

from __future__ import annotations

import contextlib
import dataclasses
import io
import json
import math
import os
import signal
import socket
import struct
import stat
import subprocess
import sys
import tempfile
import threading
import time
import tomllib
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hs_sil  # noqa: E402

REPO = Path(__file__).resolve().parents[2]

# Verbatim tail of a real `hs-fsw --sequence config/sequences/hover_demo.toml` run.
FSW_STDOUT = """\
hs-fsw 0.2.0 protocol 2 schema 0x67b3b36258197d10
vehicle hopper-1: dry 800 kg, propellant 400 kg, max thrust 20000 N
sequence: 2 commands, port base 41000
waiting for SimHello on 127.0.0.1:41000
hs-fsw: exit 0, final mode LANDED
  cycles 3919, exec time mean 27.9 us, p50 <= 27 us, p99 <= 42 us, p99.9 <= 86 us, max 128 us, overruns 0
  telemetry 1960, events 12, commands 0, decode errors 0, duplicate frames 0, stale 0, gaps 0, events dropped 0
"""


TOUCHDOWN = {
    "vertical_speed_mps": 0.509,
    "lateral_speed_mps": 0.028,
    "tilt_rad": 0.00112,
    "position_error_m": 0.087,
}


def with_touchdowns(s: dict, *contacts: dict) -> dict:
    """`s` with these contacts, in order, as hs-sim reports them: the latest, each, the envelope."""
    s["touchdown"] = contacts[-1]
    s["touchdowns"] = list(contacts)
    s["touchdown_envelope"] = {
        k: max(c[k] for c in contacts) for k in ("vertical_speed_mps", "lateral_speed_mps", "tilt_rad")
    }
    s["touchdown_count"] = len(contacts)
    return s


def summary(passed: bool = True, **flags: bool) -> dict:
    verdict = {
        "vehicle_intact": True,
        "touchdown_ok": True,
        "landing_position_ok": True,
        "hover_ok": True,
        "precision_landing_ok": True,
    }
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
        "touchdown": TOUCHDOWN,
        "touchdowns": [TOUCHDOWN],
        "touchdown_envelope": {k: TOUCHDOWN[k] for k in ("vertical_speed_mps", "lateral_speed_mps", "tilt_rad")},
        "touchdown_count": 1,
        "controller": "fsw-sensor-feedback",
        "landing": {"target_pad_id": 1, "target_pad_name": "LP-1", "miss_distance_m": 0.087,
                    "scored": False, "ok": True},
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


class PortableCommand(unittest.TestCase):
    def test_local_paths_leave_the_command(self) -> None:
        base, home = Path("/repo/hs"), Path.home().resolve()
        cmd = (f"scripts/voter-overhead.sh --seeds 1 --out /repo/hs/out/vo --log={home}/cache/x "
               "--note 'a b'")
        self.assertEqual(hs_sil.portable_command(cmd, base),
                         "scripts/voter-overhead.sh --seeds 1 --out out/vo --log=~/cache/x --note 'a b'")

    def test_relative_command_is_unchanged(self) -> None:
        cmd = "scripts/fdir-campaign.sh --campaign tools/sil/campaigns/stage3/fdir_pad.toml --flights 1-8"
        self.assertEqual(hs_sil.portable_command(cmd, Path("/repo")), cmd)


class ParseFswOutput(unittest.TestCase):
    def test_real_output(self) -> None:
        got = hs_sil.parse_fsw_output(FSW_STDOUT)
        self.assertEqual(
            got,
            {
                "exit_code": 0,
                "final_mode": "LANDED",
                "cycles": 3919,
                "exec_mean_us": 27.9,
                "exec_p50_us": 27,
                "exec_p99_us": 42,
                "exec_p999_us": 86,
                "exec_max_us": 128,
                "overruns": 0,
                "events_sent": 12,
                "events_dropped": 0,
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
        self.assertEqual(m["exec_p999_us"], 86)
        self.assertEqual(m["propellant_used_kg"], 154.87)
        self.assertEqual(r["name"], "seed-0007")
        self.assertEqual((m["target_pad_id"], m["target_pad_name"]), (1, "LP-1"))
        self.assertEqual(m["landing_miss_m"], 0.087)
        self.assertFalse(m["landing_scored"])

    def test_precision_landing_score_alone_fails_the_run(self) -> None:
        # e.g. a miss between the score's 1.0 m and the pad radius, or a
        # propellant shortfall: only precision_landing_ok is false.
        r = hs_sil.evaluate(
            self.spec, 0, 0, summary(precision_landing_ok=False), self.fsw, hs_sil.Criteria()
        )
        self.assertFalse(r["pass"])
        self.assertEqual(r["failures"], ["sim verdict: precision_landing_ok false"])

    def test_sim_verdict_flags_fail_the_run(self) -> None:
        r = hs_sil.evaluate(self.spec, 0, 0, summary(hover_ok=False), self.fsw, hs_sil.Criteria())
        self.assertFalse(r["pass"])
        self.assertEqual(r["failures"], ["sim verdict: hover_ok false"])

    def test_overall_verdict_alone_fails_the_run(self) -> None:
        r = hs_sil.evaluate(self.spec, 0, 0, summary(passed=False), self.fsw, hs_sil.Criteria())
        self.assertEqual(r["failures"], ["sim verdict: pass false"])

    def test_log_tail_explains_a_non_zero_exit(self) -> None:
        r = hs_sil.evaluate(
            self.spec, 0, 1, summary(), self.fsw, hs_sil.Criteria(),
            fsw_log_tail="hs-fsw: bind 127.0.0.1:41000: Address already in use",
        )
        self.assertEqual(r["failures"], ["hs-fsw exit 1 (hs-fsw: bind 127.0.0.1:41000: Address already in use)"])

    def test_exit_codes_and_missing_outputs(self) -> None:
        r = hs_sil.evaluate(self.spec, 4, 4, None, None, hs_sil.Criteria())
        self.assertEqual(
            r["failures"],
            ["hs-sim exit 4", "host stall: hs-fsw lost lockstep (exit 4)", "no summary.json",
             "no execution-time statistics in hs-fsw output"],
        )
        r = hs_sil.evaluate(self.spec, None, None, summary(), self.fsw, hs_sil.Criteria())
        self.assertEqual(r["failures"], ["hs-sim timed out", "hs-fsw still running after hs-sim ended"])

    def test_host_stall_is_named(self) -> None:
        # afap: hs-sim gave up on an unanswered frame; fsw had already lost lockstep.
        stalled = dict(summary(passed=False), end={"kind": "host_stall", "tick": 1230, "waited_ms": 131})
        r = hs_sil.evaluate(self.spec, 1, 4, stalled, self.fsw, hs_sil.Criteria())
        self.assertFalse(r["pass"])
        self.assertEqual(r["failures"][:3], [
            "hs-sim exit 1",
            "host stall: hs-fsw lost lockstep (exit 4)",
            "host stall: no answer to SensorFrame(1230) in 131 ms",
        ])

    def test_overrun_limit_is_optional(self) -> None:
        fsw = dict(self.fsw, overruns=2)
        self.assertTrue(hs_sil.evaluate(self.spec, 0, 0, summary(), fsw, hs_sil.Criteria())["pass"])
        r = hs_sil.evaluate(self.spec, 0, 0, summary(), fsw, hs_sil.Criteria(max_overruns=0))
        self.assertEqual(r["failures"], ["2 fsw overruns (limit 0)"])


def precision_summary(**over: object) -> dict:
    """A precision-landing summary: TP-1 at (40, 30), GNSS bias (0.3, -0.4)."""
    s = summary()
    s["scenario"] = "precision_landing"
    s["landing"] = {
        "target_pad_id": 2, "target_pad_name": "TP-1", "target_pad_position_m": [40.0, 30.0, 0.0],
        "touchdown_position_m": [39.6, 30.5], "miss_distance_m": 0.6403, "scored": True, "ok": True,
    }
    s["dispersions"] = {"gnss_position_bias_m": [0.3, -0.4, 0.5]}
    s.update(over)
    return s


# fsw's first LANDED telemetry state, its base estimate 0.1 m east of TP-1.
LANDED = {"tick": 34600, "met_s": 34.6, "base_m": [40.1, 30.0, 0.0]}


def state_packet(mode: int, position: tuple, q: tuple = (1.0, 0.0, 0.0, 0.0), tick: int = 34600) -> bytes:
    """A TelemetryState packet as fsw encodes it: the fields the gate reads, zeros elsewhere."""
    payload = struct.pack(">BI3f3f4f", mode, 0, *position, 0.0, 0.0, 0.0, *q)
    payload += bytes(224 - len(payload))
    body = struct.pack(">QQ", tick, tick * 1000) + payload
    head = struct.pack(">HHH", (1 << 11) | 0x100, (0b11 << 14) | 1, len(body) + 2 - 1)
    data = head + body
    return data + struct.pack(">H", hs_sil.crc16_ccitt_false(data))


class PrecisionBounds(unittest.TestCase):
    spec = hs_sil.RunSpec(seed=3)
    fsw = hs_sil.parse_fsw_output(FSW_STDOUT)
    bounds = {"precision_landing": hs_sil.Bounds(
        target_pad_id=2, fsw_final_mode="LANDED", max_truth_miss_m=0.95, max_fsw_miss_m=0.35,
        max_touchdown_vertical_mps=0.65, max_touchdown_lateral_mps=0.30)}

    def test_fsw_miss_is_the_landed_base_estimate_to_the_pad(self) -> None:
        self.assertAlmostEqual(hs_sil.fsw_miss(precision_summary(), [40.3, 29.6, 0.0]), 0.5)
        self.assertIsNone(hs_sil.fsw_miss(precision_summary(), None))
        self.assertIsNone(hs_sil.fsw_miss(summary(), [0.0, 0.0, 0.0]))

    def test_base_centre_is_the_com_minus_the_body_axis(self) -> None:
        self.assertEqual(hs_sil.base_centre([1.0, 2.0, 3.0], [1.0, 0.0, 0.0, 0.0], 3.0), [1.0, 2.0, 0.0])
        # Pitched 10 degrees about +y: body +z tips towards +x, so the base sits 3 sin 10 deg towards -x.
        a = math.radians(10.0)
        b = hs_sil.base_centre([0.0, 0.0, 3.0], [math.cos(a / 2), 0.0, math.sin(a / 2), 0.0], 3.0)
        self.assertAlmostEqual(b[0], -3.0 * math.sin(a))
        self.assertAlmostEqual(b[1], 0.0)
        self.assertAlmostEqual(b[2], 3.0 - 3.0 * math.cos(a))
        # An f32 quaternion slightly off unit length is normalised.
        self.assertEqual(hs_sil.base_centre([0.0, 0.0, 3.0], [2.0, 0.0, 0.0, 0.0], 3.0), [0.0, 0.0, 0.0])
        self.assertTrue(all(math.isnan(v) for v in hs_sil.base_centre([0.0] * 3, [0.0] * 4, 3.0)))

    def test_com_height_from_the_vehicle_file(self) -> None:
        self.assertEqual(hs_sil.vehicle_com_height(REPO / "config/vehicle.toml"), 3.0)

    def test_within_bounds_passes(self) -> None:
        r = hs_sil.evaluate(self.spec, 0, 0, precision_summary(), self.fsw, hs_sil.Criteria(bounds=self.bounds),
                            fsw_landed=LANDED)
        self.assertTrue(r["pass"], r["failures"])
        self.assertAlmostEqual(r["metrics"]["gnss_bias_horizontal_m"], 0.5)
        self.assertAlmostEqual(r["metrics"]["fsw_miss_m"], 0.1)
        self.assertEqual(r["metrics"]["fsw_landed_met_s"], 34.6)
        self.assertTrue(r["metrics"]["landed_on_target"])

    def test_each_bound_fails_the_run(self) -> None:
        s = precision_summary()
        s["landing"]["miss_distance_m"] = 0.97
        s["landing"]["touchdown_position_m"] = [39.0, 30.5]
        with_touchdowns(s, dict(s["touchdown"], vertical_speed_mps=0.7, lateral_speed_mps=0.31))
        fsw = dict(self.fsw, final_mode="ABORT")
        r = hs_sil.evaluate(self.spec, 0, 0, s, fsw, hs_sil.Criteria(bounds=self.bounds),
                            fsw_landed=dict(LANDED, base_m=[40.5, 30.5, 0.0]))
        self.assertEqual(r["failures"], [
            "bounds: fsw final mode ABORT (expected LANDED, or IDLE after LANDED)",
            "bounds: truth miss 0.970 m > 0.95 m",
            "bounds: fsw-estimated miss (first LANDED packet) 0.707 m > 0.35 m",
            "bounds: touchdown vertical speed 0.700 m/s > 0.65 m/s",
            "bounds: touchdown lateral speed 0.310 m/s > 0.3 m/s",
        ])

    def test_a_hop_does_not_hide_a_harder_first_contact(self) -> None:
        # Two touchdowns: the latest is soft, the first was over the bounds. The speeds are
        # judged on the worst over every touchdown; the miss stays the latest's.
        s = precision_summary()
        with_touchdowns(s, dict(s["touchdown"], vertical_speed_mps=0.7, lateral_speed_mps=0.31),
                        s["touchdown"])
        r = hs_sil.evaluate(self.spec, 0, 0, s, self.fsw, hs_sil.Criteria(bounds=self.bounds),
                            fsw_landed=LANDED)
        self.assertEqual(r["failures"], [
            "bounds: touchdown vertical speed 0.700 m/s > 0.65 m/s",
            "bounds: touchdown lateral speed 0.310 m/s > 0.3 m/s",
        ])
        self.assertEqual(r["metrics"]["touchdown_count"], 2)
        self.assertEqual(r["metrics"]["touchdown_position_error_m"], 0.087)  # the latest's

    def test_a_summary_without_every_contact_fails(self) -> None:
        # An hs-sim older than the gate reports only the latest touchdown: no fallback to it.
        for missing in ("touchdowns", "touchdown_envelope"):
            s = precision_summary()
            del s[missing]
            r = hs_sil.evaluate(self.spec, 0, 0, s, self.fsw, hs_sil.Criteria(bounds=self.bounds),
                                fsw_landed=LANDED)
            self.assertEqual(r["failures"][:1], [
                "summary.json has a touchdown but no touchdowns/touchdown_envelope "
                "(an hs-sim older than this tool): every contact cannot be judged"
            ], missing)
            self.assertFalse(r["pass"], missing)

    def test_wrong_pad_and_unknown_scenario_fail(self) -> None:
        r = hs_sil.evaluate(self.spec, 0, 0, precision_summary(scenario="hover"), self.fsw,
                            hs_sil.Criteria(bounds=self.bounds))
        self.assertEqual(r["failures"], ["bounds: none for scenario 'hover'"])
        s = precision_summary()
        s["landing"]["target_pad_id"] = 1
        r = hs_sil.evaluate(self.spec, 0, 0, s, self.fsw, hs_sil.Criteria(bounds=self.bounds), fsw_landed=LANDED)
        self.assertEqual(r["failures"], ["bounds: not scored against pad 2 (pad 1, scored True)"])

    def test_committed_bounds_file_covers_the_ci_scenarios(self) -> None:
        bounds = hs_sil.load_bounds(REPO / "tools/sil/precision_bounds.toml")
        for name in ("precision_landing", "precision_headwind", "precision_crosswind"):
            with self.subTest(name=name):
                self.assertEqual(hs_sil.scenario_name(REPO / f"sim/scenarios/{name}.toml"), name)
                b = bounds[name]
                self.assertEqual((b.target_pad_id, b.fsw_final_mode), (2, "LANDED"))
                self.assertLessEqual(b.max_truth_miss_m, 1.0, "at most the scenario's precision limit")
                # Every quantity is gated since part B (no ungated list).
                self.assertIsNotNone(b.max_fsw_miss_m)
                self.assertNotIn("ungated", tomllib.loads(
                    (REPO / "tools/sil/precision_bounds.toml").read_text(encoding="utf-8"))[name])

    def test_unknown_bounds_key_is_refused(self) -> None:
        with self.assertRaises(ValueError):
            hs_sil.Bounds.from_table("x", {"max_truth_mis_m": 1.0})

    def test_truth_metrics_from_the_truth_log(self) -> None:
        rows = ["tick,met_s,mass_kg,mode"]
        rows += [f"{t},{t / 1000:.3f},{1150 - t / 1000:.3f},4" for t in range(13980, 14010, 10)]
        rows += [f"{t},{t / 1000:.3f},{1150 - t / 1000 - (t - 14000) / 200:.3f},8" for t in range(14010, 30000, 10)]
        rows += [f"{t},{t / 1000:.3f},1000.000,9" for t in range(30000, 34600, 10)]
        with tempfile.TemporaryDirectory() as tmp:
            f = Path(tmp) / "truth.csv"
            f.write_text("\n".join(rows) + "\n")
            m = hs_sil.truth_metrics(f, 34595)
            self.assertAlmostEqual(m["land_at_met_s"], 14.0)
            self.assertAlmostEqual(m["mass_at_land_at_kg"], 1136.0)
            self.assertAlmostEqual(m["propellant_land_at_to_touchdown_kg"], 136.0)
            self.assertAlmostEqual(m["land_at_to_touchdown_s"], 20.59)
            self.assertAlmostEqual(m["terminal_descent_met_s"], 30.0)
            self.assertEqual(hs_sil.truth_metrics(Path(tmp) / "missing.csv", 1), {})

    def test_precision_report_columns(self) -> None:
        r = hs_sil.evaluate(self.spec, 0, 0, precision_summary(), self.fsw, hs_sil.Criteria(bounds=self.bounds),
                            truth={"propellant_land_at_to_touchdown_kg": 91.04}, fsw_landed=LANDED)
        report = {
            "config": {"scenario": "p.toml", "sequence": "q.toml", "jobs": 1, "max_overruns": None,
                       "bounds": "tools/sil/precision_bounds.toml"},
            "wall_time_s": 1.0, "aggregate": hs_sil.aggregate([r]), "runs": [r],
        }
        md = hs_sil.render_markdown(report)
        self.assertIn("# SIL report", md)
        self.assertIn("| 3 | PASS | TP-1 | 0.64 / 0.10 m | 0.51 / 0.03 m/s | 91.0 kg |", md)
        self.assertIn("regression bounds in `tools/sil/precision_bounds.toml`", md)


MODES = {name: i for i, name in enumerate(hs_sil.FLIGHT_MODES)}
NOMINAL_MODES = ["BOOT", "IDLE", "ARMED", "ASCENT", "HOVER", "DIVERT", "TERMINAL_DESCENT", "LANDED"]


def truth_csv(path: Path, modes: list[str]) -> Path:
    """A truth.csv whose commanded mode runs through `modes`, 1 s each."""
    rows = ["tick,met_s,mass_kg,mode"]
    for i, mode in enumerate(modes):
        rows += [f"{t},{t / 1000:.3f},1100.000,{MODES[mode]}" for t in range(i * 1000, (i + 1) * 1000, 100)]
    path.write_text("\n".join(rows) + "\n")
    return path


def event_packet(event_id: int, kind: int, mode_from: int = 0, mode_to: int = 0, fault: int = 0,
                 value: float = 0.0, met_us: int = 30_000_000, code: int = 0) -> bytes:
    """A TelemetryEvent packet as fsw encodes it (docs/icd.md sections 3 and 4)."""
    payload = struct.pack(">IBBBBHIBBBIf", event_id, kind, 1, mode_from, mode_to, fault, 0, 0, 0, 0, code, value)
    body = struct.pack(">QQ", met_us // 1000, met_us) + payload
    head = struct.pack(">HHH", (1 << 11) | 0x101, (0b11 << 14) | event_id, len(body) + 2 - 1)
    data = head + body
    return data + struct.pack(">H", hs_sil.crc16_ccitt_false(data))


class ModeAndEventGate(unittest.TestCase):
    """Review M1: an ABORT, a DESCENT after LAND_AT or a fault fails the run although fsw ends LANDED."""

    spec = hs_sil.RunSpec(seed=3)
    fsw = hs_sil.parse_fsw_output(FSW_STDOUT)  # reports 12 events sent
    gate = hs_sil.Bounds(target_pad_id=2, fsw_final_mode="LANDED", forbidden_modes=("ABORT",),
                         land_at_modes=("HOVER", "DIVERT", "TERMINAL_DESCENT", "LANDED"), forbid_faults=True,
                         allowed_faults=("LOOP_OVERRUN",))

    def nominal_events(self) -> list[dict]:
        return [hs_sil.decode_event(event_packet(i, 4)) for i in range(12)]

    def evaluate(self, modes: list[str], events: list[dict] | None = None) -> dict:
        with tempfile.TemporaryDirectory() as tmp:
            truth = hs_sil.truth_metrics(truth_csv(Path(tmp) / "truth.csv", modes), None)
        return hs_sil.evaluate(self.spec, 0, 0, precision_summary(), self.fsw,
                               hs_sil.Criteria(bounds={"precision_landing": self.gate}), truth=truth,
                               events=self.nominal_events() if events is None else events)

    def test_nominal_sequence_passes(self) -> None:
        r = self.evaluate(NOMINAL_MODES)
        self.assertTrue(r["pass"], r["failures"])
        self.assertEqual(r["metrics"]["mode_sequence"], NOMINAL_MODES)
        self.assertEqual(r["metrics"]["fsw_faults_raised"], [])

    def test_abort_in_truth_fails_although_fsw_ends_landed(self) -> None:
        modes = NOMINAL_MODES[:-1] + ["ABORT", "LANDED"]
        r = self.evaluate(modes)
        self.assertEqual(r["failures"], [
            "bounds: entered ABORT (mode sequence " + " > ".join(modes) + ")",
            "bounds: mode sequence from LAND_AT HOVER > DIVERT > TERMINAL_DESCENT > ABORT > LANDED "
            "(expected HOVER > DIVERT > TERMINAL_DESCENT > LANDED)",
        ])

    def test_landed_then_idle_passes(self) -> None:
        # fsw returns to IDLE 5 s after touchdown; a run that ends later ends in IDLE.
        modes = NOMINAL_MODES + ["IDLE"]
        with tempfile.TemporaryDirectory() as tmp:
            truth = hs_sil.truth_metrics(truth_csv(Path(tmp) / "truth.csv", modes), None)
        r = hs_sil.evaluate(self.spec, 0, 0, precision_summary(), dict(self.fsw, final_mode="IDLE"),
                            hs_sil.Criteria(bounds={"precision_landing": self.gate}), truth=truth,
                            events=self.nominal_events())
        self.assertTrue(r["pass"], r["failures"])

    def test_idle_after_the_last_truth_row_passes(self) -> None:
        # fsw switched to IDLE after the simulator's last truth.csv row, which still says LANDED.
        r = hs_sil.evaluate(self.spec, 0, 0, precision_summary(), dict(self.fsw, final_mode="IDLE"),
                            hs_sil.Criteria(bounds={"precision_landing": self.gate}),
                            truth={"mode_sequence": NOMINAL_MODES}, events=self.nominal_events())
        self.assertTrue(r["pass"], r["failures"])

    def test_idle_without_landed_fails(self) -> None:
        modes = NOMINAL_MODES[:-1] + ["IDLE"]
        with tempfile.TemporaryDirectory() as tmp:
            truth = hs_sil.truth_metrics(truth_csv(Path(tmp) / "truth.csv", modes), None)
        r = hs_sil.evaluate(self.spec, 0, 0, precision_summary(), dict(self.fsw, final_mode="IDLE"),
                            hs_sil.Criteria(bounds={"precision_landing": self.gate}), truth=truth,
                            events=self.nominal_events())
        self.assertEqual(r["failures"], [
            "bounds: fsw final mode IDLE (expected LANDED, or IDLE after LANDED)",
            "bounds: mode sequence from LAND_AT HOVER > DIVERT > TERMINAL_DESCENT > IDLE "
            "(expected HOVER > DIVERT > TERMINAL_DESCENT > LANDED)",
        ])

    def test_abort_landed_idle_fails_on_the_abort(self) -> None:
        modes = NOMINAL_MODES[:-1] + ["ABORT", "LANDED", "IDLE"]
        with tempfile.TemporaryDirectory() as tmp:
            truth = hs_sil.truth_metrics(truth_csv(Path(tmp) / "truth.csv", modes), None)
        r = hs_sil.evaluate(self.spec, 0, 0, precision_summary(), dict(self.fsw, final_mode="IDLE"),
                            hs_sil.Criteria(bounds={"precision_landing": self.gate}), truth=truth,
                            events=self.nominal_events())
        self.assertEqual(r["failures"], [
            "bounds: entered ABORT (mode sequence " + " > ".join(modes) + ")",
            "bounds: mode sequence from LAND_AT HOVER > DIVERT > TERMINAL_DESCENT > ABORT > LANDED > IDLE "
            "(expected HOVER > DIVERT > TERMINAL_DESCENT > LANDED)",
        ])

    def test_descent_after_land_at_fails(self) -> None:
        # DIVERT_ABANDONED: the vehicle lands where it is, in DESCENT.
        r = self.evaluate(["BOOT", "IDLE", "ARMED", "ASCENT", "HOVER", "DIVERT", "DESCENT", "LANDED"])
        self.assertEqual(r["failures"], [
            "bounds: mode sequence from LAND_AT HOVER > DIVERT > DESCENT > LANDED "
            "(expected HOVER > DIVERT > TERMINAL_DESCENT > LANDED)"])
        r = self.evaluate(["BOOT", "IDLE", "ARMED", "ASCENT", "HOVER", "DESCENT", "LANDED"])
        self.assertEqual(r["failures"], [
            "bounds: mode sequence from LAND_AT has no DIVERT (expected HOVER > DIVERT > TERMINAL_DESCENT > LANDED)"])

    def test_no_truth_log_fails(self) -> None:
        r = hs_sil.evaluate(self.spec, 0, 0, precision_summary(), self.fsw,
                            hs_sil.Criteria(bounds={"precision_landing": self.gate}), events=self.nominal_events())
        self.assertEqual(r["failures"], ["bounds: no mode sequence (truth.csv)"])

    def test_abort_and_fault_events_fail(self) -> None:
        events = self.nominal_events()
        events[7] = hs_sil.decode_event(event_packet(7, 1, MODES["TERMINAL_DESCENT"], MODES["ABORT"], met_us=34_000_000))
        events[8] = hs_sil.decode_event(event_packet(8, 2, fault=9, value=3.0, met_us=34_010_000))
        r = self.evaluate(NOMINAL_MODES, events)
        self.assertEqual(r["failures"], [
            "fsw event: MODE_CHANGE TERMINAL_DESCENT -> ABORT at MET 34.00 s",
            "fsw event: FAULT_RAISED NAV_INVALID at MET 34.01 s (value 3)",
        ])
        self.assertEqual(r["metrics"]["fsw_faults_raised"], ["NAV_INVALID"])

    def test_hard_impact_and_impact_events_fail(self) -> None:
        # Defence in depth: fsw's own HARD_IMPACT verdict fails the run whatever the modes say.
        events = self.nominal_events()
        codes = {name: i for i, name in enumerate(hs_sil.INFO_CODES)}
        events[7] = hs_sil.decode_event(event_packet(7, 0, code=codes["HARD_IMPACT"], value=0.52, met_us=34_000_000))
        events[8] = hs_sil.decode_event(event_packet(8, 0, code=codes["IMPACT_HORIZONTAL_SPEED"], value=0.61,
                                                     met_us=34_000_000))
        r = self.evaluate(NOMINAL_MODES, events)
        self.assertEqual(r["failures"], [
            "fsw event: INFO HARD_IMPACT at MET 34.00 s (value 0.52)",
            "fsw event: INFO IMPACT_HORIZONTAL_SPEED at MET 34.00 s (value 0.61)",
        ])
        # Other INFO events (TOUCHDOWN here) pass.
        events = self.nominal_events()
        events[7] = hs_sil.decode_event(event_packet(7, 0, code=codes["TOUCHDOWN"], value=0.5, met_us=34_000_000))
        self.assertTrue(self.evaluate(NOMINAL_MODES, events)["pass"])

    def test_allowed_fault_is_reported_not_failed(self) -> None:
        events = self.nominal_events()
        events[6] = hs_sil.decode_event(event_packet(6, 2, fault=6, met_us=14_010_000))  # LOOP_OVERRUN
        r = self.evaluate(NOMINAL_MODES, events)
        self.assertTrue(r["pass"], r["failures"])
        self.assertEqual(r["metrics"]["fsw_faults_raised"], ["LOOP_OVERRUN"])

    def test_incomplete_or_missing_event_stream_fails(self) -> None:
        r = self.evaluate(NOMINAL_MODES, self.nominal_events()[:-1])
        self.assertEqual(r["failures"], ["fsw events: received 11 of 12 sent"])
        r = hs_sil.evaluate(self.spec, 0, 0, precision_summary(), dict(self.fsw, events_dropped=2),
                            hs_sil.Criteria(bounds={"precision_landing": self.gate}),
                            truth={"mode_sequence": NOMINAL_MODES}, events=self.nominal_events())
        self.assertEqual(r["failures"], ["fsw events: 2 dropped from fsw's event queue"])
        r = hs_sil.evaluate(self.spec, 0, 0, precision_summary(), self.fsw,
                            hs_sil.Criteria(bounds={"precision_landing": self.gate}),
                            truth={"mode_sequence": NOMINAL_MODES})
        self.assertEqual(r["failures"], ["fsw events: not collected"])

    def test_event_codec_matches_the_interface(self) -> None:
        self.assertEqual(hs_sil.crc16_ccitt_false(b"123456789"), 0x29B1)
        schema = tomllib.loads((REPO / "interface/messages.toml").read_text(encoding="utf-8"))
        enums = {e["name"]: e for e in schema["enum"]}
        for name, names in (("FlightMode", hs_sil.FLIGHT_MODES), ("EventKind", hs_sil.EVENT_KINDS),
                            ("FaultCode", hs_sil.FAULT_CODES), ("InfoCode", hs_sil.INFO_CODES)):
            self.assertEqual(tuple(v["name"] for v in sorted(enums[name]["variants"], key=lambda v: v["value"])),
                             names, name)
        sizes = {"u8": 1, "u16": 2, "u32": 4, "f32": 4}
        msg = next(m for m in schema["message"] if m["name"] == "TelemetryEvent")
        payload = sum(sizes[enums[f["type"]]["repr"] if f["type"] in enums else f["type"]] for f in msg["fields"])
        self.assertEqual(payload, 25)
        golden = tomllib.loads((REPO / "interface/golden/vectors.toml").read_text(encoding="utf-8"))["TelemetryEvent"]
        e = hs_sil.decode_event(bytes.fromhex(golden["bytes"]))
        self.assertEqual((e["tick"], e["event_id"], e["kind"]), (golden["tick"], 0x9E9FA099, "CMD_ACK"))
        bad = bytearray(bytes.fromhex(golden["bytes"]))
        bad[-1] ^= 1
        self.assertIsNone(hs_sil.decode_event(bytes(bad)))

    def test_state_codec_matches_the_interface(self) -> None:
        schema = tomllib.loads((REPO / "interface/messages.toml").read_text(encoding="utf-8"))
        enums = {e["name"]: e for e in schema["enum"]}
        sizes = {"u8": 1, "bool": 1, "u16": 2, "u32": 4, "f32": 4}
        msg = next(m for m in schema["message"] if m["name"] == "TelemetryState")
        offsets, at = {}, 0
        for f in msg["fields"]:
            t, n = f["type"], 1
            if "[" in t:
                t, n = t[:-1].split("[")[0], int(t[:-1].split("[")[1])
            offsets[f["name"]] = at
            at += n * sizes[enums[t]["repr"] if t in enums else t]
        self.assertEqual(at, 224)
        self.assertEqual((offsets["mode"], offsets["position_est_m"], offsets["attitude_est_q"]), (0, 5, 29))
        golden = tomllib.loads((REPO / "interface/golden/vectors.toml").read_text(encoding="utf-8"))["TelemetryState"]
        s = hs_sil.decode_state(bytes.fromhex(golden["bytes"]))
        self.assertIsNotNone(s)
        self.assertEqual(s["tick"], golden["tick"])
        bad = bytearray(bytes.fromhex(golden["bytes"]))
        bad[-1] ^= 1
        self.assertIsNone(hs_sil.decode_state(bytes(bad)))
        s = hs_sil.decode_state(state_packet(MODES["LANDED"], (40.25, 29.5, 3.0)))
        self.assertEqual((s["mode"], s["position_est_m"], s["attitude_est_q"]),
                         ("LANDED", [40.25, 29.5, 3.0], [1.0, 0.0, 0.0, 0.0]))

    def test_listener_keeps_the_first_landed_state(self) -> None:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        listener = hs_sil.EventListener(port)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as tx:
            tx.sendto(state_packet(MODES["TERMINAL_DESCENT"], (40.0, 30.0, 4.0), tick=34500), ("127.0.0.1", port))
            tx.sendto(state_packet(MODES["LANDED"], (40.5, 30.0, 3.0), tick=34600), ("127.0.0.1", port))
            tx.sendto(state_packet(MODES["LANDED"], (41.0, 30.0, 3.0), tick=34620), ("127.0.0.1", port))
        listener.close()
        self.assertEqual((listener.first_landed["tick"], listener.first_landed["position_est_m"]),
                         (34600, [40.5, 30.0, 3.0]))

    def test_listener_collects_events_from_the_ground_port(self) -> None:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.bind(("127.0.0.1", 0))
            port = probe.getsockname()[1]
        listener = hs_sil.EventListener(port)
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as tx:
            tx.sendto(b"\x09\x00telemetry state", ("127.0.0.1", port))
            for i in range(3):
                tx.sendto(event_packet(i, 1, MODES["HOVER"], MODES["DIVERT"]), ("127.0.0.1", port))
        events = listener.close()
        self.assertEqual([(e["event_id"], e["mode_to"]) for e in events], [(i, "DIVERT") for i in range(3)])


class BoundsData(unittest.TestCase):
    """Review M2, S2, S3: missing GNSS bias, a dropped bound key and NaN cannot pass."""

    spec = hs_sil.RunSpec(seed=3)
    fsw = hs_sil.parse_fsw_output(FSW_STDOUT)
    bounds = PrecisionBounds.bounds

    def test_a_run_without_a_landed_state_fails_the_fsw_miss_bound(self) -> None:
        r = hs_sil.evaluate(self.spec, 0, 0, precision_summary(), self.fsw, hs_sil.Criteria(bounds=self.bounds))
        self.assertEqual(r["failures"], ["bounds: no fsw-estimated miss (first LANDED packet)"])
        nan = dict(LANDED, base_m=hs_sil.base_centre([40.0, 30.0, 3.0], [0.0] * 4, 3.0))
        r = hs_sil.evaluate(self.spec, 0, 0, precision_summary(), self.fsw, hs_sil.Criteria(bounds=self.bounds),
                            fsw_landed=nan)
        self.assertEqual(r["failures"], ["bounds: fsw-estimated miss (first LANDED packet) nan m > 0.35 m"])

    def test_nan_fails_the_bounds(self) -> None:
        s = precision_summary()
        s["landing"]["miss_distance_m"] = float("nan")
        with_touchdowns(s, dict(s["touchdown"], lateral_speed_mps=float("nan")))
        r = hs_sil.evaluate(self.spec, 0, 0, s, self.fsw, hs_sil.Criteria(bounds=self.bounds), fsw_landed=LANDED)
        self.assertEqual(r["failures"], ["bounds: truth miss nan m > 0.95 m",
                                         "bounds: touchdown lateral speed nan m/s > 0.3 m/s"])

    def test_every_key_set_or_listed_as_ungated(self) -> None:
        table = tomllib.loads((REPO / "tools/sil/precision_bounds.toml").read_text(encoding="utf-8"))
        shipped = table["precision_landing"]
        self.assertEqual(hs_sil.Bounds.from_table("p", shipped), hs_sil.load_bounds(
            REPO / "tools/sil/precision_bounds.toml")["precision_landing"])
        full = dict(shipped)
        dropped = {k: v for k, v in full.items() if k != "max_fsw_miss_m"}
        with self.assertRaisesRegex(ValueError, r"missing keys \['max_fsw_miss_m'\]"):
            hs_sil.Bounds.from_table("p", dropped)
        b = hs_sil.Bounds.from_table("p", dict(dropped, ungated=["max_fsw_miss_m"]))
        self.assertIsNone(b.max_fsw_miss_m)
        with self.assertRaisesRegex(ValueError, "both set and listed as ungated"):
            hs_sil.Bounds.from_table("p", dict(full, ungated=["max_fsw_miss_m"]))
        with self.assertRaisesRegex(ValueError, "ungated must list bound keys"):
            hs_sil.Bounds.from_table("p", dict(dropped, ungated=["max_fsw_mis_m"]))
        with self.assertRaisesRegex(ValueError, "unknown names"):
            hs_sil.Bounds.from_table("p", dict(full, forbidden_modes=["ABROT"]))
        with self.assertRaisesRegex(ValueError, "unknown names"):
            hs_sil.Bounds.from_table("p", dict(full, allowed_faults=["LOOP_OVERRUNS"]))


class MedianBounds(unittest.TestCase):
    """Review #23 item 1: a systematic aim error moves the campaign median before any worst case."""

    bounds = {"precision_landing": hs_sil.Bounds(max_median_truth_miss_m=0.15, max_median_fsw_miss_m=0.08)}

    @staticmethod
    def runs(truth: list[float | None], fsw: list[float | None], scenario: str = "precision_landing") -> list[dict]:
        return [{"seed": i + 1, "metrics": {"scenario": scenario, "landing_miss_m": t, "fsw_miss_m": f}}
                for i, (t, f) in enumerate(zip(truth, fsw))]

    def test_median_within_bounds_passes_with_a_note(self) -> None:
        # One run far out (a worst case) does not move the median.
        failures, notes = hs_sil.campaign_failures(self.bounds, self.runs([0.1, 0.1, 0.12, 0.4], [0.05, 0.06, 0.07, 0.3]))
        self.assertEqual(failures, [])
        self.assertEqual(notes, ["median truth miss 0.110 m over 4 runs <= 0.15 m",
                                 "median fsw-estimated miss 0.065 m over 4 runs <= 0.08 m"])

    def test_a_shifted_median_fails_the_campaign(self) -> None:
        failures, _ = hs_sil.campaign_failures(self.bounds, self.runs([0.1] * 4, [0.08, 0.09, 0.09, 0.1]))
        self.assertEqual(failures, ["median bound: median fsw-estimated miss 0.090 m over 4 runs > 0.08 m"])

    def test_runs_without_a_value_are_left_out_and_none_at_all_fails(self) -> None:
        failures, _ = hs_sil.campaign_failures(self.bounds, self.runs([0.1, None, 0.1, 0.1], [0.05, None, float("nan"), 0.05]))
        self.assertEqual(failures, [])
        failures, _ = hs_sil.campaign_failures(self.bounds, self.runs([None] * 4, [None] * 4))
        self.assertEqual(failures, ["median bound: no truth miss in any run",
                                    "median bound: no fsw-estimated miss in any run"])

    def test_small_campaigns_and_ungated_tables_are_not_checked(self) -> None:
        self.assertEqual(hs_sil.campaign_failures(self.bounds, self.runs([0.5] * 3, [0.5] * 3)),
                         ([], ["median bounds not checked: 3 run(s), fewer than 4"]))
        self.assertEqual(hs_sil.campaign_failures(None, self.runs([0.5] * 4, [0.5] * 4)), ([], []))
        plain = {"precision_landing": hs_sil.Bounds(max_truth_miss_m=1.0)}
        self.assertEqual(hs_sil.campaign_failures(plain, self.runs([0.5] * 4, [0.5] * 4)), ([], []))

    def test_committed_median_bounds_are_below_the_per_run_bounds(self) -> None:
        for name, b in hs_sil.load_bounds(REPO / "tools/sil/precision_bounds.toml").items():
            with self.subTest(name=name):
                self.assertLess(b.max_median_fsw_miss_m, b.max_fsw_miss_m)
                self.assertLess(b.max_median_truth_miss_m, b.max_truth_miss_m)

    def test_report_and_exit_code(self) -> None:
        report = {"config": {"scenario": "s", "sequence": "q", "jobs": 1, "bounds": "b.toml", "max_overruns": None},
                  "wall_time_s": 1.0, "aggregate": {"runs": 0, "passed": 0, "failed": 0, "stats": {}}, "runs": [],
                  "campaign": {"failures": ["median bound: x"], "notes": ["y"]}}
        md = hs_sil.render_markdown(report)
        self.assertIn("**Campaign FAIL**: median bound: x.", md)
        self.assertIn("Campaign: y.", md)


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
        self.assertEqual(agg["stats"]["exec_max_us"], {"n": 2, "min": 128, "median": 214, "max": 300})
        report = {
            "config": {"scenario": "s.toml", "sequence": "q.toml", "jobs": 2, "max_overruns": None},
            "wall_time_s": 1.0,
            "aggregate": agg,
            "runs": runs,
        }
        md = hs_sil.render_markdown(report)
        self.assertIn("**2 of 3 runs passed.**", md)
        self.assertIn("| 3 | **FAIL**: hs-sim exit 6; host stall: hs-fsw lost lockstep (exit 4);", md)
        self.assertIn("| fsw cycle time, max | 128 µs | 214 µs | 300 µs |", md)


FAKE_FSW = """\
#!/usr/bin/env python3
import sys
print(open(sys.argv[0] + ".out").read(), end="")
"""

# A wrapper around the fake fsw that leaves a grandchild behind (like a launcher
# script would): it must die with the run's process group.
FAKE_FSW_WRAPPER = """\
#!/bin/sh
sleep 60 &
echo $! > "$0.child"
exec "$(dirname "$0")/fake-fsw" "$@"
"""

# Seed 1 passes, 2 fails the hover check, 3 exits 4 with a reason on stderr,
# 4 hangs, 5 writes a truncated summary.json, 6 hangs and records its pid.
FAKE_SIM = """\
#!/usr/bin/env python3
import json, os, sys, time
args = sys.argv[1:]
seed = int(args[args.index("--seed") + 1])
out = args[args.index("--out-dir") + 1]
template = json.load(open(sys.argv[0] + ".json"))
os.makedirs(out, exist_ok=True)
if seed == 3:
    print("hs-sim: bind 127.0.0.1:45000: Address already in use", file=sys.stderr)
    sys.exit(4)
if seed == 4:
    time.sleep(30)
if seed == 6:
    open(os.path.join(out, "pid"), "w").write(str(os.getpid()))
    time.sleep(30)
if seed == 5:
    open(os.path.join(out, "summary.json"), "w").write('{"pass": ')
    sys.exit(0)
if seed == 2:
    template["pass"]["hover_ok"] = False
    template["pass"]["pass"] = False
json.dump(template, open(os.path.join(out, "summary.json"), "w"))
"""


# A stand-in for hs-fsw-fault-relay: writes its arguments as relay.json (--out) and exits
# with the code in its first argument.
FAKE_RELAY = """#!/usr/bin/env python3
import json, sys
args = sys.argv[1:]
code = int(args[0])
if code == 0:
    json.dump({"args": args, "fault_start_met_s": 15.0}, open(args[args.index("--out") + 1], "w"))
else:
    print("fault-relay: bind 127.0.0.1:45000 failed", file=sys.stderr)
sys.exit(code)
"""


def _alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    # A zombie still answers kill(0); count it as dead.
    try:
        with open(f"/proc/{pid}/stat") as f:
            return f.read().split(")")[-1].split()[0] != "Z"
    except OSError:
        return False


@unittest.skipIf(os.name != "posix", "stand-in executables need a POSIX shebang")
class Campaign(unittest.TestCase):
    def setUp(self) -> None:
        self._tmp = tempfile.TemporaryDirectory()
        self.tmp = Path(self._tmp.name)
        fsw, sim, wrapper = self.tmp / "fake-fsw", self.tmp / "fake-sim", self.tmp / "fake-fsw-wrapper"
        fsw.write_text(FAKE_FSW)
        Path(str(fsw) + ".out").write_text(FSW_STDOUT)
        sim.write_text(FAKE_SIM)
        Path(str(sim) + ".json").write_text(json.dumps(summary()))
        wrapper.write_text(FAKE_FSW_WRAPPER)
        for exe in (fsw, sim, wrapper):
            exe.chmod(exe.stat().st_mode | stat.S_IXUSR)
        self.wrapper = wrapper
        self.tools = hs_sil.Tools(
            fsw=fsw,
            sim=sim,
            scenario=REPO / "sim/scenarios/hover.toml",
            sequence=REPO / "config/sequences/hover_demo.toml",
            vehicle=REPO / "config/vehicle.toml",
            fsw_config=REPO / "fsw/config/fsw.toml",
        )

    def tearDown(self) -> None:
        self._tmp.cleanup()

    def campaign(self, seeds, jobs=2, tools=None, procs=None, timeout_s=2.0):
        specs = [hs_sil.RunSpec(s, sim_args=("--quiet",)) for s in seeds]
        return hs_sil.run_campaign(
            specs, tools or self.tools, self.tmp / "out", jobs=jobs, port_base=45000, timeout_s=timeout_s,
            criteria=hs_sil.Criteria(), log=io.StringIO(), procs=procs,
        )

    def test_campaign_against_stand_ins(self) -> None:
        report = self.campaign((1, 2, 3, 4, 5))
        by_seed = {r["seed"]: r for r in report["runs"]}
        self.assertEqual([r["seed"] for r in report["runs"]], [1, 2, 3, 4, 5])
        self.assertTrue(by_seed[1]["pass"], by_seed[1]["failures"])
        self.assertEqual(by_seed[2]["failures"], ["sim verdict: hover_ok false"])
        self.assertEqual(
            by_seed[3]["failures"],
            ["hs-sim exit 4 (hs-sim: bind 127.0.0.1:45000: Address already in use)", "no summary.json"],
        )
        self.assertIn("hs-sim timed out", by_seed[4]["failures"])
        # A run that raises (here: a truncated summary.json) is a failed run, not a lost campaign.
        self.assertEqual(len(by_seed[5]["failures"]), 1)
        self.assertTrue(by_seed[5]["failures"][0].startswith("runner error: JSONDecodeError"))
        self.assertEqual({r["port_base"] for r in report["runs"] if "port_base" in r}, {45000, 45200})
        self.assertIn("--quiet", (self.tmp / "out/seed-0001/commands.txt").read_text())
        self.assertEqual(report["aggregate"]["passed"], 1)
        self.assertFalse(report["interrupted"])

    def test_relay_between_the_pair(self) -> None:
        relay = self.tmp / "fake-relay"
        relay.write_text(FAKE_RELAY)
        relay.chmod(relay.stat().st_mode | stat.S_IXUSR)
        specs = [hs_sil.RunSpec(1, label="flight-00001", relay=(str(relay), "0", "--gnss-outage")),
                 hs_sil.RunSpec(1, label="flight-00002", relay=(str(relay), "1")),
                 hs_sil.RunSpec(1, label="flight-00003")]
        with self.assertRaises(ValueError):  # a relay needs two port bases per slot
            hs_sil.run_campaign(specs, self.tools, self.tmp / "out", 2, 45000, 2.0, hs_sil.Criteria(),
                                log=io.StringIO())
        seen: list[str] = []
        report = hs_sil.run_campaign(specs, self.tools, self.tmp / "out", 2, 45000, 2.0, hs_sil.Criteria(),
                                     log=io.StringIO(), slot_stride=400, on_result=lambda r: seen.append(r["name"]))
        self.assertEqual(sorted(seen), ["flight-00001", "flight-00002", "flight-00003"])
        ok, broken, plain = report["runs"]
        self.assertTrue(ok["pass"], ok["failures"])
        base = ok["port_base"]
        self.assertEqual(ok["relay"]["fault_start_met_s"], 15.0)
        self.assertEqual(ok["relay"]["args"][:2], ["0", "--gnss-outage"])
        args = ok["relay"]["args"]
        for opt, port in (("--sim-port-base", base), ("--fsw-port-base", base + 200),
                          ("--telemetry-forward", base + 100)):
            self.assertEqual(args[args.index(opt) + 1], str(port))
        cmds = (self.tmp / "out/flight-00001/commands.txt").read_text().splitlines()
        self.assertEqual(len(cmds), 3)  # fsw, relay, sim
        self.assertIn(f"--port-base {base + 200}", cmds[0])
        self.assertIn(f"--port-base {base} ", cmds[2])
        self.assertFalse(broken["pass"])
        self.assertEqual(broken["failures"], ["fault relay exit 1, no relay.json (fault-relay: bind 127.0.0.1:45000 failed)"])
        self.assertTrue(plain["pass"], plain["failures"])
        self.assertNotIn("relay", plain)
        self.assertEqual(len((self.tmp / "out/flight-00003/commands.txt").read_text().splitlines()), 2)

    def test_record_sensors_passes_a_per_run_log_path(self) -> None:
        tools = dataclasses.replace(self.tools, record_sensors=True)
        self.campaign((1,), tools=tools)
        cmds = (self.tmp / "out/seed-0001/commands.txt").read_text()
        self.assertIn("--record-sensors", cmds)
        self.assertIn(str(Path("seed-0001") / "sim" / hs_sil.SENSOR_LOG), cmds)
        self.campaign((1,))
        self.assertNotIn("--record-sensors", (self.tmp / "out/seed-0001/commands.txt").read_text())

    def test_wrapped_children_die_with_the_run(self) -> None:
        tools = dataclasses.replace(self.tools, fsw=self.wrapper)
        report = self.campaign((1,), tools=tools)
        self.assertTrue(report["runs"][0]["pass"], report["runs"][0]["failures"])
        child = int(Path(str(self.wrapper) + ".child").read_text())
        self.assertFalse(_alive(child), "grandchild of the fsw wrapper outlived the run")

    def test_stop_interrupts_running_pairs_and_skips_the_rest(self) -> None:
        procs = hs_sil.ProcessGroups()
        threading.Timer(0.5, procs.stopping.set).start()
        start = time.monotonic()
        report = self.campaign((6, 1, 2, 7), jobs=1, procs=procs, timeout_s=30.0)
        self.assertLess(time.monotonic() - start, 5.0)
        self.assertTrue(report["interrupted"])
        self.assertEqual(
            [r["failures"] for r in report["runs"]],
            [["interrupted"], ["not run (interrupted)"], ["not run (interrupted)"], ["not run (interrupted)"]],
        )
        pid = int((self.tmp / "out/seed-0006/sim/pid").read_text())
        self.assertFalse(_alive(pid), "hs-sim stand-in still running after the stop")
        self.assertFalse((self.tmp / "out/seed-0001").exists(), "a seed started after the stop")

    def test_sigint_to_the_runner_writes_a_partial_report_and_exits_130(self) -> None:
        out = self.tmp / "out-sigint"
        proc = subprocess.Popen(
            [sys.executable, str(Path(hs_sil.__file__)), "--fsw", str(self.tools.fsw), "--sim", str(self.tools.sim),
             "--seeds", "1,6,2,7", "--jobs", "1", "--out", str(out), "--port-base", "45400", "--timeout", "30"],
            cwd=REPO, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE,
        )
        deadline = time.monotonic() + 10
        while not (out / "seed-0006/sim/pid").exists() and time.monotonic() < deadline:
            time.sleep(0.05)
        proc.send_signal(signal.SIGINT)
        _, err = proc.communicate(timeout=10)
        self.assertEqual(proc.returncode, hs_sil.EXIT_INTERRUPTED, err.decode())
        report = json.loads((out / "report.json").read_text())
        self.assertTrue(report["interrupted"])
        self.assertEqual(
            [(r["seed"], r["pass"], r["failures"][:1]) for r in report["runs"]],
            [(1, True, []), (6, False, ["interrupted"]), (2, False, ["not run (interrupted)"]),
             (7, False, ["not run (interrupted)"])],
        )
        self.assertIn("**Interrupted**", (out / "report.md").read_text())
        self.assertFalse(_alive(int((out / "seed-0006/sim/pid").read_text())))
        self.assertFalse((out / "seed-0002").exists())

    def test_stale_seed_directories_are_removed(self) -> None:
        out = self.tmp / "out-stale"
        (out / "seed-0009").mkdir(parents=True)
        (out / "seed-0009/commands.txt").write_text("old")
        (out / "seed-other").mkdir()
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            rc = hs_sil.main(["--fsw", str(self.tools.fsw), "--sim", str(self.tools.sim), "--seeds", "1",
                              "--out", str(out), "--port-base", "45600"])
        self.assertEqual(rc, hs_sil.EXIT_OK)
        self.assertFalse((out / "seed-0009").exists())
        self.assertTrue((out / "seed-other").exists(), "only directories the runner wrote are removed")

    def test_main_exit_codes(self) -> None:
        self.assertEqual(hs_sil.main(["--fsw", "/nonexistent", "--sim", "/nonexistent"]), hs_sil.EXIT_USAGE)
        with tempfile.TemporaryDirectory() as tmp:
            self.assertEqual(
                hs_sil.main(["--fsw", __file__, "--sim", __file__, "--seeds", "2-1", "--out", tmp]),
                hs_sil.EXIT_USAGE,
            )
            plain = Path(tmp) / "not-executable"
            plain.write_text("")
            plain.chmod(0o644)
            self.assertEqual(
                hs_sil.main(["--fsw", str(plain), "--sim", str(self.tools.sim), "--out", tmp]),
                hs_sil.EXIT_USAGE,
            )


class ProcessGroupExit(unittest.TestCase):
    def test_stop_returns_only_when_the_group_is_gone(self) -> None:
        # The leader exits at once and leaves a member of its group behind.
        procs = hs_sil.ProcessGroups()
        proc = procs.start(["/bin/sh", "-c", "sleep 30 >/dev/null & echo $!"], subprocess.PIPE)
        assert proc.stdout is not None
        with proc.stdout:
            member = int(proc.stdout.readline())
        proc.wait()
        self.assertTrue(hs_sil._group_alive(proc.pid))
        procs.stop(proc)
        self.assertFalse(hs_sil._group_alive(proc.pid))
        self.assertFalse(_alive(member))

    def test_wait_reports_a_group_that_outlives_the_deadline(self) -> None:
        proc = subprocess.Popen(["sleep", "30"], start_new_session=True)
        try:
            self.assertFalse(hs_sil._wait_group_gone(proc.pid, 0.05))
        finally:
            proc.kill()
            proc.wait()
        self.assertTrue(hs_sil._wait_group_gone(proc.pid, 5.0))


if __name__ == "__main__":
    unittest.main()
