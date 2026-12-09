"""Unit tests of tools/sil/fdir_classes.py and tools/sil/sil_fdir.py's case tables (no flights).

    python3 -m unittest discover -s tools/sil -p test_fdir.py -v
"""

from __future__ import annotations

import sys
import tempfile
import tomllib
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fdir_classes as fc  # noqa: E402
import sil_fdir  # noqa: E402


def summary(**over):
    s = {
        "end": {"kind": "landed"},
        "pass": {"vehicle_intact": True, "touchdown_ok": True, "landing_position_ok": True,
                 "precision_landing_ok": True},
        "flight": {"liftoff_met_s": 3.0},
        "touchdown": {"met_s": 40.0},
        "touchdowns": [{"met_s": 40.0}],
        "landing": {"miss_distance_m": 0.1, "target_pad_name": "TP-1"},
    }
    for k, v in over.items():
        if isinstance(v, dict) and isinstance(s.get(k), dict):
            s[k] = {**s[k], **v}
        else:
            s[k] = v
    return s


def mode(met, to):
    return {"kind": "MODE_CHANGE", "met_s": met, "mode_to": to}


NOMINAL = [mode(3.0, "ASCENT"), mode(13.0, "HOVER"), mode(28.0, "TERMINAL_DESCENT"), mode(40.02, "LANDED")]


class ClassifyTest(unittest.TestCase):
    def test_on_target(self):
        self.assertEqual(fc.classify(summary(), NOMINAL)[0], fc.ON_TARGET)

    def test_safe_elsewhere(self):
        cls, why = fc.classify(summary(**{"pass": {"precision_landing_ok": False},
                                          "landing": {"miss_distance_m": 48.2, "target_pad_name": "TP-1"}}),
                               NOMINAL)
        self.assertEqual(cls, fc.SAFE_ELSEWHERE)
        self.assertIn("48.20 m", why[0])

    def test_hard_contact(self):
        self.assertEqual(fc.classify(summary(**{"pass": {"touchdown_ok": False}}), NOMINAL)[0], fc.HARD_LANDING)

    def test_lost(self):
        s = summary(end={"kind": "vehicle_lost", "loss": "tip_over"}, **{"pass": {"vehicle_intact": False}})
        self.assertEqual(fc.classify(s, NOMINAL)[0], fc.LOST)
        s["end"]["loss"] = "hard_touchdown"
        self.assertEqual(fc.classify(s, NOMINAL)[0], fc.HARD_LANDING)

    def test_fsw_impact_never_sets_the_class(self):
        # fsw's HARD_IMPACT on its estimate, no LANDED; the truth at rest within the limits: the
        # simulator's verdict decides (7.2), and the self-report records the disagreement.
        code = fc.hs_sil.INFO_CODES.index("HARD_IMPACT")
        ev = NOMINAL[:-1] + [{"kind": "INFO", "code": code, "met_s": 40.1}]
        cls, why = fc.classify(summary(), ev)
        self.assertEqual(cls, fc.ON_TARGET)
        self.assertIn("HARD_IMPACT", why[0])
        self.assertEqual(fc.self_report(summary(), ev), {"fsw_hard_impact": True, "truth_outside": False})
        cls, _ = fc.classify(summary(**{"pass": {"precision_landing_ok": False}}), ev)
        self.assertEqual(cls, fc.SAFE_ELSEWHERE)

    def test_self_report_both_ways(self):
        self.assertEqual(fc.self_report(summary(), NOMINAL), {"fsw_hard_impact": False, "truth_outside": False})
        hard = summary(**{"pass": {"touchdown_ok": False}})
        self.assertEqual(fc.self_report(hard, NOMINAL), {"fsw_hard_impact": False, "truth_outside": True})
        lost = summary(end={"kind": "vehicle_lost", "loss": "hard_touchdown"}, touchdown=None)
        self.assertTrue(fc.self_report(lost, NOMINAL)["truth_outside"])
        self.assertIsNone(fc.self_report(None, NOMINAL))

    def test_an_abort_that_ends_on_the_pad(self):
        ev = [mode(2.0, "ASCENT"), mode(2.6, "ABORT"), mode(3.1, "LANDED"), mode(8.1, "IDLE")]
        never = summary(end={"kind": "settled_on_pad"}, touchdown=None, touchdowns=[],
                        flight={"liftoff_met_s": None, "max_altitude_m": -0.0004})
        cls, why = fc.classify(never, ev)
        self.assertEqual(cls, fc.SAFE_ELSEWHERE)
        self.assertIn("never left the pad", why[0])
        hop = summary(end={"kind": "settled_on_pad"}, touchdown=None, touchdowns=[],
                      flight={"liftoff_met_s": 2.87, "max_altitude_m": 0.041},
                      pad_contacts=[{"met_s": 3.2, "vertical_speed_mps": 0.6}])
        cls, why = fc.classify(hop, ev)
        self.assertEqual(cls, fc.SAFE_ELSEWHERE)
        self.assertIn("1 contact(s)", why[0])
        # At rest on the pad but fsw never LANDED: not safe.
        self.assertEqual(fc.classify(never, ev[:2])[0], fc.TIMEOUT)

    def test_false_landed(self):
        ev = NOMINAL[:-1] + [mode(39.5, "LANDED")]
        self.assertEqual(fc.classify(summary(), ev)[0], fc.FALSE_LANDED)
        ev = NOMINAL[:-1] + [mode(39.97, "LANDED")]  # within the margin
        self.assertEqual(fc.classify(summary(), ev)[0], fc.ON_TARGET)

    def test_refused(self):
        s = summary(touchdown=None, touchdowns=[], flight={"liftoff_met_s": None})
        ev = [{"kind": "CMD_NACK", "code": 7, "met_s": 2.0}]
        self.assertEqual(fc.classify(s, ev)[0], fc.REFUSED)
        self.assertEqual(fc.classify(s, [])[0], fc.TIMEOUT)

    def test_timeout_without_landed(self):
        # A touchdown, but the run ended without the vehicle at rest (the engine still on).
        self.assertEqual(fc.classify(summary(end={"kind": "duration_reached"}), NOMINAL[:-1])[0], fc.TIMEOUT)

    def test_invalid_run(self):
        self.assertEqual(fc.classify(None, None)[0], fc.INVALID_RUN)
        self.assertEqual(fc.classify(summary(end={"kind": "host_stall"}), NOMINAL)[0], fc.INVALID_RUN)
        self.assertEqual(fc.classify(summary(), NOMINAL, ["relay: exit 1"])[0], fc.INVALID_RUN)
        # The simulator's truth decides a loss even when a tool failed.
        lost = summary(end={"kind": "vehicle_lost", "loss": "tip_over"}, **{"pass": {"vehicle_intact": False}})
        self.assertEqual(fc.classify(lost, None, ["no events"])[0], fc.LOST)

    def test_an_fsw_crash_is_lost_not_a_host_fault(self):
        # afap: a crashed fsw leaves a frame unanswered, and hs-sim ends the run as host_stall.
        stalled = summary(end={"kind": "host_stall", "tick": 1230, "waited_ms": 131})
        tool = ["host stall: no answer to SensorFrame(1230) in 131 ms", "no execution-time statistics in hs-fsw output"]
        for rc, why in ((-11, "signal 11"), (1, "exit 1"), (8, "exit 8")):
            crash = fc.fsw_crash({"fsw_exit": rc}, stalled)
            self.assertIn(why, crash)
            cls, reasons = fc.classify(stalled, NOMINAL[:3], tool, crash)
            self.assertEqual(cls, fc.LOST)
            self.assertTrue(reasons[0].startswith("fsw_crash"))
        # A stalled host: fsw lost lockstep (exit 4), or exited cleanly, or was never waited for.
        for rc in (4, 0, None):
            self.assertIsNone(fc.fsw_crash({"fsw_exit": rc}, stalled))
            self.assertEqual(fc.classify(stalled, NOMINAL, tool, fc.fsw_crash({"fsw_exit": rc}, stalled))[0],
                             fc.INVALID_RUN)
        # fsw exiting non-zero after hs-sim ended the flight on its own terms is not a crash in flight.
        self.assertIsNone(fc.fsw_crash({"fsw_exit": 1}, summary()))

    def test_every_class_mapped(self):
        self.assertEqual(set(fc.MC_CLASS), set(fc.CLASSES))
        self.assertTrue(set(fc.SAFE) <= set(fc.CLASSES))


class EventsTest(unittest.TestCase):
    def test_modes_and_faults(self):
        ev = NOMINAL + [{"kind": "FAULT_RAISED", "fault": "GNSS_LOST"}, {"kind": "FAULT_RAISED", "fault": "GNSS_LOST"},
                        {"kind": "FAULT_RAISED", "fault": "NAV_INVALID"}]
        self.assertEqual(fc.modes_entered(ev), ["ASCENT", "HOVER", "TERMINAL_DESCENT", "LANDED"])
        self.assertEqual(fc.first_mode_entry(ev, "HOVER"), 13.0)
        self.assertIsNone(fc.first_mode_entry(ev, "ABORT"))
        self.assertEqual(fc.faults_raised(ev), ["GNSS_LOST", "NAV_INVALID"])

    def test_decode_isolation(self):
        self.assertEqual(fc.decode_isolation(122), {"reason": "CROSS_COMPARE", "kind": "GNSS", "unit": "C"})
        self.assertEqual(fc.decode_isolation(210), {"reason": "IMPLAUSIBLE", "kind": "IMU", "unit": "A"})
        self.assertEqual(fc.decode_isolation(321.0), {"reason": "TIE_BREAK", "kind": "GNSS", "unit": "B"})
        self.assertEqual(fc.decode_isolation(421), {"reason": "CALIBRATION", "kind": "GNSS", "unit": "B"})


class CasesTest(unittest.TestCase):
    def test_the_46_flights(self):
        cases = sil_fdir.load_cases()
        ids = [c["id"] for c in cases]
        catalogue = [f"S{i}" for i in range(1, 15)] + ["S9c"] + [f"L{i}" for i in range(1, 6)] + ["C1"]
        self.assertTrue(set(catalogue) <= set(ids), set(catalogue) - set(ids))
        flights = sum(len(c["seeds"]) for c in cases)
        self.assertEqual(flights, 46)
        for c in cases:
            self.assertIn(c["class"], ("SAFE", *fc.CLASSES), c["id"])
            for iso in c.get("isolate", []) + c.get("isolate_optional", []):
                kind, unit, reason = iso.split()
                self.assertIn(kind, fc.KINDS.values(), c["id"])
                self.assertIn(unit, fc.UNITS, c["id"])
                self.assertIn(reason, fc.REASONS.values(), c["id"])
            if c["id"].startswith("R"):
                self.assertFalse(c["management"], c["id"])
                self.assertEqual(tuple(c["seeds"]), sil_fdir.ABORT_SEEDS)
            elif c["id"].startswith("H"):
                self.assertEqual(tuple(c["seeds"]), sil_fdir.LONG_SEEDS)
                self.assertTrue(c["reserve"], c["id"])
                self.assertEqual(c["height"]["unit"], "all" if c["management"] else "A", c["id"])
            else:
                self.assertTrue(c["management"], c["id"])
                self.assertEqual(list(c["seeds"]), [1])

    def test_a_height_case_fault_table(self):
        case = next(c for c in sil_fdir.load_cases() if c["id"] == "H3-ON")
        with tempfile.TemporaryDirectory() as d:
            table = tomllib.loads(sil_fdir.height_faults(case, Path(d)).read_text(encoding="utf-8"))
        self.assertEqual(table["faults"], [{"sensor": "gnss", "unit": "all", "kind": "bias", "quantity": "position",
                                            "magnitude": [0.0, 0.0, -20.0], "id": "H3-ON", "after": "DESCENT",
                                            "onset_s": 0.3}])
        self.assertEqual(sil_fdir.propellant_reserve(sil_fdir.ROOT / "config/vehicle.toml"), 40.0)


if __name__ == "__main__":
    unittest.main()
