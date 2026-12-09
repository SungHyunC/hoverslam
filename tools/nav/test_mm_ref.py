"""Tests of the measurement-management reference (mm_ref.py, docs/nav.md section 12).

    python3 -m unittest discover -s tools/nav -p test_mm_ref.py -v
"""

from __future__ import annotations

import copy
import json
import math
import sys
import tomllib
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import hs_nav_ref as ref  # noqa: E402
import make_reference_vector_mm as gen  # noqa: E402
import mm_ref  # noqa: E402
import navfiles  # noqa: E402

ROOT = HERE.parent.parent


def configs() -> dict:
    out = {}
    for name in ("vehicle", "site", "nav"):
        with open(ROOT / "config" / f"{name}.toml", "rb") as f:
            out[name] = tomllib.load(f)
    return out


class ConfigTest(unittest.TestCase):
    def test_the_repository_ships_management_off(self):
        c = configs()
        m = mm_ref.mgmt_params_from_config(c["vehicle"], c["nav"])
        self.assertFalse(m.enabled)
        self.assertEqual(m.gnss_position_threshold_m, [3.0, 3.0, 6.0])
        self.assertEqual(m.imu_mount_body_m[0], [0.0, 0.0, 0.0])
        # Unit A is what the stage-2 filter reads.
        p = ref.params_from_config(c["vehicle"], c["site"], c["nav"])
        self.assertEqual(p.gnss_antenna_body_m, m.gnss_antenna_body_m[0])
        self.assertEqual(p.altimeter_mount_body_m, m.altimeter_mount_body_m[0])

    def test_section_9_2_checks(self):
        c = configs()
        for sec, key, value in (
            ("management", "enabled", 1),
            ("imu_management", "window_frames", 0),
            ("imu_management", "isolate_frames", 1001),
            ("gnss_management", "position_threshold_m", [3.0, 0.0, 6.0]),
            ("gnss_management", "set_change_sigma_m", [0.1, -0.1, 0.2]),
            ("altimeter_management", "threshold_m", math.nan),
            ("monitor", "nis_window", 0),
            ("monitor", "gnss_nis_limit", -1.0),
            ("gnss_management", "tie_break_separation", 0.0),
            ("altimeter_management", "tie_break_separation", 1.5),
            ("imu_management", "set_change_misalignment_rad", -0.001),
        ):
            nav = copy.deepcopy(c["nav"])
            nav[sec][key] = value
            with self.assertRaises(ValueError, msg=f"{sec}.{key} = {value}"):
                ref.validate_nav(nav)
        nav = copy.deepcopy(c["nav"])
        nav["monitor"]["extra"] = 1
        with self.assertRaisesRegex(ValueError, "monitor.extra"):
            ref.validate_nav(nav)
        nav = copy.deepcopy(c["nav"])
        del nav["imu_management"]
        with self.assertRaisesRegex(ValueError, "imu_management"):
            ref.validate_nav(nav)


class FusionTest(unittest.TestCase):
    def test_median_and_mean(self):
        for a, b, c in ((1.0, 2.0, 3.0), (3.0, 1.0, 2.0), (2.0, 3.0, 1.0), (1.0, 1.0, 5.0), (-0.0, 0.0, 1.0)):
            self.assertEqual(mm_ref.median3(a, b, c), sorted([a, b, c])[1])
        self.assertEqual(mm_ref.fuse([[1.0, 4.0], [3.0, 0.0]]), [2.0, 2.0])
        self.assertEqual(mm_ref.fuse([[1.0, 9.0], [5.0, 0.0], [3.0, 4.0]]), [3.0, 4.0])

    def test_two_of_three_isolates_only_the_odd_one(self):
        k = mm_ref.KindManager(mm_ref.KIND_IMU, [1.0], window=2, isolate_after=2, implausible_after=3)
        events = []
        # Epoch 1 fills the window, epochs 2 and 3 find unit 2 the odd one out: isolated at 3.
        for _ in range(2):
            fused = k.compare_and_fuse({0: [0.0], 1: [0.1], 2: [5.0]}, events)
            self.assertEqual(fused, [0.1])  # the median hides the odd one meanwhile
        self.assertEqual(k.isolated, [False, False, False])
        fused = k.compare_and_fuse({0: [0.0], 1: [0.1], 2: [5.0]}, events)
        self.assertEqual(fused, [0.05])
        self.assertEqual(k.isolated, [False, False, True])
        self.assertEqual(k.statistic[2], 0.0)
        self.assertEqual(events, [("SENSOR_ISOLATED", 1 * 100 + 1 * 10 + 2)])
        self.assertEqual(k.set_status(), mm_ref.DUPLEX)

    def test_the_odd_run_holds_while_one_of_three_is_missing(self):
        k = mm_ref.KindManager(mm_ref.KIND_IMU, [1.0], window=1, isolate_after=3, implausible_after=3)
        events = []
        k.compare_and_fuse({0: [0.0], 1: [0.1], 2: [5.0]}, events)
        k.compare_and_fuse({0: [0.0], 1: [0.1], 2: [5.0]}, events)
        self.assertEqual(k.odd_run[2], 2)
        k.compare_and_fuse({0: [0.0], 2: [5.0]}, events)  # unit 1 missing: |S| = 2 < live = 3
        self.assertEqual(k.odd_run[2], 2)
        k.compare_and_fuse({0: [0.0], 1: [0.1], 2: [5.0]}, events)
        self.assertTrue(k.isolated[2])

    def test_dropout_excludes_but_implausible_latches(self):
        k = mm_ref.KindManager(mm_ref.KIND_GNSS, [1.0], window=2, isolate_after=2, implausible_after=3)
        events = []
        for _ in range(10):
            k.compare_and_fuse({1: [0.0], 2: [0.0]}, events)
        self.assertFalse(k.isolated[0])
        self.assertEqual(k.health[0], mm_ref.NO_SAMPLE)
        self.assertEqual(k.excluded[0], 10)
        self.assertEqual(k.usable(), [1, 2])  # live but not taking part: not counted
        self.assertEqual(k.set_status(), mm_ref.DUPLEX)
        for _ in range(3):
            k.judge(1, False, events)
        self.assertTrue(k.isolated[1])
        self.assertEqual(k.reason[1], mm_ref.REASON_IMPLAUSIBLE)

    def test_two_disagreeing_imus_are_averaged(self):
        k = mm_ref.KindManager(mm_ref.KIND_IMU, [1.0], window=1, isolate_after=1, implausible_after=3)
        k.isolated[2] = True
        self.assertEqual(k.compare_and_fuse({0: [0.0], 1: [5.0]}, []), [2.5])
        self.assertEqual(k.set_status(), mm_ref.DUPLEX_DISAGREE)


def tie_breaker(window=3, persist=2, gate=9.0, separation=0.25):
    k = mm_ref.KindManager(mm_ref.KIND_GNSS, [1.0], window=window, isolate_after=persist,
                           implausible_after=3, gate=gate, separation=separation)
    k.isolated[2] = True
    return k


class TieBreakTest(unittest.TestCase):
    """Section 12.11: window means against the filter at tau, full S, persistence, separation."""

    @staticmethod
    def ev(ra, rb):
        return lambda: ({0: [ra], 1: [rb]}, [[1.0]])  # S = 1: d2 = residual^2

    def test_isolates_the_far_unit_after_the_window_and_persistence(self):
        k = tie_breaker()
        events = []
        out = [k.compare_and_fuse({0: [0.0], 1: [5.0]}, events, self.ev(0.1, 5.1)) for _ in range(4)]
        # Epochs 1-2 fill the pair window and the residual windows; 3 and 4 give the verdict.
        self.assertEqual(out[:3], [[2.5], [2.5], None])
        self.assertEqual(events, [("SENSOR_ISOLATED", 3 * 100 + 2 * 10 + 1)])
        self.assertEqual(out[3], [0.0])

    def test_declines_when_the_near_unit_is_not_clearly_near(self):
        k = tie_breaker()
        for n in range(10):
            out = k.compare_and_fuse({0: [0.0], 1: [5.0]}, [], self.ev(-1.6, 3.4))
            self.assertEqual(out, [2.5] if n < 2 else None)  # the pair window fills first
        self.assertEqual(k.set_status(), mm_ref.DUPLEX_DISAGREE)
        self.assertEqual(k.isolated, [False, False, True])

    def test_declines_when_the_far_unit_is_within_the_gate(self):
        k = tie_breaker()
        for n in range(10):
            out = k.compare_and_fuse({0: [0.0], 1: [5.0]}, [], self.ev(0.0, 2.9))
            self.assertEqual(out, [2.5] if n < 2 else None)
        self.assertFalse(k.isolated[1])

    def test_declines_without_a_filter_state(self):
        k = tie_breaker()
        for n in range(10):
            out = k.compare_and_fuse({0: [0.0], 1: [5.0]}, [], lambda: None)
            self.assertEqual(out, [2.5] if n < 2 else None)
        self.assertEqual(k.tie_windows, [[], [], []])

    def test_a_changing_verdict_restarts_the_persistence(self):
        k = tie_breaker(window=1, persist=2)
        events = []
        k.compare_and_fuse({0: [0.0], 1: [5.0]}, events, self.ev(0.0, 4.0))
        k.compare_and_fuse({0: [0.0], 1: [5.0]}, events, self.ev(4.0, 0.0))
        self.assertEqual(events, [])
        k.compare_and_fuse({0: [0.0], 1: [5.0]}, events, self.ev(4.0, 0.0))
        self.assertEqual(events, [("SENSOR_ISOLATED", 320)])


class EpochTest(unittest.TestCase):
    """Section 12.10: epochs by measurement time."""

    def setUp(self):
        self.k = mm_ref.KindManager(mm_ref.KIND_GNSS, [1.0], window=5, isolate_after=3, implausible_after=3)
        self.e = mm_ref.EpochAssembler(60_000)

    def offer(self, u, t, met):
        self.e.offer(self.k, u, t, [float(u)], True, met, [])

    def test_waits_for_every_usable_unit_then_runs(self):
        self.offer(0, 100_000, 150_000)
        self.offer(1, 100_000, 150_000)
        self.assertIsNone(self.e.take(self.k, 150_000))
        self.offer(2, 100_000, 160_000)
        self.assertEqual(self.e.take(self.k, 160_000), (100_000, {0: [0.0], 1: [1.0], 2: [2.0]}))

    def test_runs_without_a_unit_after_the_latency_and_a_later_fix_is_late(self):
        self.offer(0, 100_000, 150_000)
        self.offer(1, 100_000, 150_000)
        self.assertIsNone(self.e.take(self.k, 150_000))
        self.assertEqual(self.e.take(self.k, 160_000), (100_000, {0: [0.0], 1: [1.0]}))
        self.offer(2, 100_000, 250_000)
        self.assertEqual(self.k.health[2], mm_ref.NO_SAMPLE)
        self.assertIsNone(self.e.pending[2])
        self.assertIsNone(self.e.take(self.k, 250_000))

    def test_sequence(self):
        events = []
        self.e.offer(self.k, 0, 0, [0.0], True, 0, events)  # met 0 is in sequence
        self.assertEqual(self.k.health[0], mm_ref.OK)
        self.e.offer(self.k, 0, 0, [0.0], True, 10_000, events)  # not after the last one
        self.assertEqual(self.k.health[0], mm_ref.IMPLAUSIBLE)
        self.e.offer(self.k, 1, 20_000, [0.0], True, 10_000, events)  # after met_us
        self.assertEqual(self.k.health[1], mm_ref.IMPLAUSIBLE)
        self.assertIsNone(self.e.last_time[1])


class RangeTest(unittest.TestCase):
    def test_a_healthy_unit_at_its_range_is_plausible(self):
        c = configs()
        m = mm_ref.mgmt_params_from_config(c["vehicle"], c["nav"])
        lim = mm_ref.range_limits(m)
        self.assertAlmostEqual(lim.altimeter_high, 100.24, places=12)
        self.assertAlmostEqual(lim.altimeter_low, -0.24, places=12)
        self.assertTrue(mm_ref.within([m.accel_range_mps2 + 0.05, 0.0, 0.0], [lim.accel] * 3))
        self.assertFalse(mm_ref.within([1e300, 0.0, 0.0], [lim.accel] * 3))
        self.assertFalse(mm_ref.within([math.nan], [1.0]))


class StageTwoEquivalenceTest(unittest.TestCase):
    """Management off: the filter on unit A, bit for bit (docs/fdir.md section 9)."""

    def test_reference_vector_through_the_wire_layout(self):
        vector = json.loads((ROOT / "interface" / "nav" / "reference_vector.json").read_text(encoding="utf-8"))
        params = ref.Params.from_dict(vector["params"])
        c = configs()
        off = mm_ref.mgmt_params_from_config(c["vehicle"], c["nav"])
        managed = mm_ref.ManagedNavFilter(params, off)
        plain = ref.NavFilter(params)
        for frame in vector["frames"]:
            wire = navfiles.to_wire(frame)
            wire.setdefault("imu_count", [0] * 3)
            got, mr = managed.step(wire)
            self.assertIsNone(mr)
            self.assertEqual(got, plain.step(frame))


# Error-state index of each state number except q (section 8.3): p, v; then b_a, b_g, b_p, b_h.
STATE_SIGMA_INDEX = list(range(6)) + [None] * 4 + list(range(9, 19))


def diag_index(i: int) -> int:
    return i * ref.N - i * (i - 1) // 2


def agree(a, b, scale, tol=1e-9) -> bool:
    """Section 8.3 for one number."""
    if a == b:
        return True
    if math.isnan(a) or math.isnan(b) or not math.isfinite(scale):
        return False
    return abs(a - b) <= tol * scale


class ReferenceVectorTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.committed = gen.load()
        cls.cases = {c["name"]: c for c in cls.committed["cases"]}

    def test_the_committed_vector_is_the_generated_one(self):
        self.assertEqual(gen.OUT.read_text(encoding="utf-8"), gen.text(gen.generate()),
                         "regenerate with python3 tools/nav/make_reference_vector_mm.py")

    def test_every_branch_is_taken(self):
        def events(name):
            return {(e["event"], e["value"]) for e in self.cases[name]["expected"]["events"]
                    if e["event"] != "GNSS_CALIBRATED"}

        self.assertEqual(events("main"), {
            ("SENSOR_ISOLATED", 111),  # IMU B, cross-comparison
            ("SENSOR_ISOLATED", 122),  # receiver C, cross-comparison
            ("SENSOR_ISOLATED", 130),  # altimeter A, cross-comparison
            ("SENSOR_ISOLATED", 232),  # altimeter C, implausible
            ("SENSOR_ISOLATED", 321),  # receiver B, tie-break
            ("SENSOR_ISOLATED", 331),  # altimeter B, tie-break
            ("NAV_MONITOR_CHANGE", 8.0), ("NAV_MONITOR_CHANGE", 0.0),
        })
        self.assertEqual(events("latency"), {("SENSOR_ISOLATED", 421)})  # receiver B, calibration
        self.assertEqual(events("tilt"), {("SENSOR_ISOLATED", 212)})  # IMU C, implausible
        self.assertEqual(events("slow_ramp"), {("SENSOR_ISOLATED", 122)})  # B never isolated
        mg = {n: c["expected"]["management"] for n, c in self.cases.items()}
        statuses = {(i, s) for c in mg.values() for r in c for i, s in enumerate(r["set_status"])}
        for kind, status in ((0, mm_ref.DUPLEX_DISAGREE), (1, mm_ref.DUPLEX_DISAGREE),
                             (1, mm_ref.SIMPLEX), (2, mm_ref.SET_NONE)):
            self.assertIn((kind, status), statuses)
        healths = {h for c in mg.values() for r in c for k in r["health"] for h in k}
        self.assertTrue({mm_ref.NO_SAMPLE, mm_ref.IMPLAUSIBLE, mm_ref.SUSPECT} <= healths)
        self.assertEqual(mg["latency"][-1]["set_status"][1], mm_ref.SIMPLEX)  # C live, never taking part
        tilt = [r["fused"]["altimeter_count"] for r in mg["tilt"]]
        self.assertEqual(len(set(tilt[150:])), 1)  # aligned at this tilt: every epoch skipped
        self.assertTrue(any(r["fused"]["altimeter_valid"] for r in mg["main"]))

    def test_replaying_the_frames_gives_the_expected_output(self):
        for case in self.committed["cases"]:
            with self.subTest(case=case["name"]):
                params = ref.Params.from_dict(case["params"])
                mgmt = mm_ref.MgmtParams.from_dict(case["management"])
                got = gen.run(params, mgmt, case["frames"])
                want = case["expected"]
                # Management: exactly (the JSON round trip turns NaN into "nan" on both sides).
                got_m = json.loads(json.dumps(gen.json_safe(got["management"])))
                self.assertEqual(len(got_m), len(want["management"]))
                for k, (a, b) in enumerate(zip(got_m, gen.json_safe(want["management"]))):
                    self.assertEqual(a, b, f"management record of frame {k}")
                self.assertEqual(json.loads(json.dumps(gen.json_safe(got["events"]))),
                                 gen.json_safe(want["events"]))
                # The filter: section 8.3.
                self.assertEqual(len(got["nav"]), len(want["nav"]))
                for a, b in zip(got["nav"], want["nav"]):
                    for key in ("frame", "nav_status", "fused_met_us", "counts"):
                        self.assertEqual(a[key], b[key], (b["frame"], key))
                    cov = b["covariance"]
                    for i, (x, y) in enumerate(zip(a["state"], b["state"])):
                        j = STATE_SIGMA_INDEX[i]
                        scale = 1.0 if j is None else abs(y) + math.sqrt(cov[diag_index(j)])
                        self.assertTrue(agree(x, y, scale), (b["frame"], "state", i))
                    for i in range(ref.N):
                        for j in range(i, ref.N):
                            n = diag_index(i) + (j - i)
                            scale = math.sqrt(cov[diag_index(i)] * cov[diag_index(j)])
                            self.assertTrue(agree(a["covariance"][n], cov[n], scale), (b["frame"], "cov", i, j))


if __name__ == "__main__":
    unittest.main()
