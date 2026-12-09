"""Unit tests of tools/sil/fdir_campaign.py (no flights).

    python3 -m unittest discover -s tools/sil -p test_fdir_campaign.py -v
"""

from __future__ import annotations

import math
import sys
import tomllib
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fdir_campaign as fcm  # noqa: E402
import drift_twins as dt  # noqa: E402
import fdir_classes as fc  # noqa: E402

CAMPAIGNS = sorted((Path(__file__).resolve().parent / "campaigns" / "stage3").glob("fdir_*.toml"))
REF = {"modes": {"ASCENT": 3.0, "HOVER": 13.0, "DIVERT": 16.0, "TERMINAL_DESCENT": 28.4, "DESCENT": 25.0,
                 "ABORT": 20.0},
       "touchdown_met_s": 40.0}


def campaign(name: str) -> fcm.Campaign:
    return fcm.load_campaign(next(p for p in CAMPAIGNS if p.stem == name))


class CampaignFilesTest(unittest.TestCase):
    def test_all_load(self):
        names = {p.stem for p in CAMPAIGNS}
        self.assertEqual(names, {"fdir_sensor_faults", "fdir_second_fault", "fdir_pad", "fdir_common_drift",
                                 "fdir_relay_faults", "fdir_control"})
        sizes = {p.stem: fcm.load_campaign(p).flights for p in CAMPAIGNS}
        self.assertEqual(sizes, {"fdir_sensor_faults": 3000, "fdir_second_fault": 300, "fdir_pad": 100,
                                 "fdir_common_drift": 100, "fdir_relay_faults": 1000, "fdir_control": 1000})

    def test_configuration(self):
        self.assertFalse(campaign("fdir_relay_faults").management)
        for n in ("fdir_sensor_faults", "fdir_second_fault", "fdir_pad", "fdir_common_drift", "fdir_control"):
            self.assertTrue(campaign(n).management, n)
        self.assertEqual(campaign("fdir_sensor_faults").cases, fcm.SINGLE_CASES)

    def test_rejects_unknown(self):
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "c.toml"
            p.write_text('[campaign]\nname="x"\ntype="nope"\nflights=1\nseed=1\n', encoding="utf-8")
            with self.assertRaises(ValueError):
                fcm.load_campaign(p)


class DrawTest(unittest.TestCase):
    def test_deterministic_and_independent_of_the_subset(self):
        c = campaign("fdir_sensor_faults")
        a = [fcm.draw_flight(c, k) for k in range(1, 40)]
        b = [fcm.draw_flight(c, k) for k in range(39, 0, -1)][::-1]
        self.assertEqual(a, b)

    def test_phase_selects_the_mission(self):
        c = campaign("fdir_sensor_faults")
        roles = {m.name: m.role for m in c.missions}
        seen = set()
        for k in range(1, 400):
            p = fcm.draw_flight(c, k)
            seen.add(p["phase"])
            self.assertEqual(roles[p["mission"]], fcm.ROLE_OF_PHASE.get(p["phase"], "landing"), p)
            self.assertIn(p["fault"]["case"], fcm.SINGLE_CASES)
            self.assertEqual(len(set(map(str, p["fault"]["units"]))), len(p["fault"]["units"]))
        self.assertEqual(seen, set(fcm.PHASES))

    def test_pad_alternates(self):
        c = campaign("fdir_pad")
        cases = [fcm.draw_flight(c, k)["fault"]["case"] for k in range(1, 101)]
        self.assertEqual(cases.count("S9"), 50)
        self.assertEqual(cases.count("L5"), 50)

    def test_second(self):
        c = campaign("fdir_second_fault")
        for k in range(1, 120):
            p = fcm.draw_flight(c, k)
            f = p["fault"]
            if f["type"] == "named":
                self.assertIsNone(p["phase"])
                self.assertEqual(c.missions_of("landing")[0].role, "landing")
                self.assertIn(p["mission"], [m.name for m in c.missions_of("landing")])
            else:
                self.assertEqual(f["type"], "pair")
                if f["same_kind"]:
                    self.assertFalse(set(map(str, f["units"])) & set(map(str, f["then_units"])), f)

    def test_second_groups_exactly_a_third_each(self):
        # Section 7.1: 100 each of S13, S14 and the pairs, by flight index, not drawn.
        c = campaign("fdir_second_fault")
        groups = {"S13": 0, "S14": 0, "pair": 0}
        for k in range(1, c.flights + 1):
            f = fcm.draw_flight(c, k)["fault"]
            groups[f["case"] if f["type"] == "named" else "pair"] += 1
        self.assertEqual(groups, {"S13": 100, "S14": 100, "pair": 100})


class ResolveTest(unittest.TestCase):
    def test_phase_windows(self):
        mode, off, span, ok = fcm.phase_window("DIVERT", REF)
        self.assertEqual((mode, off, ok), ("DIVERT", 0.0, True))
        self.assertAlmostEqual(span, 12.4)
        mode, off, span, ok = fcm.phase_window("LAST_2S", REF)
        self.assertEqual((mode, span, ok), ("TERMINAL_DESCENT", 2.0, True))
        self.assertAlmostEqual(off, 40.0 - 2.0 - 28.4)
        mode, off, span, ok = fcm.phase_window("TERMINAL_DESCENT", REF)
        self.assertAlmostEqual(span, 40.0 - 2.0 - 28.4)
        self.assertEqual(fcm.phase_window("ABORT", {"modes": {}}), ("ABORT", 0.0, fcm.DEFAULT_SPAN_S["ABORT"], False))

    def test_sim_fault_placed_in_its_phase(self):
        c = campaign("fdir_sensor_faults")
        for k in range(1, 60):
            p = fcm.draw_flight(c, k)
            r = fcm.resolve(c, p, REF)
            mode, off, span, _ = fcm.phase_window(p["phase"], REF)
            self.assertEqual(r["after"], mode)
            self.assertTrue(off - 1e-6 <= r["onset_s"] <= off + span + 1e-6)
            for e in r["entries"]:
                self.assertEqual((e["after"], e["onset_s"]), (mode, r["onset_s"]))
                self.assertNotIn("height_m", e)
            # The table hs-sim reads back is the same.
            back = tomllib.loads(fcm.faults_toml(r["entries"]))["faults"]
            self.assertEqual(len(back), len(r["entries"]))
            for x, y in zip(back, r["entries"]):
                for key, v in y.items():
                    if isinstance(v, float) and math.isnan(v):
                        self.assertTrue(math.isnan(x[key]))
                    else:
                        self.assertEqual(x[key], v, key)

    def test_relay_uses_after_mode(self):
        c = campaign("fdir_relay_faults")
        for k in range(1, 30):
            r = fcm.resolve(c, fcm.draw_flight(c, k), REF)
            self.assertNotIn("--after-hover-s", r["relay_args"])
            i = r["relay_args"].index("--after-mode")
            self.assertEqual(r["relay_args"][i + 1], r["after"])
            self.assertEqual(r["entries"], [])

    def test_pair_second_after_the_first(self):
        c = campaign("fdir_second_fault")
        lat = fcm.load_latency_bounds()
        for k in range(1, 80):
            p = fcm.draw_flight(c, k)
            if p["fault"]["type"] != "pair":
                continue
            r = fcm.resolve(c, p, REF)
            self.assertGreaterEqual(r["second_onset_s"], r["onset_s"] + lat[p["fault"]["case"]] + fcm.PAIR_GAP_S[0] - 1e-6)
            ids = [e["id"] for e in r["entries"]]
            self.assertEqual(len(ids), len(set(ids)))

    def test_control_has_no_fault(self):
        c = campaign("fdir_control")
        p = fcm.draw_flight(c, 1)
        self.assertIsNone(p["fault"])
        self.assertEqual(fcm.resolve(c, p, None)["entries"], [])


class GateTest(unittest.TestCase):
    def rec(self, cls, **kw):
        return {"class": cls, "flight": 1, "isolations": [], "stage3_faults": [], "detection": {"detected": False},
                **kw}

    def test_control_gate(self):
        c = campaign("fdir_control")
        recs = [self.rec(fc.ON_TARGET), self.rec(fc.ON_TARGET, isolations=[{"kind": "GNSS"}])]
        failures, _ = fcm.gate(c, fcm.campaign_stats(c, recs), full=False)
        self.assertTrue(any("isolation" in f for f in failures), failures)

    def test_pad_gate(self):
        c = campaign("fdir_pad")
        st = fcm.campaign_stats(c, [self.rec(fc.REFUSED), self.rec(fc.ON_TARGET)])
        self.assertEqual(st["overall"]["safe"], 1)
        failures, _ = fcm.gate(c, st, full=False)
        self.assertIn("1 flight(s) not REFUSED", failures)

    def test_bound_only_on_the_full_campaign(self):
        c = campaign("fdir_sensor_faults")
        st = fcm.campaign_stats(c, [self.rec(fc.ON_TARGET)] * 10)
        failures, notes = fcm.gate(c, st, full=False)
        self.assertEqual(failures, [])
        self.assertTrue(notes)
        failures, _ = fcm.gate(c, st, full=True)
        self.assertTrue(any("lower bound" in f for f in failures))

    def test_invalid_runs_not_counted(self):
        c = campaign("fdir_sensor_faults")
        st = fcm.campaign_stats(c, [self.rec(fc.ON_TARGET), self.rec(fc.INVALID_RUN)])
        self.assertEqual(st["overall"]["counted"], 1)
        self.assertEqual(st["overall"]["safe_fraction"], 1.0)


class TriplexAndShardsTest(unittest.TestCase):
    def test_triplex_draws(self):
        import triplex_campaign as tc
        plans = [tc.draw_flight(k) for k in range(1, tc.FLIGHTS + 1)]
        self.assertEqual(plans[:5], [tc.draw_flight(k) for k in range(1, 6)])
        for p in plans:
            self.assertEqual(p["tick"] % tc.FRAME_TICKS, 0)  # hs-voter injects at frame ticks only
            self.assertTrue(tc.TICK_MIN <= p["tick"] <= tc.TICK_MAX)
            self.assertEqual(p["region"] is not None, p["case"] == "X3")
            tc.case_of(p)
        self.assertEqual({p["case"] for p in plans}, set(tc.DRAWS))

    def test_shards_cover_every_flight(self):
        import fdir_shards as fs
        for c in fs.SHARD_FLIGHTS:
            covered = []
            for s in fs.shards([c], ""):
                a, b = map(int, s["flights"].split("-"))
                covered += range(a, b + 1)
            self.assertEqual(covered, list(range(1, fs.total(c) + 1)), c)



class DriftTwinsTest(unittest.TestCase):
    """FDIR-10's second clause: the error the drift caused is measured from the twin."""

    REC = {"flight": 7, "sim_seed": 42, "onset_met_s": 10.0,
           "fault": {"case": "C1", "rate_mps": 0.05},
           "first_touchdown": {"met_s": 50.0, "position_error_m": 0.65}}

    def test_both_ratios(self):
        # 0.05 m/s for 40 s: 2 m of drift. The twin landed 0.15 m from the pad, the drift moved
        # the vehicle 0.5 m further: 0.25 from the twin, 0.325 from the pad.
        r = dt.ratios(self.REC, (0.65, 0.0), (0.15, 0.0))
        self.assertAlmostEqual(r["drift_m"], 2.0)
        self.assertAlmostEqual(r["twin"], 0.25)
        self.assertAlmostEqual(r["pad"], 0.325)
        self.assertIn("Clause met", " ".join(dt.report([r], "cmd")))
        over = dt.ratios(self.REC, (0.75, 0.0), (0.0, 0.0))
        self.assertIn("NOT met: 1 flight(s)", " ".join(dt.report([r, over], "cmd")))

    def test_no_ratio_before_the_onset(self):
        early = dict(self.REC, first_touchdown={"met_s": 9.0, "position_error_m": 0.1})
        self.assertIsNone(dt.ratios(early, (0.1, 0.0), (0.0, 0.0)))

    def test_touchdown_point(self):
        self.assertEqual(dt.first_touchdown_xy({"touchdowns": [{"position_m": [1.0, 2.0]}]}), (1.0, 2.0))
        self.assertIsNone(dt.first_touchdown_xy({"touchdowns": []}))


if __name__ == "__main__":
    unittest.main()
