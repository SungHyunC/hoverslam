"""Unit tests for montecarlo.py: python3 -m unittest discover -s tools/sil -v

The sampler's reproducibility, the Clopper-Pearson bound against closed forms, exact binomial
tails and published values, the outcome classifier on synthetic simulator summaries, the
detection latency, the campaign file checks and the resume log. The flights themselves are
exercised by scripts/montecarlo.sh (the weekly montecarlo workflow).
"""

from __future__ import annotations

import dataclasses
import hashlib
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hs_sil  # noqa: E402
import montecarlo as mc  # noqa: E402

REPO = Path(__file__).resolve().parents[2]

CAMPAIGN = """
[campaign]
name = "test"
scenario = "sim/scenarios/precision_landing.toml"
sequence = "config/sequences/precision_landing.toml"
flights = {flights}
seed = {seed}

[faults]
model = "one_per_flight"

[[faults.kinds]]
kind = "receiver_jump"
weight = 2.0
onset_s = [0.0, 20.0]
magnitude_m = [2.0, 20.0]
duration_s = [1.0, 10.0]
permanent_fraction = 0.25

[[faults.kinds]]
kind = "receiver_ramp"
onset_s = [0.0, 20.0]
magnitude_m = [5.0, 20.0]
ramp_s = [5.0, 60.0]

[[faults.kinds]]
kind = "altimeter_offset"
onset_s = [0.0, 20.0]
magnitude_m = [2.0, 10.0]
duration_s = [1.0, 10.0]

[[faults.kinds]]
kind = "gnss_outage"
onset_s = [0.0, 20.0]
duration_s = [1.0, 10.0]

[outcome]
success = ["on_target", "degraded"]
"""


def campaign(text: str = CAMPAIGN, flights: int = 1000, seed: int = 7) -> mc.Campaign:
    with tempfile.TemporaryDirectory() as d:
        path = Path(d) / "c.toml"
        path.write_text(text.format(flights=flights, seed=seed), encoding="utf-8")
        return mc.load_campaign(path)


class SamplerTest(unittest.TestCase):
    def test_same_flight_same_draws(self) -> None:
        c = campaign()
        self.assertEqual(mc.draw_flight(c, 17), mc.draw_flight(c, 17))

    def test_flight_does_not_depend_on_campaign_size_or_order(self) -> None:
        small, large = campaign(flights=20), campaign(flights=5000)
        for k in (1, 7, 20):
            self.assertEqual(mc.draw_flight(small, k), mc.draw_flight(large, k))
        forward = [mc.draw_flight(large, k) for k in range(1, 30)]
        backward = [mc.draw_flight(large, k) for k in reversed(range(1, 30))][::-1]
        self.assertEqual(forward, backward)

    def test_campaign_seed_and_flight_change_the_draws(self) -> None:
        a, b = campaign(seed=7), campaign(seed=8)
        self.assertNotEqual(mc.draw_flight(a, 1), mc.draw_flight(b, 1))
        seeds = {mc.draw_flight(a, k)["sim_seed"] for k in range(1, 501)}
        self.assertEqual(len(seeds), 500)

    def test_golden_draw(self) -> None:
        # Pins the generator (SHA-512 str seeding and the Mersenne Twister) and the draw order:
        # a change here changes every flight of every campaign, so the re-fly commands and the
        # thresholds derived from earlier runs would no longer refer to the same flights.
        self.assertEqual(mc.draw_flight(campaign(), 1), GOLDEN_FLIGHT_1)

    def test_draws_inside_their_ranges(self) -> None:
        c = campaign()
        kinds: dict[str, int] = {}
        for k in range(1, 2001):
            plan = mc.draw_flight(c, k)
            self.assertTrue(1 <= plan["sim_seed"] <= 2**31)
            f = plan["fault"]
            kinds[f["kind"]] = kinds.get(f["kind"], 0) + 1
            p = f["params"]
            self.assertTrue(0.0 <= p["onset_s"] <= 20.0)
            if f["kind"] in ("receiver_jump", "receiver_ramp"):
                self.assertAlmostEqual(math.sqrt(sum(x * x for x in p["offset_m"])), p["magnitude_m"], delta=2e-6)
            if f["kind"] == "altimeter_offset":
                self.assertEqual(abs(p["offset_m"]), p["magnitude_m"])
            if "duration_s" in p and p["duration_s"] is not None:
                self.assertTrue(1.0 <= p["duration_s"] <= 10.0)
            inj = mc.injection_of(plan)
            self.assertIn("--after-hover-s", inj.relay_args)
            self.assertEqual(inj.onset_after_hover_s, p["onset_s"])
        # Weights 2:1:1:1 over 2000 flights: 800 / 400 / 400 / 400, within 5 sigma.
        self.assertLess(abs(kinds["receiver_jump"] - 800), 5 * math.sqrt(2000 * 0.4 * 0.6))
        for name in ("receiver_ramp", "altimeter_offset", "gnss_outage"):
            self.assertLess(abs(kinds[name] - 400), 5 * math.sqrt(2000 * 0.2 * 0.8))
        permanent = sum(1 for k in range(1, 2001)
                        if (f := mc.draw_flight(c, k)["fault"])["kind"] == "receiver_jump"
                        and f["params"]["duration_s"] is None)
        self.assertLess(abs(permanent - 0.25 * kinds["receiver_jump"]), 5 * math.sqrt(kinds["receiver_jump"] * 0.1875))

    def test_no_fault_model_and_fixed_seed(self) -> None:
        text = CAMPAIGN.split("[faults]")[0] + '[dispersions]\nmode = "fixed"\nsim_seed = 42\n'
        c = campaign(text)
        plans = [mc.draw_flight(c, k) for k in range(1, 4)]
        self.assertEqual([p["sim_seed"] for p in plans], [42, 42, 42])
        self.assertTrue(all(p["fault"] is None and mc.injection_of(p) is None for p in plans))

    def test_relay_arguments(self) -> None:
        plan = {"flight": 1, "sim_seed": 5, "fault": {"kind": "receiver_jump", "params": {
            "onset_s": 3.5, "magnitude_m": 5.0, "duration_s": None, "offset_m": [3.0, 0.0, -4.0]}}}
        self.assertEqual(mc.injection_of(plan).relay_args,
                         ("--gnss-offset", "3.000000,0.000000,-4.000000", "--duration-s", "inf",
                          "--after-hover-s", "3.500000"))
        # Full precision: the values the relay gets are the drawn ones (rounded to 1e-6), not 6 digits.
        plan["fault"]["params"].update(onset_s=17.479491, offset_m=[-3.16553, 9.097275, -11.851583])
        args = mc.injection_of(plan).relay_args
        self.assertEqual(args[1], "-3.165530,9.097275,-11.851583")
        self.assertEqual(args[5], "17.479491")
        for x in (17.479491, -11.851583, 0.000001, 123.456789):
            self.assertEqual(float(mc._num(x)), x)
        specs = mc.build_specs(campaign(), [plan], Path("unused"), Path("/bin/relay"))
        self.assertEqual(specs[0].name, "flight-00001")
        self.assertEqual(specs[0].relay[0], str(Path("/bin/relay")))
        with self.assertRaises(ValueError):
            hs_sil.run_campaign(specs, None, Path("unused"), 1, 40000, 1.0, hs_sil.Criteria())  # slot stride 200


GOLDEN_FLIGHT_1 = {
    "flight": 1,
    "sim_seed": 1696921457,
    "fault": {"kind": "receiver_ramp", "params": {
        "onset_s": 17.479491, "magnitude_m": 15.27223, "ramp_s": 39.257879,
        "offset_m": [-3.16553, 9.097275, -11.851583]}},
}


# One golden draw per fault kind of the repository's relay campaign (its first flight of each
# kind), with the relay arguments it becomes, and a hash of `--plan-only --flights 1-1000` of
# both campaigns: every draw the weekly workflow flies. A change here changes the flights.
GOLDEN_PER_KIND = {
    "gnss_outage": (
        {"flight": 1, "sim_seed": 1673718726, "fault": {"kind": "gnss_outage", "params": {
            "onset_s": 4.799186, "duration_s": 6.972246}}},
        ("--gnss-outage", "--duration-s", "6.972246", "--after-hover-s", "4.799186")),
    "receiver_jump": (
        {"flight": 2, "sim_seed": 1525607448, "fault": {"kind": "receiver_jump", "params": {
            "onset_s": 3.405797, "magnitude_m": 19.123482, "duration_s": 8.858896,
            "offset_m": [16.439591, -1.489422, -9.655517]}}},
        ("--gnss-offset", "16.439591,-1.489422,-9.655517", "--duration-s", "8.858896", "--after-hover-s", "3.405797")),
    "altimeter_offset": (
        {"flight": 4, "sim_seed": 767501947, "fault": {"kind": "altimeter_offset", "params": {
            "onset_s": 13.922813, "magnitude_m": 6.017295, "duration_s": None, "offset_m": 6.017295}}},
        ("--altimeter-offset", "6.017295", "--duration-s", "inf", "--after-hover-s", "13.922813")),
    "receiver_ramp": (
        {"flight": 7, "sim_seed": 974729008, "fault": {"kind": "receiver_ramp", "params": {
            "onset_s": 8.218645, "magnitude_m": 7.345156, "ramp_s": 26.832138,
            "offset_m": [1.687763, 6.027222, -3.843874]}}},
        ("--gnss-offset", "1.687763,6.027222,-3.843874", "--ramp-s", "26.832138", "--duration-s", "inf",
         "--after-hover-s", "8.218645")),
}
GOLDEN_PLAN_SHA256 = {
    "precision_nominal": "0338bd853cc5d46507fa74d9fc729edc4641608d6d4a926763338a2e7d187765",
    "precision_relay_faults": "28e63bc918d345908569bb3b4316eafa3aa0452ba637dfd75babdbb63df348b6",
}


class GoldenCampaignTest(unittest.TestCase):
    def test_one_golden_draw_per_kind(self) -> None:
        c = mc.load_campaign(REPO / "tools/sil/campaigns/precision_relay_faults.toml")
        self.assertEqual(set(GOLDEN_PER_KIND), set(mc.FAULT_KINDS))
        for kind, (plan, relay_args) in GOLDEN_PER_KIND.items():
            with self.subTest(kind=kind):
                self.assertEqual(mc.draw_flight(c, plan["flight"]), plan)
                self.assertEqual(mc.injection_of(plan).relay_args, relay_args)

    def test_plan_of_the_weekly_campaigns(self) -> None:
        for name, digest in GOLDEN_PLAN_SHA256.items():
            c = mc.load_campaign(REPO / f"tools/sil/campaigns/{name}.toml")
            # The bytes `montecarlo.py --plan-only --flights 1-1000` prints.
            text = "".join(json.dumps(mc.draw_flight(c, k), sort_keys=True) + "\n" for k in range(1, 1001))
            self.assertEqual(hashlib.sha256(text.encode()).hexdigest(), digest, name)


class CampaignFileTest(unittest.TestCase):
    def test_repository_campaigns_load(self) -> None:
        for path in sorted((REPO / "tools/sil/campaigns").glob("*.toml")):
            c = mc.load_campaign(path)
            self.assertTrue((REPO / c.scenario).is_file(), path)
            self.assertTrue((REPO / c.sequence).is_file(), path)
            self.assertGreaterEqual(c.flights, 1000, path)  # the weekly workflow's campaigns
            self.assertIsNotNone(c.min_success_lower_bound, path)

    def test_rejects(self) -> None:
        for bad in (
            CAMPAIGN.replace('kind = "gnss_outage"', 'kind = "no_such_fault"'),
            CAMPAIGN.replace("ramp_s = [5.0, 60.0]", "ramp_s = [60.0, 5.0]"),
            CAMPAIGN.replace("ramp_s = [5.0, 60.0]", ""),
            CAMPAIGN.replace("weight = 2.0", "weight = 0.0"),
            CAMPAIGN.replace("permanent_fraction = 0.25", "permanent_fraction = 2"),
            CAMPAIGN.replace("permanent_fraction = 0.25", "colour = 1"),
            CAMPAIGN.replace('success = ["on_target", "degraded"]', 'success = ["tool_failure"]'),
            CAMPAIGN.replace("[outcome]", "[unknown]"),
        ):
            with self.subTest(bad=bad[-200:]), self.assertRaises(ValueError):
                campaign(bad)


class ClopperPearsonTest(unittest.TestCase):
    def test_closed_forms(self) -> None:
        for n in (1, 10, 59, 500, 1000, 5000):
            self.assertEqual(mc.clopper_pearson_lower(0, n), 0.0)
            self.assertAlmostEqual(mc.clopper_pearson_lower(n, n), 0.05 ** (1.0 / n), places=12)
            # k = 1: P(X >= 1) = 1 - (1 - p)^n = 0.05.
            self.assertAlmostEqual(mc.clopper_pearson_lower(1, n), 1.0 - 0.95 ** (1.0 / n), places=10)

    def test_known_values(self) -> None:
        # All successes: the "rule of three" family; 59 of 59 is the classic 95 % / 95 % case.
        self.assertAlmostEqual(mc.clopper_pearson_lower(59, 59), 0.950492, places=6)
        self.assertAlmostEqual(mc.clopper_pearson_lower(1000, 1000), 0.997009, places=6)
        # Published one-sided 95 % Clopper-Pearson lower limits (= the two-sided 90 % interval's).
        self.assertAlmostEqual(mc.clopper_pearson_lower(9, 10), 0.6058, places=4)
        self.assertAlmostEqual(mc.clopper_pearson_lower(5, 10), 0.2224, places=4)

    def test_binomial_tail_identity(self) -> None:
        # The bound L solves P(X >= k | n, L) = 0.05, checked with exact binomial sums.
        for n, k in ((10, 9), (50, 45), (100, 95), (500, 497), (1000, 990), (1000, 500), (20, 3)):
            lower = mc.clopper_pearson_lower(k, n)
            tail = math.fsum(math.comb(n, i) * lower**i * (1.0 - lower) ** (n - i) for i in range(k, n + 1))
            self.assertAlmostEqual(tail, 0.05, places=9, msg=f"n={n} k={k}")

    def test_monotone_and_below_the_point_estimate(self) -> None:
        last = -1.0
        for k in range(0, 101):
            lower = mc.clopper_pearson_lower(k, 100)
            self.assertGreater(lower, last)
            self.assertLessEqual(lower, k / 100)
            last = lower
        with self.assertRaises(ValueError):
            mc.clopper_pearson_lower(5, 4)

    def test_betainc(self) -> None:
        self.assertAlmostEqual(mc.betainc(2.0, 3.0, 0.4), 0.5248, places=12)  # 1 - (0.6^4 + 4 * 0.4 * 0.6^3)
        self.assertAlmostEqual(mc.betainc(1.0, 1.0, 0.3), 0.3, places=12)
        self.assertAlmostEqual(mc.betainc(5.0, 5.0, 0.5), 0.5, places=12)


def sim_summary(end: str = "landed", touchdown: bool = True, **verdict: bool) -> dict:
    flags = {"vehicle_intact": True, "touchdown_ok": True, "landing_position_ok": True, "hover_ok": True,
             "precision_landing_ok": True}
    flags.update(verdict)
    flags["pass"] = all(flags.values())
    return {"end": {"kind": end}, "pass": flags,
            "touchdown": {"vertical_speed_mps": 0.5, "lateral_speed_mps": 0.05} if touchdown else None}


def result(*failures: str) -> dict:
    return {"name": "flight-00001", "pass": not failures, "failures": list(failures), "metrics": {}}


class ClassifierTest(unittest.TestCase):
    def check(self, res: dict, summary: dict | None, outcome: str) -> list[str]:
        got, reasons = mc.classify(res, summary)
        self.assertEqual(got, outcome, reasons)
        return reasons

    def test_on_target(self) -> None:
        self.assertEqual(self.check(result(), sim_summary(), mc.ON_TARGET), [])

    def test_degraded(self) -> None:
        # Abort into the fallback descent: lands intact, off the target pad, with fsw's fault and mode.
        self.check(result("sim verdict: landing_position_ok false", "bounds: entered ABORT (mode sequence ...)",
                          "fsw event: FAULT_RAISED NAV_INVALID at MET 20.00 s (value 1)"),
                   sim_summary(landing_position_ok=False, precision_landing_ok=False), mc.DEGRADED)
        # On the pad but outside a regression bound.
        self.check(result("bounds: truth miss 0.500 m > 0.4 m"), sim_summary(), mc.DEGRADED)
        # fsw judged its own touchdown hard while the simulator's truth says it was inside the limits.
        self.check(result("fsw event: INFO HARD_IMPACT at MET 30.00 s (value 0.6)"), sim_summary(), mc.DEGRADED)

    def test_crash(self) -> None:
        lost = sim_summary("vehicle_lost", vehicle_intact=False, touchdown_ok=False)
        lost["end"]["loss"] = "hard_touchdown"
        reasons = self.check(result("hs-sim exit 6", "sim verdict: vehicle_intact false"), lost, mc.CRASH)
        self.assertIn("hard_touchdown", reasons[0])
        self.check(result("sim verdict: touchdown_ok false"), sim_summary(touchdown_ok=False), mc.CRASH)
        # A crash stays a crash even when the telemetry was incomplete.
        self.check(result("fsw events: received 10 of 12 sent"),
                   sim_summary("vehicle_lost", vehicle_intact=False), mc.CRASH)

    def test_timeout(self) -> None:
        self.check(result("sim verdict: touchdown_ok false"), sim_summary("duration_reached", touchdown=False,
                                                                           touchdown_ok=False), mc.TIMEOUT)
        self.check(result("hs-sim exit 4"), sim_summary("fsw_timeout", touchdown=False, touchdown_ok=False),
                   mc.TIMEOUT)

    def test_tool_failure(self) -> None:
        self.check(result("runner error: OSError()"), None, mc.TOOL)
        self.check(result("hs-sim exit 2 (bind failed)", "no summary.json"), None, mc.TOOL)
        self.check(result("fault relay exit 1, no relay.json"), sim_summary(), mc.TOOL)
        self.check(result("fsw events: received 10 of 12 sent"), sim_summary(), mc.TOOL)
        self.check(result("hs-sim exit 1"), sim_summary("sim_error", touchdown=False), mc.TOOL)

    def test_host_stall_is_a_tool_failure(self) -> None:
        # afap: a stall ends the run as host_stall, whatever the truth says so far.
        stalled = sim_summary("host_stall", touchdown=False, touchdown_ok=False)
        reasons = self.check(result("hs-sim exit 1", "host stall: no answer to SensorFrame(990) in 125 ms"),
                             stalled, mc.TOOL)
        self.assertEqual(reasons, ["host stall: no answer to SensorFrame(990) in 125 ms"])
        # The sim stalled after the last frame, before SimShutdown: fsw lost lockstep on a finished
        # flight, and its LOCKSTEP_LOST event trips the fault gate. Still the host, not the vehicle.
        self.check(result("host stall: hs-fsw lost lockstep (exit 4)",
                          "fsw event: FAULT_RAISED LOCKSTEP_LOST at MET 39.20 s (value 2)"), sim_summary(), mc.TOOL)
        self.check(result("hs-fsw still running after hs-sim ended"), sim_summary(), mc.TOOL)
        # hs-sim hit the wall-clock limit: the host was slow, the flight is bounded in sim time.
        reasons = self.check(result("hs-sim timed out", "no summary.json"), None, mc.TOOL)
        self.assertTrue(reasons[0].startswith("host stall"))


class DetectionAndStatsTest(unittest.TestCase):
    def test_detection_latency(self) -> None:
        events = [
            {"kind": "FAULT_RAISED", "fault": "LOOP_OVERRUN", "met_s": 15.0},
            {"kind": "FAULT_RAISED", "fault": "NAV_INVALID", "met_s": 14.0},  # before the onset
            {"kind": "MODE_CHANGE", "fault": "", "met_s": 20.6},
            {"kind": "FAULT_RAISED", "fault": "NAV_INVALID", "met_s": 20.5},
            {"kind": "FAULT_RAISED", "fault": "GNSS_LOST", "met_s": 21.0},
        ]
        d = mc.detection(events, ("NAV_INVALID", "GNSS_LOST"), 20.0)
        self.assertTrue(d["detected"])
        self.assertEqual((d["fault"], d["latency_s"]), ("NAV_INVALID", 0.5))
        self.assertEqual(d["before_onset"], [{"fault": "NAV_INVALID", "met_s": 14.0}])
        self.assertFalse(mc.detection(events, ("ALTIMETER_INVALID",), 20.0)["detected"])
        self.assertFalse(mc.detection(events, ("NAV_INVALID",), None)["detected"])

    def test_stats_exclude_tool_failures(self) -> None:
        def rec(outcome: str, kind: str = "gnss_outage", latency: float | None = 1.0) -> dict:
            return {"outcome": outcome, "fault": {"kind": kind, "params": {}},
                    "injection": {"applied": True},
                    "detection": {"detected": latency is not None, "latency_s": latency, "before_onset": []}}
        records = [rec(mc.ON_TARGET), rec(mc.DEGRADED, latency=2.0), rec(mc.CRASH), rec(mc.TOOL),
                   rec(mc.ON_TARGET, "receiver_jump", None)]
        s = mc.campaign_stats(records, (mc.ON_TARGET, mc.DEGRADED))
        o = s["overall"]
        self.assertEqual((o["flights"], o["vehicle_flights"], o["successes"]), (5, 4, 3))
        self.assertAlmostEqual(o["success_lower_bound"], mc.clopper_pearson_lower(3, 4))
        outage = s["per_kind"]["gnss_outage"]
        self.assertEqual(outage["detection"]["detected"], 3)
        self.assertEqual(outage["detection"]["latency_s"]["median"], 1.0)
        self.assertEqual(s["per_kind"]["receiver_jump"]["detection"]["detected"], 0)

    def test_gate(self) -> None:
        c = campaign()
        records = [{"outcome": mc.ON_TARGET, "fault": None}] * 99 + [{"outcome": mc.CRASH, "fault": None}]
        stats = mc.campaign_stats(records, (mc.ON_TARGET,))
        self.assertEqual(mc.gate(c, stats, 0.95), ([], []))
        self.assertEqual(len(mc.gate(c, stats, 0.96)[0]), 1)
        stats = mc.campaign_stats(records + [{"outcome": mc.TOOL, "fault": None}], (mc.ON_TARGET,))
        self.assertIn("tool failure", mc.gate(c, stats, None)[0][0])

    def test_gate_on_a_subset(self) -> None:
        # A 0.99 bound needs 299 flights even with no failure: fewer is a note, not a failure.
        self.assertEqual(mc.flights_for_bound(0.99), 299)
        self.assertEqual(mc.flights_for_bound(0.80), 14)
        self.assertGreaterEqual(0.05 ** (1 / 299), 0.99)
        self.assertLess(0.05 ** (1 / 298), 0.99)
        c = campaign()
        one = mc.campaign_stats([{"outcome": mc.ON_TARGET, "fault": None}], (mc.ON_TARGET,))
        failures, notes = mc.gate(c, one, 0.99)
        self.assertEqual(failures, [])
        self.assertIn("299 needed", notes[0])
        full = mc.campaign_stats([{"outcome": mc.ON_TARGET, "fault": None}] * 299, (mc.ON_TARGET,))
        self.assertEqual(mc.gate(c, full, 0.99), ([], []))

    def test_subset_is_gated_by_the_baseline_alone(self) -> None:
        # 83 of 100 safe: a 75.6 % bound, below 0.80, yet no flight changed class. On a subset
        # the bound is not judged; the baseline comparison is.
        c = dataclasses.replace(campaign(), baseline=Path("b.json"))
        records = [{"outcome": mc.DEGRADED, "fault": None}] * 83 + [{"outcome": mc.CRASH, "fault": None}] * 17
        stats = mc.campaign_stats(records, (mc.ON_TARGET, mc.DEGRADED))
        self.assertLess(stats["overall"]["success_lower_bound"], 0.80)
        failures, notes = mc.gate(c, stats, 0.80, (), full=False)
        self.assertEqual(failures, [])
        self.assertIn("100 flight(s) of 1000, not the full campaign", notes[0])
        self.assertIn("baseline comparison alone", notes[0])
        self.assertIn("lower bound", mc.gate(c, stats, 0.80, (), full=True)[0][0])
        changed = mc.gate(c, stats, 0.80, ["flight 7: degraded -> crash"], full=False)[0]
        self.assertEqual(len(changed), 1)
        self.assertIn("changed class against the baseline", changed[0])
        # build_report decides "full" from the flights asked for.
        recs = {k: {"flight": k, "sim_seed": k, "fault": None, "outcome": mc.DEGRADED if k <= 83 else mc.CRASH,
                    "reasons": [], "metrics": {}, "refly": ""} for k in range(1, 101)}
        sub = mc.build_report(c, "c.toml", recs, list(range(1, 101)), 0.80, "cmd", 1.0, 1,
                              baseline={k: r["outcome"] for k, r in recs.items()})
        self.assertEqual(sub["gate"]["failures"], [])
        self.assertIn("not the full campaign", sub["gate"]["notes"][0])

    def test_baseline(self) -> None:
        c = campaign()
        records = {k: {"flight": k, "outcome": mc.ON_TARGET} for k in range(1, 11)}
        records[4]["outcome"] = mc.CRASH
        records[7]["outcome"] = mc.DEGRADED
        doc = mc.baseline_document(c, records, list(range(1, 11)))
        self.assertEqual(doc["default"], mc.ON_TARGET)
        self.assertEqual(doc["exceptions"], {mc.CRASH: [4], mc.DEGRADED: [7]})
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "b.json"
            path.write_text(mc.baseline_text(doc), encoding="utf-8")
            base = mc.load_baseline(path)
        self.assertEqual(base, {k: r["outcome"] for k, r in records.items()})
        self.assertEqual(mc.baseline_changes(base, records, range(1, 11)), [])
        now = {k: dict(r) for k, r in records.items()}
        now[2]["outcome"] = mc.DEGRADED  # a success lost (on-target campaign)
        now[4]["outcome"] = mc.ON_TARGET  # better, but still a change of class
        now[5]["outcome"] = mc.TOOL  # not compared: the tool-failure gate counts it
        changes = mc.baseline_changes(base, now, range(1, 11))
        self.assertEqual(changes, ["flight 2: on_target -> degraded", "flight 4: crash -> on_target"])
        nominal = dataclasses.replace(c, success=(mc.ON_TARGET,))
        stats = mc.campaign_stats(list(now.values()), (mc.ON_TARGET,))
        failures, _ = mc.gate(nominal, stats, None, changes)
        self.assertEqual(len(failures), 2)  # the tool failure, and the changes
        self.assertIn("2 flight(s) changed class against the baseline, 1 of them a lost success", failures[1])
        # Only the flights flown are compared: a dispatch of a subset.
        self.assertEqual(mc.baseline_changes(base, now, [1, 3]), [])

    def test_repository_baselines_match_their_campaigns(self) -> None:
        for path in sorted((REPO / "tools/sil/campaigns").glob("*.toml")):
            c = mc.load_campaign(path)
            self.assertIsNotNone(c.baseline, path)
            base = mc.load_baseline(REPO / c.baseline)
            self.assertEqual(sorted(base), list(range(1, c.flights + 1)), path)

    def test_onset_after_touchdown_is_not_applied(self) -> None:
        events = [{"kind": "MODE_CHANGE", "mode_to": "HOVER", "met_s": 10.0},
                  {"kind": "MODE_CHANGE", "mode_to": "DIVERT", "met_s": 20.0},
                  {"kind": "MODE_CHANGE", "mode_to": "TERMINAL_DESCENT", "met_s": 30.0},
                  {"kind": "MODE_CHANGE", "mode_to": "LANDED", "met_s": 40.1}]
        self.assertEqual(mc.phase_at(events, 15.0, 40.0), "HOVER")
        self.assertEqual(mc.phase_at(events, 20.0, 40.0), "DIVERT")
        self.assertEqual(mc.phase_at(events, 39.99, 40.0), "TERMINAL_DESCENT")
        self.assertEqual(mc.phase_at(events, 40.0, 40.0), "LANDED")  # the truth's touchdown, before fsw knows
        self.assertEqual(mc.phase_at(events, 5.0, None), None)

        def rec(kind: str, outcome: str, applied: bool, phase: str) -> dict:
            return {"outcome": outcome, "fault": {"kind": kind, "params": {}},
                    "injection": {"applied": applied, "phase": phase},
                    "detection": {"detected": False, "latency_s": None, "before_onset": []}}

        records = [rec("receiver_jump", mc.DEGRADED, True, "DIVERT"),
                   rec("receiver_jump", mc.CRASH, True, "TERMINAL_DESCENT"),
                   rec("receiver_jump", mc.ON_TARGET, False, "LANDED"),
                   rec("gnss_outage", mc.ON_TARGET, True, "DIVERT"),
                   rec("gnss_outage", mc.TOOL, False, None)]
        stats = mc.campaign_stats(records, (mc.ON_TARGET, mc.DEGRADED))
        self.assertEqual(stats["overall"]["flights"], 5)
        jump = stats["per_kind"]["receiver_jump"]
        self.assertEqual((jump["flights"], jump["successes"], jump["vehicle_flights"]), (2, 1, 2))
        self.assertEqual((jump["detection"]["applied"], jump["detection"]["not_applied"]), (2, 1))
        self.assertEqual(stats["per_kind"]["gnss_outage"]["counts"][mc.TOOL], 1)
        self.assertEqual(list(stats["per_phase"]), ["DIVERT", "TERMINAL_DESCENT"])
        self.assertEqual(stats["per_phase"]["DIVERT"]["successes"], 2)
        self.assertEqual(stats["not_applied"]["flights"], 1)

    def test_touchdowns(self) -> None:
        first = {"tick": 40000, "met_s": 40.0, "vertical_speed_mps": 1.4, "lateral_speed_mps": 0.1,
                 "tilt_rad": 0.01, "position_error_m": 0.2, "vertical_ok": True}
        last = dict(first, tick=41000, met_s=41.0, vertical_speed_mps=0.3, lateral_speed_mps=0.2)
        envelope = {"vertical_speed_mps": 1.4, "lateral_speed_mps": 0.2, "tilt_rad": 0.01}
        t = mc.touchdowns({"touchdown": last, "touchdowns": [first, last], "touchdown_envelope": envelope,
                           "touchdown_count": 2})
        self.assertEqual(t["touchdown_count"], 2)
        self.assertEqual(t["first_touchdown"]["met_s"], 40.0)
        self.assertNotIn("vertical_ok", t["first_touchdown"])
        self.assertEqual(t["worst_touchdown"], envelope)
        t = mc.touchdowns({"touchdown": None, "touchdowns": [], "touchdown_envelope": None})
        self.assertEqual((t["touchdown_count"], t["first_touchdown"], t["worst_touchdown"]), (0, None, None))
        # An older summary with only the latest: that is the first and the worst of a single contact...
        t = mc.touchdowns({"touchdown": last, "touchdown_count": 1})
        self.assertEqual((t["first_touchdown"]["met_s"], t["worst_touchdown"]["met_s"]), (41.0, 41.0))
        # ...and unknown after a bounce.
        t = mc.touchdowns({"touchdown": last, "touchdown_count": 2})
        self.assertIsNone(t["first_touchdown"])
        self.assertEqual(mc.touchdowns(None)["touchdown_count"], None)


class ResumeLogTest(unittest.TestCase):
    def test_finished_flights_and_digest(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / mc.RESULTS_LOG
            for k in (1, 2):
                mc._append(path, {"digest": "abc", "flight": k, "outcome": mc.ON_TARGET})
            mc._append(path, {"digest": "abc", "flight": 2, "outcome": mc.TOOL})  # flown again: the last wins
            with path.open("a", encoding="utf-8") as f:
                f.write('{"digest": "abc", "fli')  # cut by a kill
            done = mc.load_finished(path, "abc")
            self.assertEqual(sorted(done), [1, 2])
            self.assertEqual(done[2]["outcome"], mc.TOOL)
            with self.assertRaises(ValueError):
                mc.load_finished(path, "other")

    def test_digest_ignores_the_flight_count_and_gate(self) -> None:
        a = campaign(flights=500)
        b = campaign(flights=1000)
        self.assertEqual(mc.campaign_digest(a, []), mc.campaign_digest(b, []))
        self.assertNotEqual(mc.campaign_digest(a, []), mc.campaign_digest(campaign(seed=8), []))

    def test_report_renders(self) -> None:
        c = campaign(flights=3)
        plans = [mc.draw_flight(c, k) for k in (1, 2, 3)]
        records = {}
        for plan, outcome in zip(plans, (mc.ON_TARGET, mc.CRASH, mc.DEGRADED)):
            records[plan["flight"]] = {
                "flight": plan["flight"], "sim_seed": plan["sim_seed"], "fault": plan["fault"], "outcome": outcome,
                "reasons": [] if outcome == mc.ON_TARGET else ["why | it failed"], "metrics": {},
                "refly": mc.refly_command("c.toml", plan["flight"]), "injection": {"applied": True},
                "detection": {"detected": True, "latency_s": 0.5, "before_onset": []}}
        report = mc.build_report(c, "c.toml", records, [1, 2, 3], 0.5, "cmd", 1.0, 1)
        json.dumps(report)
        md = mc.render_markdown(report)
        self.assertIn("--flights 2", md)
        self.assertIn("why \\| it failed", md)
        self.assertIn("**Gate: PASS**", md)
        self.assertIn("lower-bound gate skipped: 3 flight(s) flown, 5 needed", md)
        self.assertEqual(len(mc.summary_table(report)), 3)
        records[1]["outcome"] = mc.CRASH
        report = mc.build_report(c, "c.toml", records, [1, 2, 3], 0.5, "cmd", 1.0, 1,
                                 baseline={1: mc.ON_TARGET, 2: mc.CRASH, 3: mc.DEGRADED})
        self.assertIn("**Gate: FAIL** (1 flight(s) changed class against the baseline, 1 of them a lost success: "
                      "flight 1: on_target -> crash)", mc.render_markdown(report))


if __name__ == "__main__":
    unittest.main()
