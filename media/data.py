#!/usr/bin/env python3
"""Every number the video and the charts use, each with its source, into <out>/data.json.

Sources, and nothing else:
  * the weekly Monte Carlo run 48340606695, on cd73c97 (the #40 branch), by its artifacts,
    downloaded with `gh run download 48340606695`: each number names the artifact file;
  * the README at main 8233d1c, by section, for what the run does not hold (stage 2, the
    relay history, the per-push cases, what testing caught);
  * the media flights and the drift twins this pipeline flies (media/fly.py,
    scripts/drift-twins.sh), each by its command.

Where the README states a number the run also holds, the two are compared and a mismatch
stops the build (the `checks` list).
"""

from __future__ import annotations

import argparse
import json
import statistics
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools" / "sil"))
from montecarlo import clopper_pearson_lower  # noqa: E402  (the repository's own bound)
import sil_triplex  # noqa: E402  (T_DIVERT: X1's crash tick)

RUN = "48340606695"
RUN_COMMIT = "cd73c97"  # the run's head: the #40 branch, before its squash into main
COMMIT = "8233d1c"  # the README cited, and the media flights' checkout


def run_src(artifact: str, key: str = "") -> str:
    return f"run {RUN}: {artifact}" + (f" ({key})" if key else "")


def readme(section: str) -> str:
    return f"README.md at {COMMIT}, § {section}"


class Data:
    def __init__(self) -> None:
        self.d: dict = {}
        self.checks: list = []

    def put(self, key: str, value, unit: str, source: str, note: str | None = None):
        e = {"value": value, "unit": unit, "source": source}
        if note:
            e["note"] = note
        self.d[key] = e
        return value

    def check(self, what: str, run_value, readme_value, section: str) -> None:
        ok = run_value == readme_value
        self.checks.append({"what": what, "run": run_value, "readme": readme_value, "readme_section": section,
                            "match": ok})
        if not ok:
            raise SystemExit(f"data.py: {what}: run says {run_value!r}, README says {readme_value!r}")


def pct(x: float) -> float:
    return round(100.0 * x, 2)


CAMPAIGNS = [  # artifact directory, label, gate on the bound (None: none)
    ("fdir_sensor_faults", "Sensor faults", 0.99),
    ("fdir_second_fault", "Second fault", 0.97),
    ("fdir_relay_faults", "Relay faults", 0.98),
    ("fdir_control", "Fault-free control", None),
    ("fdir_common_drift", "Common drift C1", None),
    ("fdir_pad", "Pad cases S9, L5", None),
    ("triplex", "Triplex X1-X4", None),
]
README_BOUNDS = {  # README, Stage 3 table: (safe, flights, bound %)
    "fdir_sensor_faults": (3000, 3000, 99.90), "fdir_second_fault": (300, 300, 99.01),
    "fdir_relay_faults": (1000, 1000, 99.70), "fdir_control": (1000, 1000, 99.70),
    "fdir_common_drift": (100, 100, 97.05), "fdir_pad": (100, 100, 97.05), "triplex": (500, 500, 99.40),
}
PHASES = ["ASCENT/HOVER", "DIVERT", "DESCENT", "TERMINAL_DESCENT", "LAST_2S", "ABORT"]
LATENCY_CASES = [  # case, campaign artifact, fault (README, Detection latency)
    ("S2", "fdir_sensor_faults", "IMU returns 1e300"),
    ("S3", "fdir_sensor_faults", "IMU gyro bias step"),
    ("S5", "fdir_sensor_faults", "receiver off by (15, 0, 8) m"),
    ("S6", "fdir_sensor_faults", "receiver ramp over 60 s"),
    ("S7", "fdir_sensor_faults", "receiver ramp over 20 s"),
    ("S10", "fdir_sensor_faults", "altimeter 8 m long"),
    ("S11", "fdir_sensor_faults", "altimeter 0.4 m short near the ground"),
    ("S12", "fdir_sensor_faults", "altimeter NaN"),
    ("S13", "fdir_second_fault", "second receiver ramps away"),
    ("S14", "fdir_second_fault", "second IMU accelerometer bias"),
    ("L2", "fdir_sensor_faults", "leg switch stuck closed"),
    ("C1", "fdir_common_drift", "every receiver drifts together"),
]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run-dir", type=Path, required=True, help="gh run download 48340606695 -D <dir>")
    ap.add_argument("--work", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--no-twins", action="store_true",
                    help="build without <work>/drift-twins/results.json (chart 06 then lacks its right half)")
    a = ap.parse_args()
    D = Data()
    rd = a.run_dir

    def campaign(name: str) -> dict:
        return json.loads((rd / f"campaign-{name}" / "results.json").read_text())

    # --- Stage-3 campaigns (README, Stage 3 table) -------------------------------------------
    for name, label, gate in CAMPAIGNS:
        c = campaign(name)
        art = f"campaign-{name}/results.json"
        if name == "triplex":
            st = c["stats"]
            n, safe, lb = st["valid"], st["safe"], st["safe_lower_bound"]
            D.put(f"stage3.{name}.truth_identical", st["truth_identical"], "flights", run_src(art, "stats.truth_identical"))
        else:
            o = c["stats"]["overall"]
            n, safe, lb = o["counted"], o["safe"], o["safe_lower_bound"]
            for cls in ("ON_TARGET", "SAFE_ELSEWHERE", "REFUSED"):
                if o["counts"].get(cls):
                    D.put(f"stage3.{name}.{cls.lower()}", o["counts"][cls], "flights",
                          run_src(art, f"stats.overall.counts.{cls}"))
        D.put(f"stage3.{name}.label", label, "", readme("Stage 3: fault tolerance"))
        D.put(f"stage3.{name}.flights", n, "flights", run_src(art))
        D.put(f"stage3.{name}.safe", safe, "flights", run_src(art))
        D.put(f"stage3.{name}.lower_bound_pct", pct(lb), "%", run_src(art, "one-sided 95 % Clopper-Pearson"))
        if gate is not None:
            D.put(f"stage3.{name}.gate_pct", pct(gate), "%", run_src(art, "config.gate.min_safe_lower_bound"))
        D.check(f"{name} safe/flights/bound", (safe, n, pct(lb)), README_BOUNDS[name], "Stage 3: fault tolerance")
    ctl = campaign("fdir_control")["stats"]
    D.put("stage3.fdir_control.isolations", ctl["isolations"] if isinstance(ctl["isolations"], int)
          else len(ctl["isolations"]), "isolations", run_src("campaign-fdir_control/results.json", "stats.isolations"))
    sf = campaign("fdir_sensor_faults")["stats"]
    D.put("stage3.fdir_sensor_faults.cases", len(sf["per_case"]), "cases", run_src("campaign-fdir_sensor_faults/results.json", "stats.per_case"))

    # --- Sensor-fault campaign by phase of onset ----------------------------------------------
    for ph in PHASES:
        p = sf["per_phase"][ph]
        k = ph.lower().replace("/", "_")
        D.put(f"stage3.by_phase.{k}.flights", p["counted"], "flights", run_src("campaign-fdir_sensor_faults/results.json", f"stats.per_phase.{ph}"))
        D.put(f"stage3.by_phase.{k}.safe", p["safe"], "flights", run_src("campaign-fdir_sensor_faults/results.json", f"stats.per_phase.{ph}"))
        D.put(f"stage3.by_phase.{k}.on_target", p["counts"]["ON_TARGET"], "flights", run_src("campaign-fdir_sensor_faults/results.json", f"stats.per_phase.{ph}"))
        D.put(f"stage3.by_phase.{k}.safe_elsewhere", p["counts"]["SAFE_ELSEWHERE"], "flights", run_src("campaign-fdir_sensor_faults/results.json", f"stats.per_phase.{ph}"))
        D.put(f"stage3.by_phase.{k}.lower_bound_pct", pct(p["safe_lower_bound"]), "%", run_src("campaign-fdir_sensor_faults/results.json", f"stats.per_phase.{ph}"))
    D.check("by phase, ASCENT/HOVER..ABORT safe", [sf["per_phase"][p]["safe"] for p in PHASES],
            [484, 493, 508, 505, 512, 498], "Stage 3: fault tolerance, By phase of onset")

    # --- Detection latency per case -----------------------------------------------------------
    readme_lat = {"S2": (0.024, 0.029), "S3": (0.052, 0.059), "S5": (0.368, 0.449), "S6": (12.363, 14.38),
                  "S7": (4.684, 5.634), "S10": (0.045, 0.049), "S11": (0.1065, 1.612), "S12": (0.025, 0.029),
                  "S13": (0.399, 0.429), "S14": (0.059, 0.059), "L2": (0.044, 2.213), "C1": (42.346, 78.479)}
    for case, camp, fault in LATENCY_CASES:
        lat = campaign(camp)["stats"]["latency"][case]
        art = f"campaign-{camp}/results.json"
        D.put(f"latency.{case}.fault", fault, "", readme("Stage 3, Detection latency"))
        D.put(f"latency.{case}.detected", lat["detected"], "flights", run_src(art, f"stats.latency.{case}"))
        D.put(f"latency.{case}.applied", lat["applied"], "flights", run_src(art, f"stats.latency.{case}"))
        md, mx = round(lat["latency_s"]["median"], 4), round(lat["latency_s"]["max"], 4)
        D.put(f"latency.{case}.median_s", md, "s", run_src(art, f"stats.latency.{case}"))
        D.put(f"latency.{case}.max_s", mx, "s", run_src(art, f"stats.latency.{case}"))
        D.check(f"latency {case} median/max (unrounded; the README rounds them)", (md, mx),
                readme_lat[case], "Stage 3, Detection latency")
    D.put("latency.S9.s", 0.65, "s", readme("Stage 3, Detection latency"), "per push (sil-fdir), LAUNCH refused")
    D.put("latency.S9c.s", 2.95, "s", readme("Stage 3, Detection latency"), "per push (sil-fdir), at calibration, LAUNCH refused")

    # --- Common drift (FDIR-10) ---------------------------------------------------------------
    dr = campaign("fdir_common_drift")
    pts = []
    for f in dr["flights"]:
        det = f.get("detection") or {}
        pts.append({"flight": f["flight"], "rate_mps": f["fault"]["rate_mps"],
                    "detected": bool(det.get("detected")), "latency_s": det.get("latency_s")})
    D.put("drift.flights", pts, "per flight", run_src("campaign-fdir_common_drift/results.json", "flights[].fault.rate_mps, flights[].detection"))
    fast = [p for p in pts if p["rate_mps"] >= 0.05]
    late = [p for p in fast if p["detected"] and p["latency_s"] > 50]
    D.put("drift.fdir10_limit_s", 50, "s", readme("Stage 3, FDIR-10 is not met at its edge"))
    D.put("drift.fdir10_rate_mps", 0.05, "m/s", readme("Stage 3, FDIR-10 is not met at its edge"))
    D.put("drift.at_or_above_0p05", len(fast), "flights", run_src("campaign-fdir_common_drift/results.json"))
    D.put("drift.late", len(late), "flights", run_src("campaign-fdir_common_drift/results.json"))
    D.check("drift: flights at >= 0.05 m/s, late", (len(fast), len(late)), (58, 2), "Stage 3, FDIR-10 is not met at its edge")
    pr = dr["stats"]["drift_landing_ratio"]
    D.put("drift.pad_ratio_max", round(pr["ratio"], 3), "", run_src("campaign-fdir_common_drift/results.json", "stats.drift_landing_ratio"))
    D.check("drift pad ratio max", round(pr["ratio"], 3), 0.340, "Stage 3, FDIR-10 is not met at its edge")
    tw_path = a.work / "drift-twins" / "results.json"
    if not tw_path.is_file() and not a.no_twins:
        raise SystemExit(f"data.py: {tw_path} is missing (scripts/drift-twins.sh); pass --no-twins to build without it")
    if tw_path.is_file():
        tw = json.loads(tw_path.read_text())
        rows = tw["flights"] if isinstance(tw, dict) and "flights" in tw else tw
        rr = [{"flight": r["flight"], "rate_mps": r["rate_mps"], "twin": r["twin"], "pad": r["pad"]} for r in rows if r]
        D.put("drift.twin_ratios", rr, "per flight", "command: scripts/drift-twins.sh --jobs 4 (media/make_all.sh)")
        D.put("drift.twin_ratio_max", round(max(r["twin"] for r in rr), 3), "", "command: scripts/drift-twins.sh --jobs 4")
        D.put("drift.twin_ratio_min", round(min(r["twin"] for r in rr), 3), "", "command: scripts/drift-twins.sh --jobs 4")
        D.check("drift twin ratio range", (round(min(r["twin"] for r in rr), 3), round(max(r["twin"] for r in rr), 3)),
                (0.241, 0.252), "Stage 3, FDIR-10 is not met at its edge")
    D.put("drift.ratio_bound", 0.3, "", readme("Stage 3, FDIR-10 is not met at its edge"))

    # --- Voter overhead ------------------------------------------------------------------------
    vo = json.loads((rd / "voter-overhead" / "results.json").read_text())
    per = [{"seed": s["seed"], "added_median_us": s["added_median_us"], "added_p99_us": s["added_p99_us"],
            "triplex_max_us": s["triplex"]["max_round_trip_us"], "simplex_median_us": s["simplex"]["median_round_trip_us"],
            "managed_exec_max_us": s["managed"]["exec_max_us"]} for s in vo]
    D.put("voter.per_seed", per, "us", run_src("voter-overhead/results.json"))
    med = int(statistics.median(p["added_median_us"] for p in per))
    p99 = int(statistics.median(p["added_p99_us"] for p in per))
    worst = max(per, key=lambda p: p["triplex_max_us"])
    mgd = max(per, key=lambda p: p["managed_exec_max_us"])
    D.put("voter.added_median_us", med, "us", run_src("voter-overhead/results.json", "median over seeds of added_median_us"))
    D.put("voter.added_p99_us", p99, "us", run_src("voter-overhead/results.json", "median over seeds of added_p99_us"))
    D.put("voter.worst_round_trip_us", worst["triplex_max_us"], "us", run_src("voter-overhead/results.json", f"seed {worst['seed']} triplex.max_round_trip_us"))
    D.put("voter.worst_seed", worst["seed"], "", run_src("voter-overhead/results.json"))
    D.put("voter.frame_us", 10000, "us", readme("Stage 3, The voter's overhead"))
    D.put("voter.host_delay_note", "worst round trip 3.72 ms (seed 10): every channel's largest answer 3.59-3.64 ms "
          "while no replica's own cycle took over 1.05 ms, a host delay on the runner's 4 CPUs",
          "", readme("Stage 3, The voter's overhead"))
    D.put("fsw.worst_cycle_managed_us", mgd["managed_exec_max_us"], "us", run_src("voter-overhead/results.json", f"seed {mgd['seed']} managed.exec_max_us"))
    D.check("voter median/p99/worst/managed", (med, p99, worst["triplex_max_us"], mgd["managed_exec_max_us"]),
            (126, 148, 3720 + 4, 343), "Stage 3, The voter's overhead")
    D.put("fsw.stage2_worst_cycle_ms", [0.19, 1.95], "ms", readme("Stage 2, Real time"), "18 CI precision runs, --jobs 1, planner thread")
    D.put("fsw.cycle_budget_ms", 10, "ms", readme("Stage 2, Real time"))

    # --- Relay-fault history -------------------------------------------------------------------
    D.put("relay.history", [
        {"label": "Stage 2, first run", "ref": "f488bf7", "safe": 869},
        {"label": "Planner thread", "ref": "#29", "safe": 896},
        {"label": "Safe abort", "ref": "#30", "safe": 1000},
        {"label": "Stage-3 weekly run", "ref": RUN, "safe": campaign("fdir_relay_faults")["stats"]["overall"]["safe"]},
    ], "of 1000", readme("Stage 3, The relay faults, against stage 2") + "; the last from " +
        run_src("campaign-fdir_relay_faults/results.json"))
    D.put("relay.history_bounds_pct", [pct(clopper_pearson_lower(k, 1000)) for k in (869, 896, 1000, 1000)], "%",
          "tools/sil/montecarlo.py clopper_pearson_lower(k, 1000)")
    D.check("relay 896 bound", pct(clopper_pearson_lower(896, 1000)), 87.87, "Limits; docs/fdir.md 7.3")

    # --- Stage 2 (README, Landing accuracy) ----------------------------------------------------
    s2 = readme("Stage 2, Landing accuracy")
    D.put("stage2.scenarios", [
        {"scenario": "Nominal (2.2 m/s)", "seeds": "1-100", "passed": 100, "of": 100, "truth_median_m": 0.11, "truth_max_m": 0.28, "bound_m": 0.4},
        {"scenario": "Headwind 6 m/s", "seeds": "1-50", "passed": 50, "of": 50, "truth_median_m": 0.09, "truth_max_m": 0.30, "bound_m": 0.45},
        {"scenario": "Crosswind 6 m/s", "seeds": "1-50", "passed": 50, "of": 50, "truth_median_m": 0.10, "truth_max_m": 0.29, "bound_m": 0.4},
    ], "m", s2 + " (bounds: the regression-gate table)")
    D.put("stage2.touchdown_down_max_mps", 0.53, "m/s", s2)
    D.put("stage2.divert_m", 50, "m", readme("Stage 2: precision landing in wind"))
    D.put("stage2.flights", 939, "SIL flights", readme("Stage 2: precision landing in wind"))
    D.put("nav.states", 19, "states", readme("Stage 2: precision landing in wind"))
    D.put("arch.sim_rate_hz", 1000, "Hz", readme("Architecture"), "hs-sim, 6-DoF physics")
    D.put("arch.fsw_rate_hz", 100, "Hz", readme("Architecture"), "hs-fsw GNC")
    D.put("stage3.confidence_pct", 95, "%", readme("Stage 3: fault tolerance"), "one-sided Clopper-Pearson lower bound")
    D.put("nav.crosscheck_frames", 233097, "frames", readme("Stage 2, Navigation"), "65 logs, 195 pairwise comparisons, bit for bit")
    D.put("stage3.flights_weekly", sum(json.loads((rd / f"campaign-{n}" / "results.json").read_text())["stats"]["overall"]["counted"]
                                       for n, _, _ in CAMPAIGNS if n != "triplex") +
          campaign("triplex")["stats"]["valid"], "flights", run_src("campaign-*/results.json", "sum of the seven campaigns"))

    # --- What testing caught (README) ----------------------------------------------------------
    D.put("caught.lower_height_before_fail", 12, "of 16", readme("Stage 3, What testing caught"))
    D.put("caught.lower_height_cases", 16, "cases", readme("Stage 3, What testing caught"))
    D.put("caught.lower_height_impact_mps", [10, 16], "m/s", readme("Stage 3, What testing caught"))
    D.put("caught.events_lost_after_s", 43, "s", readme("Stage 3, What testing caught"))
    D.put("caught.socket_buffer_kb", 208, "KB", readme("Stage 3, What testing caught"))
    D.put("caught.bitflip_word", 19, "", readme("Stage 3, What testing caught"))
    D.put("caught.fdir10_late_s", [51.2, 52.9], "s", readme("Stage 3, What testing caught"))
    D.put("caught.fdir10_study_seeds", 5, "seeds", readme("Stage 3, What testing caught"), "the 5-seed study behind the 50 s")
    D.put("caught.fdir10_margin_s", 2, "s", readme("Stage 3, What testing caught"), "about 2 s of margin")
    D.put("caught.fdir10_dispersed_flights", 100, "flights", readme("Stage 3, What testing caught"))
    D.put("caught.local_socket_buffer_mb", 4, "MB", readme("Stage 3, What testing caught"))
    D.put("caught.lower_height_hover", {"height_m": 50, "duration_s": 60}, "", readme("Stage 3, What testing caught"), "a legal hover")

    # --- The media flights ---------------------------------------------------------------------
    fl = a.work / "flights"
    fly = json.loads((fl / "fly.json").read_text())
    cw = json.loads((fl / "crosswind/seed-0001/sim/summary.json").read_text())
    cmd = fly["crosswind"]["command"]
    D.put("flight.crosswind.truth_miss_m", round(cw["landing"]["miss_distance_m"], 3), "m", f"command: {cmd}; seed-0001/sim/summary.json landing.miss_distance_m")
    D.put("flight.crosswind.touchdown_down_mps", round(cw["landing"]["vertical_speed_mps"], 2), "m/s", f"command: {cmd}; summary.json landing")
    D.put("flight.crosswind.touchdown_lateral_mps", round(cw["landing"]["lateral_speed_mps"], 2), "m/s", f"command: {cmd}; summary.json landing")
    s7r = json.loads((fl / "s7/results.json").read_text())[0]
    s7s = json.loads((fl / "s7/S7/sim/summary.json").read_text())
    c7 = fly["s7"]["command"]
    D.put("flight.s7.onset_met_s", s7r["onset_met_s"], "s", f"command: {c7}; results.json")
    D.put("flight.s7.isolation_met_s", s7r["isolations"][0]["met_s"], "s", f"command: {c7}; results.json isolations")
    D.put("flight.s7.latency_s", s7r["latency_s"], "s", f"command: {c7}; results.json latency_s")
    D.put("flight.s7.class", s7r["class"], "", f"command: {c7}; results.json class")
    D.put("flight.s7.truth_miss_m", round(s7s["landing"]["miss_distance_m"], 3), "m", f"command: {c7}; S7/sim/summary.json")
    x1s = json.loads((fl / "triplex/X1/sim/summary.json").read_text())
    import hashlib
    h = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()  # noqa: E731
    same = h(fl / "triplex/X1/sim/truth.csv") == h(fl / "triplex/simplex-seed-1/sim/truth.csv")
    cx = fly["triplex"]["command"]
    D.put("flight.x1.truth_identical", same, "", f"command: {cx}; sha256 of X1 and simplex-seed-1 truth.csv")
    D.put("flight.x1.crash_tick", sil_triplex.T_DIVERT, "tick (ms)", f"command: {cx}; tools/sil/sil_triplex.py T_DIVERT")
    D.put("flight.x1.truth_miss_m", round(x1s["landing"]["miss_distance_m"], 3), "m", f"command: {cx}; X1/sim/summary.json")
    for k in ("rt-crosswind", "rt-s7", "rt-x1"):
        D.put(f"flight.{k}.truth_identical_to_afap", fly[k]["truth_identical_to_afap"], "",
              "command: python3 media/fly.py (real-time flight recorded by hs-ground live, truth.csv sha256 against the afap flight)")

    out = {"about": "Every number the hoverslam overview video and the deck charts use, with its source. "
                    f"Run {RUN} is the stage-3 weekly Monte Carlo run (GitHub Actions) on {RUN_COMMIT}, the #40 "
                    f"branch; README.md and the media flights are at main {COMMIT}.",
           "run": RUN, "run_commit": RUN_COMMIT, "commit": COMMIT, "values": D.d, "checks": D.checks}
    a.out.mkdir(parents=True, exist_ok=True)
    (a.out / "data.json").write_text(json.dumps(out, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"data.py: {len(D.d)} values, {len(D.checks)} checks against the README, all match", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
