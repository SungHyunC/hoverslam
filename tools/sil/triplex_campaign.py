#!/usr/bin/env python3
"""The stage-3 triplex campaign (docs/fdir.md section 7.1): channel faults X1-X4 at drawn ticks.

Each flight draws an hs-sim seed (the precision landing's per-seed dispersions), one
channel-fault case of section 6.3 (X1 a crash, X2 a hang, X3 a bit flip in one of five state
regions, X4a a corrupted datagram each way, X4b X1 then a dropped ReplicaControl, X4c a dropped
CommandStamp of an uplinked NOOP; the six uniform, X3's region uniform) and the frame tick of
its injection, uniform over the frames (every 10 ms) in [--tick-min, --tick-max] (the flight
from the climb to before touchdown; hs-voter injects at a frame's tick only). It flies
the simplex flight of the seed, then the triplex flight (hs-voter running three hs-fsw
replicas) with the fault, and scores it with tools/sil/sil_triplex.py's rules: the simulator's
verdict, truth.csv byte-identical to the simplex flight (a channel fault must not change the
flight at all), the faulted channel isolated as the case says and every other channel LIVE,
FDIR-18 on the healthy channels. A bit flip may leave no trace (a word the cycle recomputes
before the hash, or one not used yet in that phase), so X3 also passes with every channel
LIVE. The channel detection latency is the isolation tick minus the injection tick (1 tick =
1 ms).

The configuration is sil-triplex's: the stage-2 precision sequence, management off.
Every draw of flight k comes from (campaign seed, k) alone; results go to
<out>/results.jsonl as they finish, a rerun resumes, and --flights A-B flies a shard
(--report-only --merge DIR ... reports on the shards together).

    scripts/triplex-campaign.sh --flights 1-500 --jobs 4 --out out/triplex-campaign
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import os
import queue
import shlex
import shutil
import statistics
import sys
from pathlib import Path
from typing import Any, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hs_sil  # noqa: E402
import montecarlo as mc  # noqa: E402
import sil_triplex as st  # noqa: E402

SCHEMA = "hoverslam.triplex-campaign/1"
RESULTS_LOG = "results.jsonl"
FLIGHTS = 500
CAMPAIGN_SEED = 37
X3_REGIONS = tuple(st.FLIP_FIELD)  # the draw order of the regions: keep it
DRAWS = ("X1", "X2", "X3", "X4a", "X4b", "X4c")
TICK_MIN, TICK_MAX = 4_000, 32_000  # [ms] climbing at T+4 s to before the touchdown near T+36 s
FRAME_TICKS = 10  # a sensor frame every 10 ms (100 Hz): injections are at frame ticks


def draw_flight(flight: int, tick_min: int = TICK_MIN, tick_max: int = TICK_MAX) -> dict[str, Any]:
    rng = mc.FlightRng(CAMPAIGN_SEED, flight)
    seed = 1 + rng.bits(31)
    case = DRAWS[rng.weighted([1.0] * len(DRAWS))]
    first = -(-tick_min // FRAME_TICKS)
    tick = FRAME_TICKS * (first + rng.weighted([1.0] * (tick_max // FRAME_TICKS - first + 1)))
    region = X3_REGIONS[rng.weighted([1.0] * len(X3_REGIONS))]
    return {"flight": flight, "sim_seed": seed, "case": case, "tick": tick,
            "region": region if case == "X3" else None}


def case_of(plan: dict[str, Any], words: dict[str, int] | None = None) -> st.Case:
    """sil_triplex's case, with the drawn tick. `words`: each X3 region's word in the build flown
    (sil_triplex.region_words()); without it (the tests that only plan) the word is 0."""
    t, c = plan["tick"], plan["case"]
    if c == "X1":
        return st.Case("X1", "replica B crashes", ("--inject", f"B:crash:{t}"), isolated=st.iso(B=["EXITED"]))
    if c == "X2":
        return st.Case("X2", "replica B hangs", ("--inject", f"B:hang:{t}", "--injected-hang", "B"),
                       isolated=st.iso(B=["OMISSION"]))
    if c == "X3":
        region = plan["region"]
        field, word = st.FLIP_FIELD[region], (words or {}).get(region, 0)
        # A drawn tick may come before the field is first set (the LAND_AT pad before LAND_AT) or
        # in a phase that rewrites it: such a flip leaves no trace, and C may stay LIVE ("").
        return st.Case(f"X3-{region}", f"bit {st.FLIP_BIT} of {field} (word {word}) of replica C's {region} flips",
                       ("--inject", f"C:bitflip:{t}:{region}:{word}:{st.FLIP_BIT}"),
                       isolated=st.iso(C=["DIGEST_MISCOMPARE", "MISCOMPARE", "EXITED", ""]))
    if c == "X4a":
        return st.Case("X4a", "one frame to A and one command from B corrupted",
                       ("--corrupt-link", f"A:{t}:down", "--corrupt-link", f"B:{t + 10}:up"),
                       all_unanimous=True, min_retransmissions=(("A", 1), ("B", 1)))
    if c == "X4b":
        return st.Case("X4b", "X1, then the ReplicaControl to C dropped once",
                       ("--inject", f"B:crash:{t}", "--drop-link", f"C:{t}:control"), isolated=st.iso(B=["EXITED"]))
    if c == "X4c":
        return st.Case("X4c", "an uplinked NOOP whose stamp to A is dropped once",
                       ("--uplink", f"{t}:NOOP", "--drop-link", f"A:{t}:stamp"),
                       all_unanimous=True, ground_answers=1, stamps_command=1)
    raise ValueError(c)


def latency(plan: dict[str, Any], voter: dict[str, Any] | None) -> dict[str, Any]:
    """The isolated channels with their isolation tick and its latency from the injection [ms]."""
    out = []
    for c in (voter or {}).get("channels", []):
        if c["state"] != "LIVE":
            out.append({"channel": c["channel"], "fault": c["fault"], "tick": c["isolated_tick"],
                        "latency_ms": c["isolated_tick"] - plan["tick"]})
    return {"isolations": out}


def load_log(path: Path) -> dict[int, dict[str, Any]]:
    done: dict[int, dict[str, Any]] = {}
    if path.is_file():
        for line in path.read_text(encoding="utf-8").splitlines():
            try:
                rec = json.loads(line)
            except ValueError:
                continue
            done[int(rec["flight"])] = rec
    return done


def stats_of(records: Sequence[dict[str, Any]]) -> dict[str, Any]:
    valid = [r for r in records if not r.get("invalid")]
    per_case: dict[str, Any] = {}
    for r in valid:
        d = per_case.setdefault(r["case"], {"flights": 0, "passed": 0, "safe": 0, "truth_identical": 0,
                                           "isolated": 0, "latency_ms": []})
        d["flights"] += 1
        d["passed"] += bool(r["pass"])
        d["safe"] += bool(r.get("sim_pass"))
        d["truth_identical"] += bool(r.get("truth_identical"))
        faulted = [i for i in r["isolations"] if i["channel"] in ("B", "C")]
        if faulted:
            d["isolated"] += 1
            d["latency_ms"].append(faulted[0]["latency_ms"])
    for d in per_case.values():
        lat = d.pop("latency_ms")
        d["latency_ms"] = None if not lat else {"min": min(lat), "median": statistics.median(lat),
                                                "p95": mc._quantile(lat, 0.95), "max": max(lat)}
    n = len(valid)
    safe = sum(1 for r in valid if r.get("sim_pass"))
    return {"flights": len(records), "valid": n, "invalid": len(records) - n,
            "passed": sum(1 for r in valid if r["pass"]), "safe": safe,
            "safe_lower_bound": mc.clopper_pearson_lower(safe, n) if n else None,
            "truth_identical": sum(1 for r in valid if r.get("truth_identical")),
            "truth_outside": [r["flight"] for r in valid if r.get("truth_outside")],
            "per_case": dict(sorted(per_case.items()))}


def render(report: dict[str, Any]) -> str:
    s = report["stats"]
    lines = [
        "# Stage-3 triplex campaign", "",
        f"{s['flights']} flights of {report['flights_total']}: one channel fault each (X1-X4, docs/fdir.md 6.3) at a "
        f"drawn tick in [{report['tick_min']}, {report['tick_max']}] ms, the precision landing with the seed's "
        "dispersions, the stage-2 sequence, management off; each against the simplex flight of its seed.", "",
        f"**Gate: {'PASS' if not report['failures'] else 'FAIL'}**"
        + (f" ({'; '.join(report['failures'])})" if report["failures"] else "")
        + ": every flight passes sil-triplex's scoring (safe, truth.csv identical, the isolation the case says, "
          "FDIR-18).", "",
        f"* safe (the simulator's verdict): {s['safe']} of {s['valid']}, 95 % lower bound "
        f"{mc._pct(s['safe_lower_bound'])}",
        f"* truth.csv byte-identical to the simplex flight: {s['truth_identical']} of {s['valid']}",
        f"* passed every check: {s['passed']} of {s['valid']}; invalid runs (host): {s['invalid']}",
        f"* a contact outside the touchdown limits by the simulator's truth: {len(s.get('truth_outside') or [])}"
        + (f" (flights {', '.join(map(str, s['truth_outside']))})" if s.get("truth_outside") else "")
        + "; fsw's own HARD_IMPACT is not recorded here (no event listener in the triplex harness; each "
          "flight's truth.csv is the simplex flight's)", "",
        "| Case | Flights | Passed | Safe | Truth identical | Isolated | Latency min / median / p95 / max (ms) |",
        "|---|---:|---:|---:|---:|---:|---|",
    ]
    for k, d in s["per_case"].items():
        lat = d["latency_ms"]
        text = "-" if lat is None else " / ".join(f"{lat[q]:g}" for q in ("min", "median", "p95", "max"))
        lines.append(f"| {k} | {d['flights']} | {d['passed']} | {d['safe']} | {d['truth_identical']} | "
                     f"{d['isolated']} | {text} |")
    bad = [r for r in report["flights"] if not r["pass"]]
    lines += ["", f"## Flights that failed ({len(bad)})", ""]
    if bad:
        lines += ["| Flight | Seed | Case | Tick | Failures | Re-fly |", "|---:|---:|---|---:|---|---|"]
        for r in bad[:200]:
            lines.append(f"| {r['flight']} | {r['sim_seed']} | {r['case']}{'-' + r['region'] if r.get('region') else ''}"
                         f" | {r['tick']} | {'; '.join(r['failures'])[:300]} | "
                         f"`scripts/triplex-campaign.sh --flights {r['flight']} --out out/triplex-campaign/refly` |")
    else:
        lines.append("None.")
    lines += ["", f"Command: `{report['command']}`", ""]
    return "\n".join(lines)


def main(argv: Sequence[str] | None = None) -> int:
    argv_list = sys.argv[1:] if argv is None else list(argv)
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--fsw")
    p.add_argument("--voter")
    p.add_argument("--sim")
    p.add_argument("--scenario", default="sim/scenarios/precision_landing.toml")
    p.add_argument("--sequence", default="config/sequences/precision_landing.toml")
    p.add_argument("--flights", default=f"1-{FLIGHTS}")
    p.add_argument("--tick-min", type=int, default=TICK_MIN)
    p.add_argument("--tick-max", type=int, default=TICK_MAX)
    p.add_argument("--jobs", type=int, default=4)
    p.add_argument("--port-base", type=int, default=47000)
    p.add_argument("--out", default="out/triplex-campaign")
    p.add_argument("--plan-only", action="store_true")
    p.add_argument("--report-only", action="store_true")
    p.add_argument("--merge", type=Path, nargs="+", default=[])
    p.add_argument("--retries", type=int, default=3, help="fly an invalid run (a host failure) again")
    args = p.parse_args(argv_list)
    try:
        wanted = mc.parse_flights(args.flights, FLIGHTS)
    except ValueError as e:
        p.error(str(e))
    plans = {k: draw_flight(k, args.tick_min, args.tick_max) for k in wanted}
    if args.plan_only:
        for k in wanted:
            print(json.dumps(plans[k], sort_keys=True))
        return 0
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    log_path = out / RESULTS_LOG
    records = load_log(log_path)
    for d in args.merge:
        records.update(load_log(d / RESULTS_LOG))
    command = hs_sil.portable_command(os.environ.get("HS_MC_COMMAND") or shlex.join(["tools/sil/triplex_campaign.py", *argv_list]))
    todo = [k for k in wanted if k not in records or records[k].get("invalid")]
    interrupted = False
    if todo and not args.report_only:
        if not (args.fsw and args.voter and args.sim):
            p.error("--fsw, --voter and --sim are required to fly")
        tools = st.Tools(args.fsw, args.voter, args.sim, args.scenario, args.sequence, None)
        words = st.region_words(str(args.fsw)) if any(plans[k]["case"] == "X3" for k in todo) else None
        slots: queue.Queue[int] = queue.Queue()
        for i in range(args.jobs):
            slots.put(args.port_base + i * st.SLOT_PORTS)
        procs = hs_sil.ProcessGroups()

        def run(k: int) -> dict[str, Any]:
            plan = plans[k]
            case = case_of(plan, words)
            flight_dir = out / "flights"
            base = slots.get()
            try:
                simplex = st.Flight(f"simplex-seed-{plan['sim_seed']}", plan["sim_seed"], False)
                ref = st.fly(simplex, tools, flight_dir, base, procs)
                ref_fail = st.score(simplex, ref, flight_dir)
                triplex = st.Flight(f"flight-{k:05d}", plan["sim_seed"], True, case)
                rec = st.fly(triplex, tools, flight_dir, base, procs)
            finally:
                slots.put(base)
            failures = st.score(triplex, rec, flight_dir)
            out_rec = {"schema": SCHEMA, **plan, "title": case.title, "pass": not failures, "failures": failures,
                       "sim_pass": rec.get("sim_pass"), "truth_identical": rec.get("truth_identical"),
                       "truth_outside": rec.get("truth_outside"),
                       "wall_s": rec.get("wall_s"), "reference_failures": ref_fail, **latency(plan, rec.get("voter"))}
            v = rec.get("voter") or {}
            out_rec["voter"] = {k2: v.get(k2) for k2 in ("votes", "results", "deadline_misses", "host_overruns",
                                                          "downlinks_identical", "last_vote")}
            # A simplex reference that did not complete says nothing about the triplex flight: a host failure.
            out_rec["invalid"] = bool(ref.get("sim_exit") != 0 or ref.get("fsw_exit") != 0)
            # Keep the directories of failed flights only.
            if out_rec["pass"]:
                shutil.rmtree(flight_dir / triplex.key, ignore_errors=True)
                shutil.rmtree(flight_dir / simplex.key, ignore_errors=True)
            return out_rec

        for attempt in range(1, args.retries + 2):
            try:
                with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
                    for rec in pool.map(run, todo):
                        rec["attempt"] = attempt
                        mc._append(log_path, rec)
                        records[rec["flight"]] = rec
                        if not rec["pass"]:
                            print(f"triplex_campaign: flight {rec['flight']} ({rec['case']}, tick {rec['tick']}): "
                                  f"{'; '.join(rec['failures'])[:300]}", file=sys.stderr, flush=True)
            except KeyboardInterrupt:
                procs.stop_all()
                interrupted = True
                break
            todo = [k for k in todo if records.get(k, {}).get("invalid")]
            if not todo:
                break
    flown = [records[k] for k in wanted if k in records]
    stats = stats_of(flown)
    failures = []
    if stats["valid"] - stats["passed"]:
        failures.append(f"{stats['valid'] - stats['passed']} flight(s) failed")
    if stats["invalid"]:
        failures.append(f"{stats['invalid']} invalid run(s)")
    if len(flown) < len(wanted):
        failures.append(f"{len(wanted) - len(flown)} flight(s) not flown")
    report = {"schema": SCHEMA, "command": command, "flights_total": FLIGHTS, "tick_min": args.tick_min,
              "tick_max": args.tick_max, "stats": stats, "failures": failures, "flights_flown": len(flown),
              "flights": flown}
    (out / "results.json").write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8")
    md = render(report)
    (out / "results.md").write_text(md, encoding="utf-8")
    print(md)
    if interrupted:
        return 130
    return 0 if not failures else 1


if __name__ == "__main__":
    sys.exit(main())
