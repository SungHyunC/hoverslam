#!/usr/bin/env python3
"""The triplex voter's added wall time per cycle in real time (docs/fdir.md section 7.5).

For each seed, the precision landing is flown in real time twice, one flight at a time (a
flight beside it would take the host's CPU): simplex (hs-fsw against hs-sim) and triplex
(hs-voter running three hs-fsw replicas). hs-sim measures every cycle's round trip, from
sending the SensorFrame to accepting the ActuatorCommand (summary.json `link`: median, mean,
largest). The voter's overhead per cycle is the triplex round trip minus the simplex one of
the same seed: median minus median, and largest minus largest. A third flight, simplex with
measurement management on (config/nav.toml with [management] enabled, as sil-fdir and the
stage-3 campaigns fly it), gives fsw's worst cycle with management on: the largest cycle
time of fsw's exit statistics (SensorFrame receipt to ActuatorCommand sent; an upper edge of
a 1 us histogram bin), next to the simplex flight's without it. Every flight must land.

    scripts/voter-overhead.sh [--seeds 1-3] [--out out/voter-overhead]
"""

from __future__ import annotations

import argparse
import os
import json
import sys
from pathlib import Path
from typing import Any, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent))
import dataclasses  # noqa: E402

import hs_sil  # noqa: E402
import sil_fdir  # noqa: E402
import sil_triplex as st  # noqa: E402

RT = st.Case("RT", "real time, no fault", pacing="realtime", truth_identical=False,
             misses_are_host_overruns=False, gate_answer_time=False, downlinks_identical=True)


def link_of(run: Path) -> dict[str, Any]:
    s = json.loads((run / "sim" / "summary.json").read_text(encoding="utf-8"))
    link = s.get("link") or {}
    return {k: link.get(k) for k in ("median_round_trip_us", "mean_round_trip_us", "max_round_trip_us",
                                      "deadline_misses", "frames_sent")}


def cycle_of(run: Path) -> dict[str, Any]:
    """fsw's cycle-time statistics (hs_sil.parse_fsw_output) of a simplex flight."""
    m = hs_sil.parse_fsw_output((run / "fsw.log").read_text(encoding="utf-8", errors="replace")) or {}
    return {k: m.get(k) for k in ("exec_p99_us", "exec_max_us", "overruns")}


def main(argv: Sequence[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--fsw", required=True)
    p.add_argument("--voter", required=True)
    p.add_argument("--sim", required=True)
    p.add_argument("--scenario", default="sim/scenarios/precision_landing.toml")
    p.add_argument("--sequence", default="config/sequences/precision_landing.toml")
    p.add_argument("--seeds", default="1-3")
    p.add_argument("--port-base", type=int, default=47000)
    p.add_argument("--out", default="out/voter-overhead")
    args = p.parse_args(argv)
    seeds = st.parse_seeds(args.seeds)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    tools = st.Tools(args.fsw, args.voter, args.sim, args.scenario, args.sequence, None)
    managed = dataclasses.replace(tools, fsw_args=("--nav", str(sil_fdir.management_nav(out))))
    procs = hs_sil.ProcessGroups()
    rows, ok = [], True
    for seed in seeds:
        row: dict[str, Any] = {"seed": seed}
        for name, triplex, t in (("simplex", False, tools), ("triplex", True, tools), ("managed", False, managed)):
            f = st.Flight(f"{name}-seed-{seed}", seed, triplex, RT)
            rec = st.fly(f, t, out, args.port_base, procs)
            fail = st.score(f, rec, out)
            row[name] = {**link_of(out / f.key), **({} if triplex else cycle_of(out / f.key)), "failures": fail}
            ok &= not fail
        s, t, m = row["simplex"], row["triplex"], row["managed"]
        row["added_median_us"] = t["median_round_trip_us"] - s["median_round_trip_us"]
        row["added_max_us"] = t["max_round_trip_us"] - s["max_round_trip_us"]
        rows.append(row)
        print(f"voter_overhead: seed {seed}: simplex median {s['median_round_trip_us']} us max {s['max_round_trip_us']} us; "
              f"triplex median {t['median_round_trip_us']} us max {t['max_round_trip_us']} us; "
              f"fsw worst cycle {s['exec_max_us']} us, {m['exec_max_us']} us with management", flush=True)
    lines = ["# Voter overhead in real time", "",
             "hs-sim's round trip per cycle (SensorFrame sent to ActuatorCommand accepted), the precision landing "
             "in real time, one flight at a time. Added = triplex minus simplex of the same seed. fsw's worst cycle: "
             "simplex with measurement management off and on.", "",
             f"Command: `{os.environ.get('HS_MC_COMMAND') or 'tools/sil/voter_overhead.py'}`; host: {os.cpu_count()} "
             "logical CPUs.", "",
             "| Seed | Simplex median / max (us) | Triplex median / max (us) | Added median (us) | Added largest (us) "
             "| Deadline misses (simplex, triplex) | fsw worst cycle, management off / on (us) | Result |",
             "|---:|---|---|---:|---:|---|---|---|"]
    for r in rows:
        s, t, m = r["simplex"], r["triplex"], r["managed"]
        fails = s["failures"] + t["failures"] + m["failures"]
        res = "PASS" if not fails else "FAIL: " + "; ".join(fails)
        lines.append(f"| {r['seed']} | {s['median_round_trip_us']} / {s['max_round_trip_us']} | "
                     f"{t['median_round_trip_us']} / {t['max_round_trip_us']} | {r['added_median_us']} | "
                     f"{r['added_max_us']} | {s['deadline_misses']}, {t['deadline_misses']} | "
                     f"{s['exec_max_us']} / {m['exec_max_us']} | {res} |")
    lines.append("")
    (out / "report.md").write_text("\n".join(lines), encoding="utf-8")
    (out / "results.json").write_text(json.dumps(rows, indent=1) + "\n", encoding="utf-8")
    print("\n".join(lines))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
