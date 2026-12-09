#!/usr/bin/env python3
"""The triplex voter's added wall time per cycle in real time (docs/fdir.md section 7.5).

For each seed, the precision landing is flown in real time twice, one flight at a time (a
flight beside it would take the host's CPU): simplex (hs-fsw against hs-sim) and triplex
(hs-voter running three hs-fsw replicas). hs-sim measures every cycle's round trip, from
sending the SensorFrame to accepting the ActuatorCommand (summary.json `link`: median, mean,
largest). The voter's overhead per cycle is the triplex round trip minus the simplex one of
the same seed: median minus median, and largest minus largest. Both flights must land.

    scripts/voter-overhead.sh [--seeds 1-3] [--out out/voter-overhead]
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import Any, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hs_sil  # noqa: E402
import sil_triplex as st  # noqa: E402

RT = st.Case("RT", "real time, no fault", pacing="realtime", truth_identical=False,
             misses_are_host_overruns=False, gate_answer_time=False, downlinks_identical=True)


def link_of(run: Path) -> dict[str, Any]:
    s = json.loads((run / "sim" / "summary.json").read_text(encoding="utf-8"))
    link = s.get("link") or {}
    return {k: link.get(k) for k in ("median_round_trip_us", "mean_round_trip_us", "max_round_trip_us",
                                      "deadline_misses", "frames_sent")}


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
    procs = hs_sil.ProcessGroups()
    rows, ok = [], True
    for seed in seeds:
        row: dict[str, Any] = {"seed": seed}
        for triplex in (False, True):
            f = st.Flight(f"{'triplex' if triplex else 'simplex'}-seed-{seed}", seed, triplex, RT)
            rec = st.fly(f, tools, out, args.port_base, procs)
            fail = st.score(f, rec, out)
            row["triplex" if triplex else "simplex"] = {**link_of(out / f.key), "failures": fail}
            ok &= not fail
        s, t = row["simplex"], row["triplex"]
        row["added_median_us"] = t["median_round_trip_us"] - s["median_round_trip_us"]
        row["added_max_us"] = t["max_round_trip_us"] - s["max_round_trip_us"]
        rows.append(row)
        print(f"voter_overhead: seed {seed}: simplex median {s['median_round_trip_us']} us max {s['max_round_trip_us']} us; "
              f"triplex median {t['median_round_trip_us']} us max {t['max_round_trip_us']} us", flush=True)
    lines = ["# Voter overhead in real time", "",
             "hs-sim's round trip per cycle (SensorFrame sent to ActuatorCommand accepted), the precision landing "
             "in real time, one flight at a time. Added = triplex minus simplex of the same seed.", "",
             "| Seed | Simplex median / max (us) | Triplex median / max (us) | Added median (us) | Added largest (us) "
             "| Deadline misses (simplex, triplex) | Result |",
             "|---:|---|---|---:|---:|---|---|"]
    for r in rows:
        s, t = r["simplex"], r["triplex"]
        res = "PASS" if not (s["failures"] or t["failures"]) else "FAIL: " + "; ".join(s["failures"] + t["failures"])
        lines.append(f"| {r['seed']} | {s['median_round_trip_us']} / {s['max_round_trip_us']} | "
                     f"{t['median_round_trip_us']} / {t['max_round_trip_us']} | {r['added_median_us']} | "
                     f"{r['added_max_us']} | {s['deadline_misses']}, {t['deadline_misses']} | {res} |")
    lines.append("")
    (out / "report.md").write_text("\n".join(lines), encoding="utf-8")
    (out / "results.json").write_text(json.dumps(rows, indent=1) + "\n", encoding="utf-8")
    print("\n".join(lines))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
