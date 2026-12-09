#!/usr/bin/env python3
"""FDIR-10's second clause against each drift flight's fault-free twin (docs/fdir.md 3.7).

FDIR-10 bounds the landing error a common GNSS drift causes: at most 0.3 x the drift
accumulated from its onset to the touchdown. The error it causes is the distance from the
landing point of the same flight without the drift: the twin, the same hs-sim seed, mission
and configuration, no fault. Measured from the pad instead, the error also holds the
landing error the flight has without any fault.

Input: a drift campaign flown by tools/sil/fdir_campaign.py (its results.json and each
flight's sim/summary.json). This flies every flight's twin with hs_sil.py, then writes
<out>/report.md and <out>/results.json with both ratios per flight:

    twin  |landing point - twin's landing point| / drift   (the clause's measure)
    pad   the landing error from the pad / drift           (the campaign's report)

Usually run through scripts/drift-twins.sh, which flies the campaign first. Exit code: 0
every twin ratio within the bound, 1 one above it (the clause not met), 2 usage error or a
twin that did not fly.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import subprocess
import sys
from pathlib import Path
from typing import Any, Sequence

sys.path.insert(0, str(Path(__file__).resolve().parent))
import fdir_campaign as fcm  # noqa: E402
import hs_sil  # noqa: E402
import sil_fdir  # noqa: E402  (management_nav)

ROOT = Path(__file__).resolve().parents[2]
BOUND = 0.3  # FDIR-10: landing error <= 0.3 x the drift accumulated since onset


def first_touchdown_xy(summary: dict[str, Any]) -> tuple[float, float] | None:
    tds = summary.get("touchdowns") or []
    if not tds or "position_m" not in tds[0]:
        return None
    x, y = tds[0]["position_m"][:2]
    return float(x), float(y)


def ratios(record: dict[str, Any], flown: tuple[float, float], twin: tuple[float, float]) -> dict[str, Any] | None:
    """Both ratios of one drift flight, from its record (fdir_campaign results.json), its own
    first touchdown point and its twin's; None when the drift had not begun at touchdown."""
    td, f, onset = record.get("first_touchdown"), record.get("fault") or {}, record.get("onset_met_s")
    if not td or onset is None or "rate_mps" not in f or td["met_s"] <= onset:
        return None
    drift = f["rate_mps"] * (td["met_s"] - onset)
    caused = math.dist(flown, twin)
    return {"flight": record["flight"], "sim_seed": record["sim_seed"], "rate_mps": f["rate_mps"],
            "drift_m": drift, "caused_m": caused, "pad_error_m": td["position_error_m"],
            "twin": caused / drift, "pad": td["position_error_m"] / drift}


def report(rows: Sequence[dict[str, Any]], command: str) -> list[str]:
    worst_twin = max(rows, key=lambda r: r["twin"])
    worst_pad = max(rows, key=lambda r: r["pad"])
    over_twin = [r["flight"] for r in rows if r["twin"] > BOUND]
    over_pad = [r["flight"] for r in rows if r["pad"] > BOUND]
    verdict = "met" if not over_twin else f"NOT met: {len(over_twin)} flight(s) above {BOUND}"
    lines = [
        "# FDIR-10's second clause against the fault-free twins", "",
        f"{len(rows)} drift flights, each against its fault-free twin (the same hs-sim seed, mission and "
        "configuration, no fault). Drift: the rate times the time from onset to the first touchdown. "
        f"Twin: the distance between the two first touchdown points over the drift, the clause's measure "
        f"(at most {BOUND}). Pad: the landing error from the pad over the drift, which also holds the "
        "twin's own landing error.", "",
        f"**Clause {verdict}.** Largest twin ratio {worst_twin['twin']:.3f} (flight {worst_twin['flight']}: "
        f"{worst_twin['caused_m']:.2f} m against {worst_twin['drift_m']:.2f} m); largest pad ratio "
        f"{worst_pad['pad']:.3f} (flight {worst_pad['flight']}: {worst_pad['pad_error_m']:.2f} m against "
        f"{worst_pad['drift_m']:.2f} m), {len(over_pad)} flight(s) above {BOUND} from the pad.", "",
        f"Command: `{command}`", "",
        "| Flight | Rate (m/s) | Drift (m) | Moved by the drift (m) | Twin ratio | Error from the pad (m) | Pad ratio |",
        "|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for r in sorted(rows, key=lambda r: -r["twin"]):
        lines.append(f"| {r['flight']} | {r['rate_mps']:.4f} | {r['drift_m']:.3f} | {r['caused_m']:.3f} | "
                     f"{r['twin']:.3f} | {r['pad_error_m']:.3f} | {r['pad']:.3f} |")
    return lines + [""]


def main(argv: Sequence[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--campaign", type=Path, default=ROOT / "tools/sil/campaigns/stage3/fdir_common_drift.toml")
    p.add_argument("--drift", required=True, type=Path, help="the drift campaign's output directory")
    p.add_argument("--fsw", required=True, type=Path)
    p.add_argument("--sim", required=True, type=Path)
    p.add_argument("--out", required=True, type=Path)
    p.add_argument("--jobs", type=int, default=1)
    p.add_argument("--port-base", type=int, default=41000)
    args = p.parse_args(argv)

    campaign = fcm.load_campaign(args.campaign)
    if campaign.type != "drift" or len(campaign.missions) != 1:
        print("drift_twins: the campaign must be a drift campaign of one mission", file=sys.stderr)
        return hs_sil.EXIT_USAGE
    mission = campaign.missions[0]
    records = json.loads((args.drift / "results.json").read_text(encoding="utf-8"))["flights"]
    flown: dict[int, tuple[float, float]] = {}
    for r in records:
        s = args.drift / "flights" / f"flight-{r['flight']:05d}" / "sim" / "summary.json"
        xy = first_touchdown_xy(json.loads(s.read_text(encoding="utf-8"))) if s.is_file() else None
        if xy is not None:
            flown[r["flight"]] = xy
    seeds = sorted({r["sim_seed"] for r in records if r["flight"] in flown})

    args.out.mkdir(parents=True, exist_ok=True)
    cmd = [sys.executable, str(ROOT / "tools/sil/hs_sil.py"), "--fsw", str(args.fsw), "--sim", str(args.sim),
           "--seeds", ",".join(map(str, seeds)), "--scenario", str(mission.scenario),
           "--sequence", str(mission.sequence), "--jobs", str(args.jobs), "--port-base", str(args.port_base),
           "--timeout", str(campaign.timeout_s), "--out", str(args.out / "twins")]
    cmd += [f"--sim-arg={a}" for a in mission.sim_args]
    if campaign.management:
        cmd += ["--fsw-arg=--nav", f"--fsw-arg={sil_fdir.management_nav(args.out).resolve()}"]
    with open(args.out / "twins.log", "w", encoding="utf-8") as log:
        rc = subprocess.run(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT).returncode
    if rc not in (hs_sil.EXIT_OK, hs_sil.EXIT_FAILED):  # a twin may fail a bound and still have landed
        print(f"drift_twins: hs_sil.py exit {rc} (see {args.out / 'twins.log'})", file=sys.stderr)
        return hs_sil.EXIT_USAGE

    rows, missing = [], []
    for r in records:
        if r["flight"] not in flown:
            continue
        s = args.out / "twins" / f"seed-{r['sim_seed']}" / "sim" / "summary.json"
        twin = first_touchdown_xy(json.loads(s.read_text(encoding="utf-8"))) if s.is_file() else None
        if twin is None:
            missing.append(r["flight"])
            continue
        row = ratios(r, flown[r["flight"]], twin)
        if row is not None:
            rows.append(row)
    if missing or not rows:
        print(f"drift_twins: no twin touchdown for flight(s) {missing}", file=sys.stderr)
        return hs_sil.EXIT_USAGE
    command = hs_sil.portable_command(os.environ.get("HS_MC_COMMAND") or " ".join(["tools/sil/drift_twins.py", *(argv or sys.argv[1:])]))
    (args.out / "report.md").write_text("\n".join(report(rows, command)), encoding="utf-8")
    (args.out / "results.json").write_text(json.dumps({"bound": BOUND, "flights": rows}, indent=1), encoding="utf-8")
    print("\n".join(report(rows, command)[4:5]))
    return hs_sil.EXIT_OK if all(r["twin"] <= BOUND for r in rows) else hs_sil.EXIT_FAILED


if __name__ == "__main__":
    sys.exit(main())
