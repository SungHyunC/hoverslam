#!/usr/bin/env python3
"""Run a scenario standalone over many seeds and print the README table.

    python3 tools/sim/standalone_table.py sim/scenarios/hover_dispersed.toml --seeds 1-100

Runs `hs-sim --standalone` (release build, `--sim` or $CARGO_TARGET_DIR/release/hs-sim)
once per seed into a temporary directory and prints min / median / max of the
summary metrics as the markdown table of sim/README.md "Measured numbers".
A scenario with `[pass.landing]` gets the precision-landing rows.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import json
import os
import statistics
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent.parent
DEG = 57.29577951308232

# (label, unit, format, metric from summary.json). Touchdown speeds and tilt are the largest over
# every contact of the run (`touchdown_envelope`, as `landing` scores them), so a hop cannot hide
# a harder first contact; the position and time are the latest touchdown's.
HOVER_ROWS = (
    ("Touchdown vertical speed", "m/s", "{:.3f}", lambda s: s["touchdown_envelope"]["vertical_speed_mps"]),
    ("Touchdown lateral speed", "m/s", "{:.4f}", lambda s: s["touchdown_envelope"]["lateral_speed_mps"]),
    ("Touchdown tilt", "deg", "{:.2f}", lambda s: s["touchdown_envelope"]["tilt_rad"] * DEG),
    ("Touchdown distance from pad center", "m", "{:.3f}", lambda s: s["touchdown"]["position_error_m"]),
    ("Hover altitude error RMS (after 2 s settling)", "m", "{:.3f}",
     lambda s: s["flight"]["hover_error_settled"]["rms_m"]),
    ("Hover altitude error max", "m", "{:.3f}", lambda s: s["flight"]["hover_error_settled"]["max_abs_m"]),
    ("Largest airborne tilt", "deg", "{:.2f}", lambda s: s["flight"]["max_tilt_airborne_rad"] * DEG),
    ("Propellant used", "kg", "{:.1f}", lambda s: s["propellant_used_kg"]),
)
LANDING_ROWS = (
    ("Miss distance from the target pad center", "m", "{:.3f}", lambda s: s["landing"]["miss_distance_m"]),
    ("Touchdown vertical speed", "m/s", "{:.3f}", lambda s: s["landing"]["vertical_speed_mps"]),
    ("Touchdown lateral speed", "m/s", "{:.3f}", lambda s: s["landing"]["lateral_speed_mps"]),
    ("Touchdown tilt", "deg", "{:.2f}", lambda s: s["landing"]["tilt_rad"] * DEG),
    ("Largest airborne tilt (divert)", "deg", "{:.1f}", lambda s: s["flight"]["max_tilt_airborne_rad"] * DEG),
    ("Propellant left", "kg", "{:.1f}", lambda s: s["landing"]["propellant_remaining_kg"]),
    ("Touchdown time", "s", "{:.1f}", lambda s: s["touchdown"]["met_s"]),
)


def parse_seeds(text: str) -> list[int]:
    seeds: list[int] = []
    for part in text.split(","):
        lo, _, hi = part.partition("-")
        seeds.extend(range(int(lo), int(hi or lo) + 1))
    return seeds


def run_seed(sim: Path, scenario: Path, seed: int, out: Path) -> dict:
    d = out / f"seed-{seed}"
    subprocess.run(
        [str(sim), "--scenario", str(scenario), "--standalone", "--seed", str(seed),
         "--quiet", "--no-truth-udp", "--out-dir", str(d)],
        cwd=ROOT, check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    with open(d / "summary.json", encoding="utf-8") as f:
        return json.load(f)


def table(summaries: list[dict], seeds: list[int]) -> str:
    scored = bool(summaries and summaries[0]["landing"]["scored"])
    rows = LANDING_ROWS if scored else HOVER_ROWS
    span = f"seeds {seeds[0]} to {seeds[-1]}" if seeds == list(range(seeds[0], seeds[-1] + 1)) else "seeds"
    passed = sum(1 for s in summaries if s["pass"]["pass"])
    lines = [
        f"| Metric | min / median / max over {span} |",
        "|---|---|",
        f"| Pass{' (`[pass.landing]` included)' if scored else ''} | {passed} of {len(summaries)} |",
    ]
    for label, unit, fmt, get in rows:
        vals = [get(s) for s in summaries if s.get("touchdown")]
        if not vals:
            continue
        cells = " / ".join(fmt.format(v) for v in (min(vals), statistics.median(vals), max(vals)))
        lines.append(f"| {label} | {cells} {unit} |")
    return "\n".join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("scenario", type=Path)
    ap.add_argument("--seeds", default="1-100")
    ap.add_argument("--jobs", type=int, default=os.cpu_count() or 1)
    ap.add_argument("--sim", type=Path, help="hs-sim executable (default: release build)")
    args = ap.parse_args(argv)
    sim = args.sim or Path(os.environ.get("CARGO_TARGET_DIR", ROOT / "target")) / "release" / "hs-sim"
    if not sim.is_file():
        print(f"standalone_table: no hs-sim at {sim} (cargo build --release -p hs-sim)", file=sys.stderr)
        return 2
    seeds = parse_seeds(args.seeds)
    scenario = args.scenario.resolve()
    with tempfile.TemporaryDirectory() as tmp, concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
        summaries = list(pool.map(lambda s: run_seed(sim, scenario, s, Path(tmp)), seeds))
    print(table(summaries, seeds))
    return 0


if __name__ == "__main__":
    sys.exit(main())
