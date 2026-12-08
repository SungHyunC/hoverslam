#!/usr/bin/env python3
"""Top-down trajectory plot of SIL precision landings (docs/sil.md).

Reads the truth tracks (<run>/sim/truth.csv) and touchdowns (<run>/sim/summary.json)
of the runs of one or more hs_sil campaign directories and draws, as SVG:

  left:  the truth tracks seen from above, with LP-1 and TP-1 and their landing
         zones (config/site.toml);
  right: TP-1 close up: the touchdown scatter (truth, and fsw's own estimate of the
         base centre in its first LANDED packet, <run>/fsw_landed.json), the
         scenario's precision-miss circle, the median truth miss and the
         landing-zone edge.

    tools/sil/plot_tracks.py out/sil-precision --out out/sil-precision/tracks.svg
    tools/sil/plot_tracks.py out/sil-precision --max-runs 20 --title "precision_landing, seeds 1-20"

Standard library only (Python >= 3.11 for tomllib).
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import shlex
import statistics
import sys
import tomllib
from pathlib import Path
from typing import Any, Iterable

sys.path.insert(0, str(Path(__file__).resolve().parent))
import hs_sil  # noqa: E402
import stage2_table  # noqa: E402
import svgplot  # noqa: E402

TRACK_HZ = 10.0  # [Hz] resampling of the 100 Hz truth log for the plot


def load_site(path: Path) -> list[dict[str, Any]]:
    return tomllib.loads(path.read_text(encoding="utf-8"))["pad"]


def read_track(truth_csv: Path) -> list[tuple[float, float]]:
    pts: list[tuple[float, float]] = []
    next_t = -1.0
    with truth_csv.open(newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            t = float(row["met_s"])
            if t >= next_t:
                pts.append((float(row["pos_x_m"]), float(row["pos_y_m"])))
                next_t = t + 1.0 / TRACK_HZ
    return pts


def find_runs(dirs: Iterable[Path]) -> list[Path]:
    runs: list[Path] = []
    for d in dirs:
        if (d / "sim" / "summary.json").is_file():
            runs.append(d)
        else:
            runs.extend(sorted(p.parent.parent for p in d.glob("seed-*/sim/summary.json")))
    return runs


REPO = Path(__file__).resolve().parents[2]


def public_arg(arg: str) -> str:
    """An argument as the published footer may show it: an absolute path inside the repository
    relative to it, one outside it by its name only (no local paths in published figures)."""
    if "=" in arg and arg.startswith("--"):
        key, value = arg.split("=", 1)
        return f"{key}={public_arg(value)}"
    p = Path(arg)
    if not p.is_absolute():
        return arg
    try:
        return p.resolve().relative_to(REPO).as_posix()
    except ValueError:
        return f".../{p.name}"


def render(runs: list[dict[str, Any]], pads: list[dict[str, Any]], title: str, command: str) -> str:
    c = svgplot.Canvas(1120, 610)
    c.text(20, 26, title, 15, "start", svgplot.INK, "bold")
    target_id = runs[0]["summary"]["landing"]["target_pad_id"]
    target = next(p for p in pads if p["id"] == target_id)
    tx, ty = target["position_m"][0], target["position_m"][1]
    limit = runs[0]["summary"]["landing"]["limits"]["max_miss_distance_m"]
    track_col, td_col, gd_col = svgplot.PALETTE[0], svgplot.PALETTE[1], svgplot.PALETTE[2]

    # Left: the whole flight.
    xs = [x for r in runs for x, _ in r["track"]] + [p["position_m"][0] for p in pads]
    ys = [y for r in runs for _, y in r["track"]] + [p["position_m"][1] for p in pads]
    pad = 6.0
    ax = svgplot.Axes(c, 70, 60, 520, 420, (min(xs) - pad, max(xs) + pad), (min(ys) - pad, max(ys) + pad), equal=True)
    ax.frame("east [m]", "north [m]", "Truth tracks, top-down")
    for p in pads:
        px, py = p["position_m"][0], p["position_m"][1]
        ax.circle(px, py, p["landing_zone_radius_m"], "#888", fill="#f2f2f2", fill_opacity=1.0)
        ax.marker(px, py, svgplot.INK, 3, "x")
        # Outside the zone, on the side away from the other pads, clear of the circle and the tracks.
        rpx = abs(ax.px(px + p["landing_zone_radius_m"]) - ax.px(px))
        above = py >= statistics.mean(q["position_m"][1] for q in pads)
        ax.label(px, py, f'{p["name"]} ({p["landing_zone_radius_m"]:g} m zone)', dx=0,
                 dy=-(rpx + 6) if above else rpx + 14, color=svgplot.INK, anchor="middle")
    for r in runs:
        ax.line([x for x, _ in r["track"]], [y for _, y in r["track"]], track_col, 1.0, opacity=0.45)
    for r in runs:
        tdx, tdy = r["summary"]["landing"]["touchdown_position_m"]
        ax.marker(tdx, tdy, td_col, 2.2)
    wind = runs[0]["wind"]
    if wind is not None and math.hypot(*wind) > 0.05:
        # Wind arrow in the corner, 1.2 m per m/s, pointing where the wind blows to.
        ox, oy = ax.xlim[0] + 6, ax.ylim[1] - 6
        k = 1.2
        ex, ey = ox + wind[0] * k, oy + wind[1] * k
        ax.line([ox, ex], [oy, ey], svgplot.MUTED, 2)
        speed = math.hypot(*wind)
        ux, uy = wind[0] / speed, wind[1] / speed
        head = 1.2  # [m] arrowhead barbs, 30 degrees off the shaft
        for sgn in (1, -1):
            c30, s30 = math.cos(math.radians(150)), sgn * math.sin(math.radians(150))
            ax.line([ex, ex + head * (ux * c30 - uy * s30)], [ey, ey + head * (ux * s30 + uy * c30)], svgplot.MUTED, 2)
        ax.label(ox, oy, f"steady wind {speed:.1f} m/s (blowing towards)", dx=-4, dy=16, size=10.5,
                 color=svgplot.MUTED)

    # Right: TP-1 close up.
    half = max(1.3, limit * 1.3, max(r["miss"] for r in runs) * 1.15, max(r["fmiss"] for r in runs) * 1.15)
    bx = svgplot.Axes(c, 690, 60, 400, 420, (tx - half, tx + half), (ty - half, ty + half), equal=True)
    bx.frame("east [m]", "north [m]", f'{target["name"]} close up: touchdowns')
    bx.circle(tx, ty, target["landing_zone_radius_m"], "#888", fill="#f2f2f2")
    bx.circle(tx, ty, limit, svgplot.INK, width=1.4)
    med = statistics.median(r["miss"] for r in runs)
    bx.circle(tx, ty, med, td_col, dash="5 4", width=1.2)
    bx.marker(tx, ty, svgplot.INK, 4, "x")
    for r in runs:
        tdx, tdy = r["summary"]["landing"]["touchdown_position_m"]
        fx, fy = r["fsw"][0], r["fsw"][1]
        bx.line([tdx, fx], [tdy, fy], "#bbbbbb", 0.8)
    for r in runs:
        tdx, tdy = r["summary"]["landing"]["touchdown_position_m"]
        bx.marker(r["fsw"][0], r["fsw"][1], gd_col, 3.0, "s", filled=False)
        bx.marker(tdx, tdy, td_col, 3.4)
    svgplot.legend(c, 690, 530, [
        ("truth touchdown", td_col, "o"),
        ("fsw's estimate at LANDED", gd_col, "s"),
    ])
    svgplot.legend(c, 935, 530, [
        (f"median truth miss {med:.2f} m", td_col, "dash"),
        (f"{limit:g} m precision limit", svgplot.INK, "line"),
    ])
    c.text(690, 566, f"Grey lines join each pair. Truth miss max {max(r['miss'] for r in runs):.2f} m;", 11, "start",
           svgplot.MUTED)
    c.text(690, 582, f"fsw-estimated miss median {statistics.median(r['fmiss'] for r in runs):.2f} m, "
           f"max {max(r['fmiss'] for r in runs):.2f} m.", 11, "start", svgplot.MUTED)
    c.text(70, 535, f"{len(runs)} runs. Tracks: truth CoM position at {TRACK_HZ:g} Hz.", 11, "start", svgplot.MUTED)
    c.text(70, 551, "Touchdowns: base centre at first contact (summary.json).", 11, "start", svgplot.MUTED)
    c.text(20, 598, command, 10, "start", svgplot.MUTED)
    return c.svg()


def main(argv: Iterable[str] | None = None) -> int:
    argv_list = sys.argv[1:] if argv is None else list(argv)
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("campaigns", nargs="+", type=Path, help="hs_sil campaign directories (or single run directories)")
    p.add_argument("--site", type=Path, default=Path("config/site.toml"))
    p.add_argument("--max-runs", type=int, default=None, help="plot at most this many runs (in seed order)")
    p.add_argument("--title", default=None)
    p.add_argument("--out", type=Path, default=Path("tracks.svg"))
    args = p.parse_args(argv_list)
    run_dirs = find_runs(args.campaigns)
    if args.max_runs is not None:
        run_dirs = run_dirs[: args.max_runs]
    runs = []
    for d in run_dirs:
        summary = json.loads((d / "sim" / "summary.json").read_text(encoding="utf-8"))
        landing = summary.get("landing") or {}
        if landing.get("touchdown_position_m") is None or not (d / "sim" / "truth.csv").is_file():
            print(f"plot_tracks: {d}: no touchdown or no truth.csv, skipped", file=sys.stderr)
            continue
        landed_file = d / hs_sil.LANDED_STATE
        if not landed_file.is_file():
            print(f"plot_tracks: {d}: no {hs_sil.LANDED_STATE} (fsw never reported LANDED, or the run "
                  "predates it), so fsw's estimated touchdown is unknown", file=sys.stderr)
            return 2
        fsw_base = json.loads(landed_file.read_text(encoding="utf-8"))["base_m"]
        pad = landing["target_pad_position_m"]
        scen = None
        cmd_file = d / "commands.txt"
        if cmd_file.is_file():
            words = shlex.split(cmd_file.read_text(encoding="utf-8").splitlines()[-1])
            if "--scenario" in words:
                scen = Path(words[words.index("--scenario") + 1])
        wind = None
        if scen is not None and scen.is_file():
            wind = tomllib.loads(scen.read_text(encoding="utf-8")).get("wind", {}).get("steady_mps", [0, 0])[:2]
        runs.append({
            "dir": d,
            "summary": summary,
            "track": read_track(d / "sim" / "truth.csv"),
            "fsw": fsw_base,
            "miss": landing["miss_distance_m"],
            "fmiss": hs_sil.hypot2(fsw_base[0] - pad[0], fsw_base[1] - pad[1]),
            "wind": wind,
        })
    if not runs:
        print("plot_tracks: no runs with a touchdown", file=sys.stderr)
        return 1
    scen_names = sorted({r["summary"]["scenario"] for r in runs})
    seeds = [r["summary"]["seed"] for r in runs]
    title = args.title or (f"{', '.join(scen_names)}: {len(runs)} SIL precision landings "
                           f"(seeds {stage2_table.seed_ranges(seeds)})")
    svg = render(runs, load_site(args.site), title, shlex.join(["tools/sil/plot_tracks.py", *map(public_arg, argv_list)]))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(svg, encoding="utf-8")
    print(f"plot_tracks: {len(runs)} runs -> {args.out}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
