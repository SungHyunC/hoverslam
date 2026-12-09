#!/usr/bin/env python3
"""Plots of one real SIL flight (fsw + sim): the divert, the nav error and the GNSS bias estimate.

    tools/sil/plot_flight.py out/stage2/precision/precision_landing/seed-0007 \
        --hsnav out/stage2/flight/seed-0007.hsnav --out-dir out/stage2/figures

Reads a run directory of tools/sil/hs_sil.py --record-sensors (sim/truth.csv,
sim/summary.json, events.csv) and the navigation output of replaying its recorded sensors
through fsw's filter (`hs-fsw-nav-replay sim/sensors.hssens <file>.hsnav`, docs/nav.md
section 10.2: fsw's C++ filter, bit-identical to the one that flew). Writes three SVGs:

  divert.svg      the flight from above (truth and fsw's estimate, LP-1, TP-1 and their
                  landing zones) and the base height against time with the flight modes;
  nav-error.svg   the position error of fsw's estimate (truth - estimate, E N U) from
                  alignment to touchdown, with the filter's own +-3 sigma band;
  gnss-bias.svg   the GNSS position-bias estimate b_p (E N U) with its +-3 sigma band,
                  against the bias the simulator drew for the seed, from alignment through
                  LAUNCH and the flight.

The truth is moved to the nominal CoM point the filter estimates (a CoM-offset dispersion
moves the true CoM; tools/nav/check_flight.py nominal_com_truth). Standard library only.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import tomllib
from pathlib import Path
from typing import Any, Iterable, Sequence

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "nav"))
import check_flight  # noqa: E402
import hs_sil  # noqa: E402
import navfiles  # noqa: E402
import svgplot  # noqa: E402

N_ERR = 19  # error states (docs/nav.md section 2)
NOMINAL = 2  # NavStatus.NOMINAL
# Error-state indices of the covariance (docs/nav.md section 2): position 0-2, b_p 15-17.
P_IDX, BP_IDX = 0, 15
# State indices of the record: position 0-2, b_p 16-18.
P_STATE, BP_STATE = 0, 16
AXES = ("east", "north", "up")
COLORS = (svgplot.PALETTE[0], svgplot.PALETTE[1], svgplot.PALETTE[2])
MODE_COLORS = {"ASCENT": "#eef3fb", "HOVER": "#f4f4f4", "DIVERT": "#fdf0e6", "TERMINAL_DESCENT": "#eaf6f1",
               "LANDED": "#f7eef5"}


def diag_index(i: int) -> int:
    """Index of P[i][i] in the packed upper triangle (row-major) of a 19 x 19 covariance."""
    return N_ERR * i - i * (i - 1) // 2


def read_truth_rows(path: Path) -> list[dict[str, float]]:
    with path.open(newline="", encoding="utf-8") as f:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(f)]


def mode_spans(rows: Sequence[dict[str, float]]) -> list[tuple[str, float, float]]:
    """(mode, start, end) spans of truth.csv's commanded mode."""
    spans: list[tuple[str, float, float]] = []
    for r in rows:
        name = hs_sil.FLIGHT_MODES[int(r["mode"])] if 0 <= int(r["mode"]) < len(hs_sil.FLIGHT_MODES) else "?"
        if spans and spans[-1][0] == name:
            spans[-1] = (name, spans[-1][1], r["met_s"])
        else:
            spans.append((name, r["met_s"], r["met_s"]))
    return spans


def load_flight(run: Path, hsnav: Path) -> dict[str, Any]:
    summary = json.loads((run / "sim" / "summary.json").read_text(encoding="utf-8"))
    rows = read_truth_rows(run / "sim" / "truth.csv")
    truth = check_flight.read_truth(run / "sim" / "truth.csv")
    com = check_flight.read_com_offset(run / "sim" / "summary.json")
    _header, records = navfiles.read_nav_output(hsnav.read_bytes())
    td = (summary.get("touchdown") or {}).get("tick")
    start = next((i for i, r in enumerate(records) if r["nav_status"] == NOMINAL), None)
    if start is None:
        raise ValueError(f"{hsnav}: the filter never reaches NOMINAL")
    nav = []
    for r in records[start:]:
        t = truth.get(r["tick"])
        if t is None:
            continue
        t = check_flight.nominal_com_truth(t, com)
        cov = r["covariance"]
        nav.append({
            "t": r["met_us"] * 1e-6,
            "tick": r["tick"],
            "est": r["state"][P_STATE:P_STATE + 3],
            "err": [t["p"][i] - r["state"][P_STATE + i] for i in range(3)],
            "sig": [math.sqrt(max(cov[diag_index(P_IDX + i)], 0.0)) for i in range(3)],
            "bp": r["state"][BP_STATE:BP_STATE + 3],
            "bp_sig": [math.sqrt(max(cov[diag_index(BP_IDX + i)], 0.0)) for i in range(3)],
        })
    return {"summary": summary, "rows": rows, "nav": nav, "touchdown_tick": td,
            "bias": hs_sil.gnss_bias(summary) or [0.0, 0.0, 0.0]}


LABEL_CHAR_PX = 6.2  # [px] width of an upper-case character at 9.5 px, generously
PLOT_HZ = 10.0  # [Hz] samples drawn in the time plots (the filter runs at 100 Hz)


def decimate(nav: Sequence[dict[str, Any]], hz: float = PLOT_HZ) -> list[dict[str, Any]]:
    """Every sample at least 1/hz after the last one kept, and always the last (touchdown)."""
    out: list[dict[str, Any]] = []
    for n in nav:
        if not out or n["t"] - out[-1]["t"] >= 1.0 / hz - 1e-9:
            out.append(n)
    if nav and out[-1] is not nav[-1]:
        out.append(nav[-1])
    return out


def _shade_modes(ax: svgplot.Axes, spans: Sequence[tuple[str, float, float]], label: bool = True) -> None:
    for name, a, b in spans:
        col = MODE_COLORS.get(name)
        if col is None or b <= a or b < ax.xlim[0] or a > ax.xlim[1]:
            continue
        a, b = max(a, ax.xlim[0]), min(b, ax.xlim[1])
        x0, x1 = ax.px(a), ax.px(b)
        ax.c.add(f'<rect x="{x0:.1f}" y="{ax.y0}" width="{x1 - x0:.1f}" height="{ax.h}" fill="{col}"/>')
        if not label or x1 - x0 < 8:
            continue
        if len(name) * LABEL_CHAR_PX + 6 <= x1 - x0:  # fits across the band
            ax.c.text((x0 + x1) / 2, ax.y0 + 13, name, 9.5, "middle", svgplot.MUTED)
        else:  # a narrow band: the name reads upwards inside it, from the bottom
            ax.c.text((x0 + x1) / 2 + 3.5, ax.y0 + ax.h - 4, name, 9.5, "start", svgplot.MUTED, rotate=-90)


def render_divert(f: dict[str, Any], site: dict[str, Any], title: str) -> str:
    rows, nav, s = f["rows"], f["nav"], f["summary"]
    pads = {p["id"]: p for p in site["pad"]}
    target = pads[(s.get("landing") or {}).get("target_pad_id", 2)]
    launch = pads[site["site"]["launch_pad_id"]]
    c = svgplot.Canvas(1120, 560)
    c.text(20, 24, title, 14, "start", svgplot.INK, "bold")
    # Left: from above.
    xs = [r["pos_x_m"] for r in rows] + [launch["position_m"][0], target["position_m"][0]]
    ys = [r["pos_y_m"] for r in rows] + [launch["position_m"][1], target["position_m"][1]]
    pad = 6.0
    ax = svgplot.Axes(c, 70, 60, 430, 400, (min(xs) - pad, max(xs) + pad), (min(ys) - pad, max(ys) + pad),
                      equal=True)
    ax.frame("east [m]", "north [m]", "From above")
    for p in (launch, target):
        ax.circle(p["position_m"][0], p["position_m"][1], p["landing_zone_radius_m"], "#888", fill="#f2f2f2")
        ax.marker(p["position_m"][0], p["position_m"][1], svgplot.INK, 4, "x")
        ax.label(p["position_m"][0], p["position_m"][1], f"{p['name']}", dx=8, dy=-8, size=11)
    ax.line([r["pos_x_m"] for r in rows], [r["pos_y_m"] for r in rows], svgplot.PALETTE[0], 2.0)
    ax.line([n["est"][0] for n in nav], [n["est"][1] for n in nav], svgplot.PALETTE[1], 1.2, dash="4 3")
    td = (s.get("landing") or {}).get("touchdown_position_m")
    if td:
        ax.marker(td[0], td[1], svgplot.PALETTE[0], 4)
    svgplot.legend(c, 70, 500, [("truth (CoM)", svgplot.PALETTE[0], "line"),
                                ("fsw's estimate (nominal CoM point)", svgplot.PALETTE[1], "dash")])
    # Right: base height against time.
    t_end = rows[-1]["met_s"]
    bx = svgplot.Axes(c, 590, 60, 500, 400, (0.0, t_end), (0.0, max(r["altitude_m"] for r in rows) * 1.12))
    _shade_modes(bx, mode_spans(rows))
    bx.frame("mission elapsed time [s]", "base height above the pad [m]", "Altitude and flight modes")
    bx.line([r["met_s"] for r in rows], [r["altitude_m"] for r in rows], svgplot.PALETTE[0], 2.0)
    miss = (s.get("landing") or {}).get("miss_distance_m")
    worst = s.get("touchdown_envelope") or {}
    contacts = len(s.get("touchdowns") or [])
    over = "" if contacts <= 1 else f" (largest over {contacts} contacts)"
    c.text(590, 512, f"Truth miss {miss:.2f} m from the {target['name']} centre; touchdown "
           f"{worst.get('vertical_speed_mps', float('nan')):.2f} m/s down, "
           f"{worst.get('lateral_speed_mps', float('nan')):.2f} m/s lateral{over}.",
           11.5, "start", svgplot.INK)
    c.text(590, 530, "Shading: fsw's commanded flight mode (truth.csv). Height of the base centre (truth).",
           10.5, "start", svgplot.MUTED)
    return c.svg()


def _until_touchdown(f: dict[str, Any]) -> list[dict[str, Any]]:
    td = f["touchdown_tick"]
    return [n for n in f["nav"] if td is None or n["tick"] <= td]


def render_nav_error(f: dict[str, Any], title: str) -> str:
    nav = _until_touchdown(f)
    spans = mode_spans(f["rows"])
    t0, t1 = nav[0]["t"], nav[-1]["t"]
    c = svgplot.Canvas(1120, 640)
    c.text(20, 24, title, 14, "start", svgplot.INK, "bold")
    inside = 0
    for i, name in enumerate(AXES):
        lim = max(max(3 * n["sig"][i] for n in nav), max(abs(n["err"][i]) for n in nav)) * 1.1
        ax = svgplot.Axes(c, 80, 60 + i * 180, 1000, 140, (t0, t1), (-lim, lim))
        _shade_modes(ax, spans, label=(i == 0))
        ax.frame("mission elapsed time [s]" if i == 2 else "", f"{name} [m]",
                 f"{name.capitalize()} position error, truth − estimate")
        drawn = decimate(nav)
        ts = [n["t"] for n in drawn]
        up = [3 * n["sig"][i] for n in drawn]
        pts = " ".join(f"{ax.px(t):.1f},{ax.py(u):.1f}" for t, u in zip(ts, up))
        pts += " " + " ".join(f"{ax.px(t):.1f},{ax.py(-u):.1f}" for t, u in zip(reversed(ts), reversed(up)))
        c.add(f'<polygon points="{pts}" fill="{COLORS[i]}" fill-opacity="0.15" stroke="none"/>')
        ax.line(ts, up, COLORS[i], 0.8, opacity=0.6)
        ax.line(ts, [-u for u in up], COLORS[i], 0.8, opacity=0.6)
        ax.line(ts, [n["err"][i] for n in drawn], svgplot.INK, 1.1)
        inside += sum(1 for n in nav if abs(n["err"][i]) <= 3 * n["sig"][i])
    share = inside / (3 * len(nav))
    c.text(80, 612, f"Band: ±3σ from the filter's covariance. {100 * share:.2f} % of the {3 * len(nav)} "
           f"axis samples lie inside it, from the end of alignment (MET {t0:.1f} s) to touchdown "
           f"(MET {t1:.1f} s); drawn at {PLOT_HZ:g} Hz.", 11, "start", svgplot.MUTED)
    return c.svg()


def render_gnss_bias(f: dict[str, Any], title: str) -> str:
    nav = _until_touchdown(f)
    spans = mode_spans(f["rows"])
    bias = f["bias"]
    t0, t1 = nav[0]["t"], nav[-1]["t"]
    c = svgplot.Canvas(1120, 640)
    c.text(20, 24, title, 14, "start", svgplot.INK, "bold")
    launch = next((a for m, a, _b in spans if m == "ASCENT"), None)
    for i, name in enumerate(AXES):
        vals = [n["bp"][i] for n in nav] + [bias[i]]
        lo = min(min(n["bp"][i] - 3 * n["bp_sig"][i] for n in nav[len(nav) // 20:]), min(vals)) - 0.05
        hi = max(max(n["bp"][i] + 3 * n["bp_sig"][i] for n in nav[len(nav) // 20:]), max(vals)) + 0.05
        ax = svgplot.Axes(c, 80, 60 + i * 180, 1000, 140, (t0, t1), (lo, hi))
        _shade_modes(ax, spans, label=(i == 0))
        ax.frame("mission elapsed time [s]" if i == 2 else "", f"{name} [m]", f"GNSS position bias, {name}")
        drawn = decimate(nav)
        ts = [n["t"] for n in drawn]
        up = [n["bp"][i] + 3 * n["bp_sig"][i] for n in drawn]
        dn = [n["bp"][i] - 3 * n["bp_sig"][i] for n in drawn]
        pts = " ".join(f"{ax.px(t):.1f},{ax.py(min(max(u, lo), hi)):.1f}" for t, u in zip(ts, up))
        pts += " " + " ".join(f"{ax.px(t):.1f},{ax.py(min(max(d, lo), hi)):.1f}"
                              for t, d in zip(reversed(ts), reversed(dn)))
        c.add(f'<polygon points="{pts}" fill="{COLORS[i]}" fill-opacity="0.15" stroke="none"/>')
        ax.hline(bias[i], svgplot.INK, "6 4", f"drawn bias {bias[i]:+.3f} m")
        ax.line(ts, [n["bp"][i] for n in drawn], COLORS[i], 1.6)
        if launch is not None:
            ax.c.add(f'<line x1="{ax.px(launch):.1f}" y1="{ax.y0}" x2="{ax.px(launch):.1f}" '
                     f'y2="{ax.y0 + ax.h}" stroke="{svgplot.MUTED}" stroke-dasharray="2 3"/>')
    at = next((n for n in nav if launch is not None and n["t"] >= launch), nav[-1])
    err = [at["bp"][i] - bias[i] for i in range(3)]
    end = nav[-1]
    end_err = [end["bp"][i] - bias[i] for i in range(3)]
    c.text(80, 612, f"b_p estimate (solid) with ±3σ (band) against the simulator's draw for the seed (dashed). "
           f"At LAUNCH (dotted, MET {at['t']:.1f} s) the horizontal error is "
           f"{hs_sil.hypot2(err[0], err[1]):.3f} m; at touchdown {hs_sil.hypot2(end_err[0], end_err[1]):.3f} m.",
           11, "start", svgplot.MUTED)
    return c.svg()


def main(argv: Iterable[str] | None = None) -> int:
    argv_list = sys.argv[1:] if argv is None else list(argv)
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("run", type=Path, help="SIL run directory (hs_sil.py --record-sensors)")
    p.add_argument("--hsnav", type=Path, required=True, help="hs-fsw-nav-replay output for the run's sensors")
    p.add_argument("--site", type=Path, default=Path("config/site.toml"))
    p.add_argument("--out-dir", type=Path, default=Path("."))
    args = p.parse_args(argv_list)
    try:
        f = load_flight(args.run, args.hsnav)
        site = tomllib.loads(args.site.read_text(encoding="utf-8"))
    except (OSError, ValueError, KeyError, navfiles.FormatError) as e:
        print(f"plot_flight: {e}", file=sys.stderr)
        return 2
    s = f["summary"]
    name = f"{s.get('scenario')}, seed {s.get('seed')}"
    args.out_dir.mkdir(parents=True, exist_ok=True)
    (args.out_dir / "divert.svg").write_text(
        render_divert(f, site, f"SIL precision landing ({name}): hs-fsw against hs-sim"), encoding="utf-8")
    (args.out_dir / "nav-error.svg").write_text(
        render_nav_error(f, f"Navigation error of fsw's filter with its ±3σ band ({name})"), encoding="utf-8")
    (args.out_dir / "gnss-bias.svg").write_text(
        render_gnss_bias(f, f"GNSS bias estimate converging to the drawn bias on the pad ({name})"),
        encoding="utf-8")
    print(f"plot_flight: {args.out_dir}/divert.svg, nav-error.svg, gnss-bias.svg", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
