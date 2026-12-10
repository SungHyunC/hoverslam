#!/usr/bin/env python3
"""The deck's charts, from <out>/data.json only: each as SVG and as a 1920x1080 PNG in
<out>/charts/, in one style (media/style.py), each with its source line."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import style  # noqa: E402

style.apply()
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402
from matplotlib.transforms import blended_transform_factory  # noqa: E402
from matplotlib.ticker import FuncFormatter, LogLocator, NullFormatter  # noqa: E402

RUN = "48340606695"


def figure(title: str, subtitle: str, source: str, rect=(0.07, 0.13, 0.88, 0.66)):
    fig = plt.figure(figsize=(style.W / 100, style.H / 100), dpi=100)
    fig.text(0.04, 0.93, title, fontsize=38, fontweight="bold", color=style.TEXT, va="center")
    fig.text(0.04, 0.875, subtitle, fontsize=22, color=style.TEXT2, va="center")
    fig.text(0.04, 0.03, "Source: " + source, fontsize=15, color=style.TEXT2, va="center")
    ax = fig.add_axes(rect)
    return fig, ax


def save(fig, out: Path, name: str) -> None:
    out.mkdir(parents=True, exist_ok=True)
    fig.savefig(out / f"{name}.svg", metadata={"Date": None, "Creator": None})
    fig.savefig(out / f"{name}.png", dpi=100, metadata={"Software": None})
    plt.close(fig)


def row_text(fig, ax, xfig, y, text, **kw):
    """Text at figure x and data y: row labels that stay on their row whatever the limits."""
    return ax.text(xfig, y, text, transform=blended_transform_factory(fig.transFigure, ax.transData),
                   clip_on=False, **kw)


def v(d, key):
    return d["values"][key]["value"]


def campaigns(d, out):
    names = ["fdir_sensor_faults", "fdir_second_fault", "fdir_relay_faults", "fdir_control",
             "fdir_common_drift", "fdir_pad", "triplex"]
    notes = {"fdir_control": "gate: 0 isolations, 0 stage-3 faults",
             "fdir_common_drift": "reported; FDIR-10 timing separately",
             "fdir_pad": f"all {v(d, 'stage3.fdir_pad.flights')} refused LAUNCH as required",
             "triplex": f"truth.csv identical in {v(d, 'stage3.triplex.truth_identical')} of {v(d, 'stage3.triplex.flights')}"}
    fig, ax = figure("Seven stage-3 campaigns: every flight safe",
                     "Safe flights and the one-sided 95 % Clopper-Pearson lower bound on the safe fraction, against each gate",
                     f"weekly Monte Carlo run {RUN}, campaign-*/results.json (README § Stage 3)",
                     rect=(0.31, 0.13, 0.43, 0.68))
    y = np.arange(len(names))[::-1]
    for yi, n in zip(y, names):
        lb, safe, fl = v(d, f"stage3.{n}.lower_bound_pct"), v(d, f"stage3.{n}.safe"), v(d, f"stage3.{n}.flights")
        ax.plot([lb, 100], [yi, yi], color=style.BLUE, lw=5, solid_capstyle="round", zorder=3)
        ax.plot([lb], [yi], "o", ms=16, color=style.BLUE, mec=style.SURFACE, mew=2, zorder=4)
        ax.text(lb - 0.08, yi + 0.27, f"{lb:.2f} %", ha="right", va="center", fontsize=19, color=style.TEXT)
        g = d["values"].get(f"stage3.{n}.gate_pct")
        if g:
            ax.plot([g["value"]], [yi], marker="|", ms=40, mew=4, color=style.GATE, zorder=5)
            ax.text(g["value"], yi - 0.36, f"gate {g['value']:.0f} %", ha="center", va="top", fontsize=16, color=style.TEXT2)
        row_text(fig, ax, 0.04, yi, v(d, f"stage3.{n}.label"), fontsize=21,
                 color=style.TEXT, va="center")
        row_text(fig, ax, 0.29, yi, f"{safe:,}/{fl:,}", fontsize=20,
                 color=style.TEXT, va="center", ha="right", family="DejaVu Sans Mono")
        if n in notes:
            row_text(fig, ax, 0.755, yi, notes[n], fontsize=17,
                     color=style.TEXT2, va="center")
    fig.text(0.29, 0.835, "safe / flights", fontsize=17, color=style.TEXT2, ha="right")
    ax.set_xlim(96.5, 100.15)
    ax.set_ylim(-0.7, len(names) - 0.4)
    ax.set_yticks([])
    ax.spines["left"].set_visible(False)
    ax.set_xlabel("95 % lower bound on the safe fraction (%)")
    ax.grid(axis="y", visible=False)
    fig.canvas.draw()  # positions above use the final transforms
    save(fig, out, "01-campaigns")


def relay(d, out):
    h = v(d, "stage3.relay_history") if "stage3.relay_history" in d["values"] else v(d, "relay.history")
    b = v(d, "relay.history_bounds_pct")
    fig, ax = figure("Relay faults: from 869 to 1000 of 1000",
                     "The same campaign of one stage-2 relay fault per precision landing, safe landings over the fixes",
                     f"README § Stage 3 “The relay faults, against stage 2”; weekly run {RUN} "
                     "campaign-fdir_relay_faults/results.json; bounds: tools/sil/montecarlo.py",
                     rect=(0.09, 0.17, 0.86, 0.62))
    x = np.arange(len(h))
    ys = [e["safe"] for e in h]
    ax.plot(x, ys, color=style.BLUE, lw=2.5, zorder=3)
    ax.plot(x, ys, "o", ms=20, color=style.BLUE, mec=style.SURFACE, mew=3, zorder=4)
    for xi, e, bb in zip(x, h, b):
        ax.text(xi, e["safe"] + 9, f"{e['safe']}", ha="center", va="bottom", fontsize=30, fontweight="bold")
        ax.text(xi, e["safe"] - 10, f"bound {bb:.2f} %", ha="center", va="top", fontsize=18, color=style.TEXT2)
    ax.set_xticks(x)
    ax.set_xticklabels([f"{e['label']}\n({e['ref']})" if not e["ref"].isdigit() else f"{e['label']}\n(run {e['ref']})"
                        for e in h], fontsize=20, color=style.TEXT)
    ax.set_xlim(-0.5, len(h) - 0.5)
    ax.set_ylim(840, 1030)
    ax.set_ylabel("safe landings of 1000 flights")
    ax.grid(axis="x", visible=False)
    save(fig, out, "02-relay-history")


def phases(d, out):
    ph = [("ascent_hover", "ASCENT / HOVER"), ("divert", "DIVERT"), ("descent", "DESCENT (hover mission)"),
          ("terminal_descent", "TERMINAL_DESCENT"), ("last_2s", "last 2 s before touchdown"), ("abort", "ABORT (abort mission)")]
    fig, ax = figure("Sensor faults by phase of onset: safe in every phase",
                     "3000 flights, one catalogue fault each on a drawn unit, onset phase drawn first; measurement management on",
                     f"weekly Monte Carlo run {RUN}, campaign-fdir_sensor_faults/results.json (stats.per_phase)",
                     rect=(0.25, 0.13, 0.47, 0.68))
    y = np.arange(len(ph))[::-1]
    for yi, (k, lab) in zip(y, ph):
        on, el = v(d, f"stage3.by_phase.{k}.on_target"), v(d, f"stage3.by_phase.{k}.safe_elsewhere")
        if on:
            ax.barh(yi, on, height=0.6, color=style.BLUE, edgecolor=style.SURFACE, linewidth=2)
        if el:
            ax.barh(yi, el, left=on, height=0.6, color=style.AQUA, edgecolor=style.SURFACE, linewidth=2)
        n, s, lb = v(d, f"stage3.by_phase.{k}.flights"), v(d, f"stage3.by_phase.{k}.safe"), v(d, f"stage3.by_phase.{k}.lower_bound_pct")
        ax.text(n + 8, yi, f"{s} / {n} safe", va="center", fontsize=21, color=style.TEXT)
        row_text(fig, ax, 0.82, yi, f"bound {lb:.2f} %", fontsize=19,
                 color=style.TEXT2, va="center")
        ax.text(-12, yi, lab, ha="right", va="center", fontsize=21, color=style.TEXT)
    ax.set_yticks([])
    ax.set_xlim(0, 600)
    ax.set_xlabel("flights")
    ax.grid(axis="y", visible=False)
    ax.legend(handles=[Line2D([], [], color=style.BLUE, lw=14, label="landed on target"),
                       Line2D([], [], color=style.AQUA, lw=14, label="landed safely elsewhere (the abort mission)")],
              loc="lower right", bbox_to_anchor=(1.0, 1.0), ncol=2, fontsize=18)
    fig.canvas.draw()
    save(fig, out, "03-sensor-faults-by-phase")


def latency(d, out):
    cases = ["S2", "S3", "S5", "S6", "S7", "S10", "S11", "S12", "S13", "S14", "L2", "C1"]
    cases.sort(key=lambda c: v(d, f"latency.{c}.median_s"))
    fig, ax = figure("Detection latency per catalogue case",
                     "Fault onset to isolation of the faulted unit (L2: to LEG_SENSOR_FAULT; C1: to the filter's monitor bit 0)",
                     f"run {RUN}, campaign-fdir_sensor_faults, _second_fault (S13, S14), _common_drift (C1): "
                     "results.json stats.latency; S9, S9c: README § Stage 3",
                     rect=(0.36, 0.13, 0.50, 0.68))
    rows = cases + ["S9", "S9c"]
    y = np.arange(len(rows))[::-1]
    for yi, c in zip(y, rows):
        if c in ("S9", "S9c"):
            t = v(d, f"latency.{c}.s")
            ax.plot([t], [yi], "o", ms=14, mfc="none", mec=style.BLUE, mew=2.5, zorder=4)
            lab, right = ("receiver 4 m off on the pad" if c == "S9" else "receiver 2.5 m off on the pad"), "per push"
        else:
            md, mx = v(d, f"latency.{c}.median_s"), v(d, f"latency.{c}.max_s")
            ax.plot([md, mx], [yi, yi], color=style.MUTED, lw=2.5, zorder=2)
            ax.plot([md], [yi], "o", ms=14, color=style.BLUE, mec=style.SURFACE, mew=2, zorder=4)
            ax.plot([mx], [yi], "D", ms=11, color=style.ORANGE, mec=style.SURFACE, mew=1.5, zorder=3)
            lab = v(d, f"latency.{c}.fault")
            right = f"{v(d, f'latency.{c}.detected')} / {v(d, f'latency.{c}.applied')}"
        row_text(fig, ax, 0.04, yi, c, fontsize=20, fontweight="bold",
                 color=style.TEXT, va="center")
        row_text(fig, ax, 0.085, yi, lab, fontsize=18, color=style.TEXT, va="center")
        row_text(fig, ax, 0.875, yi, right, fontsize=18, color=style.TEXT2,
                 va="center", family="DejaVu Sans Mono" if right != "per push" else None)
    fig.text(0.875, 0.835, "detected / flown", fontsize=16, color=style.TEXT2)
    ax.set_xscale("log")
    ax.set_xlim(0.01, 150)
    ax.xaxis.set_major_formatter(FuncFormatter(lambda x, _: f"{x:g}"))
    ax.xaxis.set_minor_formatter(NullFormatter())
    ax.set_ylim(-0.7, len(rows) - 0.3)
    ax.set_yticks([])
    ax.set_xlabel("time from onset (s, log scale)")
    ax.grid(axis="y", visible=False)
    ax.grid(axis="x", which="minor", color=style.GRID, lw=0.5, alpha=0.5)
    ax.xaxis.set_minor_locator(LogLocator(subs="all"))
    ax.legend(handles=[Line2D([], [], marker="o", ls="none", ms=14, color=style.BLUE, label="median"),
                       Line2D([], [], marker="D", ls="none", ms=11, color=style.ORANGE, label="maximum"),
                       Line2D([], [], marker="o", ls="none", ms=14, mfc="none", mec=style.BLUE, mew=2.5,
                              label="one flight per push (LAUNCH refused)")],
              loc="lower right", bbox_to_anchor=(1.0, 1.0), ncol=3, fontsize=17)
    fig.canvas.draw()
    save(fig, out, "04-detection-latency")


def voter(d, out):
    per = v(d, "voter.per_seed")
    seeds = [p["seed"] for p in per]
    fig, ax = figure("Voter overhead per 10 ms cycle, in real time",
                     "Precision landing, triplex against simplex of the same seed; added = triplex statistic − simplex statistic",
                     f"weekly Monte Carlo run {RUN}, voter-overhead/results.json and report.md (README § Stage 3, The voter's overhead)",
                     rect=(0.08, 0.15, 0.56, 0.64))
    x = np.array(seeds)
    ax.plot(x, [p["added_median_us"] for p in per], "o-", ms=13, color=style.BLUE, label="added, median")
    ax.plot(x, [p["added_p99_us"] for p in per], "s-", ms=12, color=style.AQUA, label="added, 99th percentile")
    ax.plot(x, [p["triplex_max_us"] for p in per], "D-", ms=11, color=style.ORANGE, label="worst triplex round trip")
    ax.axhline(v(d, "voter.frame_us"), color=style.GATE, lw=2, ls="--")
    ax.text(10.4, v(d, "voter.frame_us") * 0.82, "10 ms frame", fontsize=19, color=style.TEXT, ha="right", va="top")
    ax.set_yscale("log")
    ax.set_ylim(60, 16000)
    ax.yaxis.set_major_formatter(FuncFormatter(lambda y, _: f"{y:g}"))
    ax.yaxis.set_minor_formatter(NullFormatter())
    ax.set_xticks(seeds)
    ax.set_xlabel("seed")
    ax.set_ylabel("µs per cycle (log scale)")
    ax.legend(loc="center left", bbox_to_anchor=(0.0, 0.40), fontsize=18)
    note = ("Added per cycle: median {m} µs,\n99th percentile {p} µs.\n\n"
            "Worst round trip 3.72 ms (seed 10): every\nchannel's largest answer 3.59–3.64 ms while\n"
            "no replica's own cycle took over 1.05 ms:\na host delay on the runner's 4 CPUs,\nnot one late replica.\n\n"
            "fsw's worst cycle with measurement\nmanagement on: {g} µs.\n\n"
            "Stage 2, 18 CI precision runs: fsw's worst\ncycle 0.19–1.95 ms against the 10 ms budget.").format(
        m=v(d, "voter.added_median_us"), p=v(d, "voter.added_p99_us"), g=v(d, "fsw.worst_cycle_managed_us"))
    fig.text(0.675, 0.78, note, fontsize=19, color=style.TEXT, va="top", linespacing=1.35)
    save(fig, out, "05-voter-overhead")


def drift(d, out):
    pts = v(d, "drift.flights")
    fig = plt.figure(figsize=(style.W / 100, style.H / 100), dpi=100)
    fig.text(0.04, 0.93, "Common GNSS drift: caught by the filter's monitor", fontsize=38, fontweight="bold", va="center")
    fig.text(0.04, 0.875, "All three receivers drift together (case C1), 100 flights of a 60 s hover; no cross-comparison can see it",
             fontsize=22, color=style.TEXT2, va="center")
    tw = "drift.twin_ratios" in d["values"]
    fig.text(0.04, 0.03, f"Source: weekly Monte Carlo run {RUN}, campaign-fdir_common_drift/results.json"
             + ("; twin ratios: scripts/drift-twins.sh --jobs 4 (README § Stage 3, FDIR-10)" if tw else ""),
             fontsize=15, color=style.TEXT2, va="center")
    a1 = fig.add_axes([0.07, 0.14, 0.40, 0.62])
    det = [p for p in pts if p["detected"]]
    miss = [p for p in pts if not p["detected"]]
    lim, rate = v(d, "drift.fdir10_limit_s"), v(d, "drift.fdir10_rate_mps")
    late = [p for p in det if p["rate_mps"] >= rate and p["latency_s"] > lim]
    a1.plot([p["rate_mps"] for p in det], [p["latency_s"] for p in det], "o", ms=10, color=style.BLUE,
            mec=style.SURFACE, mew=1, label=f"monitor bit 0 set ({len(det)})")
    # The flights that landed before bit 0 was set have no detection time: a band above the
    # seconds scale, labelled, not a y value.
    band = (86, 100)
    a1.axhspan(*band, color=style.PANEL, zorder=0)
    a1.axhline(band[0], color=style.AXIS, lw=1.5)
    a1.text(0.103, (band[0] + band[1]) / 2, "not set before landing (no time)", ha="right", va="center",
            fontsize=16, color=style.TEXT2)
    a1.plot([p["rate_mps"] for p in miss], [(band[0] + band[1]) / 2] * len(miss), "x", ms=11, mew=2.5,
            color=style.ORANGE, label=f"landed before it was set ({len(miss)})")
    a1.axhline(lim, color=style.GATE, ls="--", lw=2)
    a1.axvline(rate, color=style.GATE, ls=":", lw=2)
    a1.text(0.102, lim + 1.5, "FDIR-10: 50 s at 0.05 m/s", ha="right", va="bottom", fontsize=17, color=style.TEXT)
    for k, p in enumerate(sorted(late, key=lambda p: p["latency_s"])):
        a1.annotate(f"{p['latency_s']:.1f} s at {p['rate_mps']:.3f} m/s", xy=(p["rate_mps"], p["latency_s"]),
                    xytext=(0.062, 58 + 8 * k),
                    fontsize=17, color=style.TEXT, arrowprops=dict(arrowstyle="-", color=style.TEXT2))
    a1.set_xlim(0.015, 0.105)
    a1.set_ylim(0, 100)
    a1.set_yticks(range(0, 81, 20))
    a1.set_xlabel("drift rate (m/s)")
    a1.set_ylabel("onset to monitor bit 0 (s)")
    a1.set_title("Detection time against drift rate", fontsize=24, pad=12)
    a1.legend(loc="upper right", bbox_to_anchor=(1.0, 0.86), fontsize=16)
    if tw:
        rr = v(d, "drift.twin_ratios")
        a2 = fig.add_axes([0.56, 0.14, 0.40, 0.62])
        a2.plot([r["rate_mps"] for r in rr], [r["pad"] for r in rr], "o", ms=9, mfc="none", mec=style.ORANGE, mew=1.8,
                label="landing error from the pad / drift")
        a2.plot([r["rate_mps"] for r in rr], [r["twin"] for r in rr], "o", ms=10, color=style.BLUE, mec=style.SURFACE,
                mew=1, label="error the drift caused (from the twin) / drift")
        a2.axhline(v(d, "drift.ratio_bound"), color=style.GATE, ls="--", lw=2)
        a2.text(0.103, 0.307, "FDIR-10 bound 0.3", ha="right", va="bottom", fontsize=17)
        a2.set_xlim(0.015, 0.105)
        a2.set_ylim(0, 0.6)
        a2.set_xlabel("drift rate (m/s)")
        a2.set_ylabel("landing error / drift since onset")
        a2.set_title("Landing error against the fault-free twin", fontsize=24, pad=12)
        a2.legend(loc="upper right", fontsize=16)
        a2.text(0.017, 0.02, f"twin ratio {v(d, 'drift.twin_ratio_min'):.3f}–{v(d, 'drift.twin_ratio_max'):.3f}; "
                f"from the pad up to {v(d, 'drift.pad_ratio_max'):.3f}", fontsize=16, color=style.TEXT2)
    save(fig, out, "06-common-drift")


def stage2(d, out):
    sc = v(d, "stage2.scenarios")
    fig, ax = figure("Stage 2: landing error by wind",
                     "Truth miss at touchdown, base centre to the TP-1 centre, after a 50 m divert; every flight passed",
                     "README § Stage 2, Landing accuracy (scripts/stage2-results.sh); bounds: tools/sil/precision_bounds.toml",
                     rect=(0.09, 0.16, 0.86, 0.62))
    x = np.arange(len(sc))
    for xi, s in zip(x, sc):
        ax.plot([xi, xi], [s["truth_median_m"], s["truth_max_m"]], color=style.MUTED, lw=3, zorder=2)
        ax.plot([xi], [s["truth_median_m"]], "o", ms=20, color=style.BLUE, mec=style.SURFACE, mew=2, zorder=4)
        ax.plot([xi], [s["truth_max_m"]], "D", ms=16, color=style.ORANGE, mec=style.SURFACE, mew=2, zorder=4)
        ax.plot([xi - 0.18, xi + 0.18], [s["bound_m"]] * 2, color=style.GATE, lw=3)
        ax.text(xi + 0.22, s["bound_m"], f"bound {s['bound_m']:.2f} m", va="center", fontsize=17, color=style.TEXT2)
        ax.text(xi + 0.12, s["truth_median_m"], f"{s['truth_median_m']:.2f} m", va="center", fontsize=20)
        ax.text(xi + 0.12, s["truth_max_m"], f"{s['truth_max_m']:.2f} m", va="center", fontsize=20)
    ax.set_xticks(x)
    ax.set_xticklabels([f"{s['scenario']}\nseeds {s['seeds']}: {s['passed']}/{s['of']} passed" for s in sc], fontsize=20,
                       color=style.TEXT)
    ax.set_xlim(-0.5, len(sc) - 0.3)
    ax.set_ylim(0, 0.5)
    ax.set_ylabel("truth miss (m)")
    ax.grid(axis="x", visible=False)
    ax.legend(handles=[Line2D([], [], marker="o", ls="none", ms=18, color=style.BLUE, label="median"),
                       Line2D([], [], marker="D", ls="none", ms=14, color=style.ORANGE, label="maximum"),
                       Line2D([], [], color=style.GATE, lw=3, label="CI regression bound")],
              loc="upper left", ncol=3, fontsize=18)
    save(fig, out, "07-stage2-landing-error")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    d = json.loads((a.out / "data.json").read_text(encoding="utf-8"))
    o = a.out / "charts"
    for f in (campaigns, relay, phases, latency, voter, drift, stage2):
        f(d, o)
    print(f"charts.py: {len(list(o.glob('*.svg')))} charts in {o.name}/", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
