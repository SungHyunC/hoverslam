#!/usr/bin/env python3
"""Renders SIL flights from the simulator's truth (truth.csv) and fsw's events (events.csv),
plus the ground station's telemetry export for the fault views, into 1920x1080 clips.

Three renders, each a function of the files it reads and nothing else:

  render-crosswind  stage 2: LP-1 to TP-1 in a 6 m/s crosswind (sil-precision, seed 1)
  render-s7         catalogue case S7: receiver B ramps away in DIVERT; the sensor-health
                    timeline from the ground station's sensor_health.csv
  render-x1         triplex X1: replica B crashes in DIVERT; the triplex truth drawn over the
                    simplex flight of the same seed, and the voter's channel states

Layout: a side elevation along the LP-1 to TP-1 line (the divert), a top-down map with the
pads, the track and the wind, and a strip of time plots with a cursor. The flight is shown
sped up by SPEED, which the frame says.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import style  # noqa: E402

style.apply()
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, FancyArrowPatch, Polygon, Rectangle  # noqa: E402

MODES = ["BOOT", "IDLE", "ARMED", "ASCENT", "HOVER", "DESCENT", "LANDED", "ABORT", "DIVERT", "TERMINAL_DESCENT"]
MODE_SHORT = {"TERMINAL_DESCENT": "TERMINAL", "ASCENT": "ASCENT", "HOVER": "HOVER", "DIVERT": "DIVERT",
              "LANDED": "LANDED", "ARMED": "ARMED", "IDLE": "IDLE", "DESCENT": "DESCENT", "ABORT": "ABORT"}
PADS = {"LP-1": (0.0, 0.0), "TP-1": (40.0, 30.0)}  # config/site.toml
ZONE_R = 3.0
U = np.array([0.8, 0.6])  # along the LP-1 -> TP-1 line
C = np.array([-0.6, 0.8])  # across it, to the left
SPEED = 2.0  # flight seconds per video second


def ffmpeg_exe() -> str:
    import ffpin  # media/ffpin.py: the pinned build only
    return ffpin.exe()


def load_truth(path: Path, step: int = 10) -> dict[str, np.ndarray]:
    """Every `step`-th row of truth.csv (10 = 100 Hz), as float arrays by column."""
    with open(path, newline="") as f:
        r = csv.reader(f)
        head = next(r)
        rows = [row for i, row in enumerate(r) if i % step == 0]
    a = np.array(rows, dtype=float)
    return {h: a[:, i] for i, h in enumerate(head)}


def load_events(path: Path) -> list[dict[str, str]]:
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def mode_spans(t: np.ndarray, mode: np.ndarray) -> list[tuple[float, float, str]]:
    spans, start = [], 0
    for i in range(1, len(mode) + 1):
        if i == len(mode) or mode[i] != mode[start]:
            spans.append((t[start], t[min(i, len(t) - 1)], MODES[int(mode[start])]))
            start = i
    return spans


def body_axis(qw, qx, qy, qz) -> np.ndarray:
    """The body z axis in the world frame (ENU), from the body-to-world quaternion."""
    return np.array([2 * (qx * qz + qw * qy), 2 * (qy * qz - qw * qx), 1 - 2 * (qx * qx + qy * qy)])


class Scene:
    """The figure and its artists; `frame(t)` moves them to flight time t."""

    def __init__(self, truth, title: str, subtitle: str, strip: str, extra=None, ghost=None):
        self.tr, self.extra, self.ghost = truth, extra or {}, ghost
        t = truth["met_s"]
        self.t = t
        along = truth["pos_x_m"] * U[0] + truth["pos_y_m"] * U[1]
        self.along = along
        self.h = truth["altitude_m"]
        self.speed = np.sqrt(truth["vel_x_mps"] ** 2 + truth["vel_y_mps"] ** 2 + truth["vel_z_mps"] ** 2)
        self.fig = plt.figure(figsize=(style.W / 100, style.H / 100), dpi=100)
        f = self.fig
        f.text(0.022, 0.952, title, fontsize=30, fontweight="bold", color=style.TEXT, va="center")
        f.text(0.022, 0.912, subtitle, fontsize=19, color=style.TEXT2, va="center")
        self.t_text = f.text(0.978, 0.952, "", fontsize=28, color=style.TEXT, va="center", ha="right",
                             family="DejaVu Sans Mono")
        f.text(0.978, 0.912, f"shown at {SPEED:g}× real time  ·  simulator truth", fontsize=19,
               color=style.TEXT2, va="center", ha="right")
        self.mode_text = f.text(0.978, 0.865, "", fontsize=24, color=style.SURFACE, va="center", ha="right",
                                fontweight="bold",
                                bbox=dict(boxstyle="round,pad=0.35", fc=style.BLUE, ec="none"))

        # Side elevation along the divert.
        ax = f.add_axes([0.05, 0.40, 0.595, 0.43])
        self.ax = ax
        ax.set_xlim(-8, 58)
        ax.set_ylim(-2.0, 38.0)
        # px per metre on each axis: the vehicle is drawn in screen space so its tilt is true
        # while the path may be scaled differently in x and y (both axes are labelled).
        self.sx = 0.595 * style.W / 66.0
        self.sy = 0.43 * style.H / 40.0
        ax.set_xlabel("distance along LP-1 → TP-1 (m)", fontsize=19, labelpad=4)
        ax.set_ylabel("height (m)", fontsize=19)
        ax.grid(True, alpha=0.6)
        ax.add_patch(Rectangle((-20, -5), 100, 5, fc="#232830", ec="none", zorder=1))
        ax.text(0.012, 0.975, "height and distance to different scales · vehicle drawn 2× size",
                transform=ax.transAxes, ha="left", va="top", fontsize=13, color=style.TEXT2)
        ax.axhline(0, color=style.AXIS, lw=1.5, zorder=2)
        for name, (x, y) in PADS.items():
            a = x * U[0] + y * U[1]
            ax.add_patch(Rectangle((a - ZONE_R, -0.35), 2 * ZONE_R, 0.35, fc="#3a414c", ec=style.MUTED, lw=1, zorder=3))
            ax.text(a, -1.3, name, ha="center", va="center", fontsize=17, color=style.TEXT, fontweight="bold", zorder=4)
        if ghost is not None:
            g_al = ghost["pos_x_m"] * U[0] + ghost["pos_y_m"] * U[1]
            ax.plot(g_al, ghost["altitude_m"], color=style.ORANGE, lw=7, alpha=0.55, zorder=4,
                    solid_capstyle="round", label="fault-free flight, same seed (simplex)")
        (self.trail,) = ax.plot([], [], color=style.BLUE, lw=2.5, zorder=5)
        self.body = Polygon(np.zeros((4, 2)), closed=True, fc="#dfe3e8", ec="#8a929c", lw=1.2, zorder=8)
        self.legs = [ax.plot([], [], color="#b8bfc8", lw=2.2, zorder=7, solid_capstyle="round")[0] for _ in range(2)]
        self.plume = Polygon(np.zeros((3, 2)), closed=True, fc=style.ORANGE, ec="none", alpha=0.9, zorder=6)
        self.plume_core = Polygon(np.zeros((3, 2)), closed=True, fc="#ffd9a8", ec="none", alpha=0.95, zorder=6)
        for p in (self.body, self.plume, self.plume_core):
            ax.add_patch(p)
        self.readout = ax.text(0.30, 0.07, "", transform=ax.transAxes, va="bottom", ha="left", fontsize=17,
                               family="DejaVu Sans Mono", color=style.TEXT,
                               bbox=dict(boxstyle="round,pad=0.5", fc=style.PANEL, ec=style.GRID))
        if ghost is not None:
            ax.legend(loc="upper left", bbox_to_anchor=(0.0, 0.93), fontsize=15)

        # Top-down map.
        m = f.add_axes([0.685, 0.40, 0.295, 0.43])
        self.map = m
        m.set_aspect("equal")
        m.set_xlim(-12, 52)
        m.set_ylim(-12, 42)
        m.set_xlabel("east (m)", fontsize=17, labelpad=2)
        m.set_ylabel("north (m)", fontsize=17, labelpad=2)
        m.tick_params(labelsize=15)
        m.set_title("from above", fontsize=20, pad=8)
        for name, (x, y) in PADS.items():
            m.add_patch(Circle((x, y), ZONE_R, fc="#2d333c", ec=style.MUTED, lw=1.2, zorder=2))
            m.text(x, y - ZONE_R - 2.4, name, ha="center", va="top", fontsize=15, color=style.TEXT, fontweight="bold")
        if ghost is not None:
            m.plot(ghost["pos_x_m"], ghost["pos_y_m"], color=style.ORANGE, lw=7, alpha=0.55, zorder=3)
        (self.mtrail,) = m.plot([], [], color=style.BLUE, lw=2.2, zorder=4)
        (self.mdot,) = m.plot([], [], "o", ms=10, color=style.TEXT, mec=style.SURFACE, mew=2, zorder=5)
        w = np.array([truth["wind_x_mps"].mean(), truth["wind_y_mps"].mean()])
        ws = float(np.hypot(*w))
        if ws > 0.5:
            d = w / ws
            start = np.array([-4.0, 34.0]) - d * 5
            m.add_patch(FancyArrowPatch(tuple(start), tuple(start + d * 10), arrowstyle="-|>", mutation_scale=28,
                                        color=style.AQUA, lw=3.5, zorder=6))
            m.text(start[0] + d[0] * 5 + 1.5, start[1] + d[1] * 5 + 3.5, f"mean wind {ws:.1f} m/s",
                   fontsize=15, color=style.TEXT, zorder=6)
        m.text(48, 38, "N↑", fontsize=15, color=style.TEXT2, ha="center")

        # Time strip.
        self.strip_axes = []
        t_end = t[-1]
        if strip == "telemetry":
            panels = [("height (m)", self.h, style.BLUE), ("speed (m/s)", self.speed, style.BLUE)]
        else:
            panels = [("height (m)", self.h, style.BLUE)]
        top, bottom = 0.305, 0.135
        gap = 0.03
        if strip == "telemetry":
            hs_ = [(top - bottom - gap) / 2] * 2
        else:
            hs_ = [0.045, top - bottom - gap - 0.045]
        y0 = top
        self.cursors = []
        for (label, series, col), hgt in zip(panels, hs_):
            y0 -= hgt
            a = f.add_axes([0.075, y0, 0.905, hgt])
            a.plot(t, series, color=col, lw=2)
            a.set_xlim(0, t_end)
            # The panel's name inside its top-left corner: rotated labels on these short panels
            # are taller than the panels and run into each other.
            a.text(0.004, 0.93, label, transform=a.transAxes, ha="left", va="top", fontsize=14,
                   color=style.TEXT2)
            if hgt < 0.06:
                a.set_yticks([0, 30])
            a.tick_params(labelsize=14, labelbottom=False)
            self.cursors.append(a.axvline(0, color=style.TEXT, lw=1.5))
            self.strip_axes.append(a)
            y0 -= gap
        hgt = hs_[-1]
        y0 -= hgt
        if strip == "sensors":
            a = f.add_axes([0.075, y0, 0.905, hgt])
            self._sensor_panel(a, t_end)
            self.cursors.append(a.axvline(0, color=style.TEXT, lw=1.5))
            self.strip_axes.append(a)
        elif strip == "voter":
            a = f.add_axes([0.075, y0, 0.905, hgt])
            self._voter_panel(a, t_end)
            self.cursors.append(a.axvline(0, color=style.TEXT, lw=1.5))
            self.strip_axes.append(a)
        for a in self.strip_axes:
            a.tick_params(labelbottom=False)
            if a.get_ylabel():
                a.yaxis.set_label_coords(-0.035, 0.5)
        # The mode band along the bottom of the last panel's time axis.
        mb = f.add_axes([0.075, 0.075, 0.905, 0.04])
        mb.set_xlim(0, t_end)
        mb.set_ylim(0, 1)
        mb.set_yticks([])
        mb.grid(False)
        for sp in mb.spines.values():
            sp.set_visible(False)
        mb.tick_params(labelsize=14, length=0)
        mb.set_xlabel("mission elapsed time (s)", fontsize=15, labelpad=2)
        for (s, e, name) in mode_spans(t, truth["mode"]):
            if name in ("BOOT",):
                continue
            mb.add_patch(Rectangle((s, 0.05), e - s, 0.9, fc=style.PANEL, ec=style.SURFACE, lw=2))
            if e - s > 1.6:
                mb.text((s + e) / 2, 0.5, MODE_SHORT.get(name, name), ha="center", va="center", fontsize=13,
                        color=style.TEXT2)
        self.mb_cursor = mb.axvline(0, color=style.TEXT, lw=1.5)
        self.f_source = f.text(0.978, 0.006, extra.get("source", "") if extra else "", fontsize=12,
                               color=style.TEXT2, ha="right", va="bottom")

    def _sensor_panel(self, a, t_end):
        sh = self.extra["sensor_health"]  # {unit: (t, stat)}, statistic / threshold
        cols = {"A": style.AQUA, "B": style.ORANGE, "C": style.BLUE}
        faulted = self.extra.get("faulted", "B")
        lines = {}
        # The faulted receiver last, so it is drawn over the two it is compared with.
        for unit in sorted(sh, key=lambda u: u == faulted):
            tt, ss = sh[unit]
            lines[unit], = a.plot(tt, np.minimum(ss, 2.4), color=cols[unit], lw=2.6 if unit == faulted else 1.8,
                                  label=f"receiver {unit}")
        a.axhline(1.0, color=style.GATE, lw=1.5, ls="--")
        a.text(0.4, 1.08, "isolation threshold", fontsize=13, color=style.TEXT2, va="bottom")
        a.set_xlim(0, t_end)
        a.set_ylim(0, 2.5)
        a.text(0.995, 0.96, "GNSS statistic ÷ threshold, clipped at 2.4× · lines end at isolation",
               transform=a.transAxes, ha="right", va="top", fontsize=13, color=style.TEXT2)
        a.tick_params(labelsize=14)
        a.legend([lines[u] for u in sorted(lines)], [f"receiver {u}" for u in sorted(lines)],
                 loc="upper left", ncol=3, fontsize=13, bbox_to_anchor=(0.0, 1.02))
        on, iso = self.extra["onset"], self.extra["isolated"]
        a.axvline(on, color=style.TEXT2, lw=1.2, ls=":")
        a.axvline(iso, color=style.TEXT2, lw=1.2, ls=":")
        a.annotate("", xy=(iso, 2.05), xytext=(on, 2.05),
                   arrowprops=dict(arrowstyle="<->", color=style.TEXT, lw=1.5))
        a.text((on + iso) / 2, 2.15, f"isolated {iso - on:.2f} s after onset", ha="center", va="bottom",
               fontsize=14, color=style.TEXT)

    def _voter_panel(self, a, t_end):
        ch = self.extra["channels"]  # {channel: [(t0, t1, state)]}
        a.set_xlim(0, t_end)
        a.set_ylim(-0.6, 2.6)
        a.set_yticks([2, 1, 0])
        a.set_yticklabels(["replica A", "replica B", "replica C"])
        a.tick_params(labelsize=14)
        a.grid(False)
        for i, c in enumerate("ABC"):
            y = 2 - i
            for (s, e, state) in ch[c]:
                live = state == "LIVE"
                a.add_patch(Rectangle((s, y - 0.32), e - s, 0.64, fc=style.BLUE if live else style.PANEL,
                                      ec=style.ORANGE if not live else "none", lw=2, hatch=None if live else "//"))
                if e - s > 3:
                    a.text((s + e) / 2, y, state, ha="center", va="center", fontsize=13,
                           color=style.SURFACE if live else style.TEXT, fontweight="bold")
        a.set_ylabel("")

    def frame(self, t: float) -> np.ndarray:
        tr = self.tr
        i = int(np.clip(np.searchsorted(self.t, t), 0, len(self.t) - 1))
        a_now, h_now = self.along[i], self.h[i]
        self.trail.set_data(self.along[: i + 1], self.h[: i + 1])
        self.mtrail.set_data(tr["pos_x_m"][: i + 1], tr["pos_y_m"][: i + 1])
        self.mdot.set_data([tr["pos_x_m"][i]], [tr["pos_y_m"][i]])
        ax3 = body_axis(tr["q_w"][i], tr["q_x"][i], tr["q_y"][i], tr["q_z"][i])
        b = np.array([ax3[0] * U[0] + ax3[1] * U[1], ax3[2]])
        b /= np.linalg.norm(b)
        n = np.array([b[1], -b[0]])
        sx, sy = self.sx, self.sy
        base = np.array([a_now, h_now])
        # Shapes in pixels (2x the vehicle's size: body 1.2 m x 5 m above legs of 1.3 m), turned by
        # the true tilt, then mapped to data units.
        px = 2.0 * min(sx, sy)
        to_d = lambda v: base + np.array([v[0] / sx, v[1] / sy])  # noqa: E731
        Lb, R, legh = 5.0 * px, 0.6 * px, 1.3 * px
        foot = b * legh
        self.body.set_xy([to_d(foot + n * R), to_d(foot + n * R + b * Lb), to_d(foot + b * (Lb + 0.9 * px)),
                          to_d(foot - n * R + b * Lb), to_d(foot - n * R)])
        for k, sgn in enumerate((1, -1)):
            p0, p1 = to_d(foot + sgn * n * R * 0.8 + b * 1.0 * px), to_d(sgn * n * 2.0 * px)
            self.legs[k].set_data([p0[0], p1[0]], [p0[1], p1[1]])
        thrust = tr["thrust_n"][i]
        flick = 1.0 + 0.08 * math.sin(t * 47.0) + 0.05 * math.sin(t * 91.0)  # cosmetic (media/README)
        plen = 4.5 * px * thrust / 20000.0 * flick
        nz = foot + b * 0.1 * px
        if thrust > 50:
            self.plume.set_xy([to_d(nz + n * 0.45 * px), to_d(nz - n * 0.45 * px), to_d(nz - b * plen)])
            self.plume_core.set_xy([to_d(nz + n * 0.25 * px), to_d(nz - n * 0.25 * px), to_d(nz - b * plen * 0.5)])
            self.plume.set_visible(True)
            self.plume_core.set_visible(True)
        else:
            self.plume.set_visible(False)
            self.plume_core.set_visible(False)
        mode = MODES[int(tr["mode"][i])]
        tilt = math.degrees(tr["tilt_rad"][i])
        hs = math.hypot(tr["vel_x_mps"][i], tr["vel_y_mps"][i])
        self.readout.set_text(f"height   {h_now:6.2f} m\n"
                              f"v down   {-tr['vel_z_mps'][i]:6.2f} m/s\n"
                              f"v horiz  {hs:6.2f} m/s\n"
                              f"thrust   {thrust / 1000:6.2f} kN\n"
                              f"tilt     {tilt:6.2f} deg\n"
                              f"mass     {tr['mass_kg'][i]:6.1f} kg")
        self.t_text.set_text(f"T+{max(t, 0):5.1f} s")
        self.mode_text.set_text(f" {MODE_SHORT.get(mode, mode)} ")
        for c in self.cursors:
            c.set_xdata([t, t])
        self.mb_cursor.set_xdata([t, t])
        self.fig.canvas.draw()
        buf = np.asarray(self.fig.canvas.buffer_rgba())
        return buf[:, :, :3]


def sensor_health(path: Path) -> dict[str, tuple[np.ndarray, np.ndarray]]:
    """GNSS receivers' test statistic over its threshold, from hs-ground's sensor_health.csv."""
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    out = {}
    for u in "ABC":
        t = np.array([float(r["met_s"]) for r in rows])
        s = np.array([float(r[f"gnss_{u.lower()}_stat"]) if r[f"gnss_{u.lower()}_health"] in ("OK", "SUSPECT") else np.nan
                      for r in rows])
        out[u] = (t, s)
    return out


def encode(scene: Scene, t0: float, t1: float, out: Path, crf: int = 22) -> dict:
    """Frames from flight time t0 to t1 at SPEED x, H.264 yuv420p 30 fps."""
    n = int(round((t1 - t0) / SPEED * style.FPS))
    out.parent.mkdir(parents=True, exist_ok=True)
    cmd = [ffmpeg_exe(), "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
           "-s", f"{style.W}x{style.H}", "-r", str(style.FPS), "-i", "-",
           "-c:v", "libx264", "-preset", "medium", "-crf", str(crf), "-pix_fmt", "yuv420p",
           "-movflags", "+faststart", "-map_metadata", "-1", "-fflags", "+bitexact", "-flags:v", "+bitexact", str(out)]
    p = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    for k in range(n):
        p.stdin.write(scene.frame(t0 + k * SPEED / style.FPS).tobytes())
    p.stdin.close()
    if p.wait() != 0:
        raise RuntimeError(f"ffmpeg failed for {out}")
    return {"frames": n, "seconds": n / style.FPS, "flight_s": [t0, t1], "speed": SPEED}


def still(scene: Scene, t: float, out: Path) -> None:
    from PIL import Image
    out.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(scene.frame(t)).save(out, optimize=True)


def first_event(events, **kw) -> dict | None:
    for e in events:
        if all(e.get(k) == v for k, v in kw.items()):
            return e
    return None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--work", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True, help="media/out")
    ap.add_argument("--only", default="")
    a = ap.parse_args()
    fl = a.work / "flights"
    only = set(filter(None, a.only.split(",")))
    meta = {}

    if not only or "crosswind" in only:
        d = fl / "crosswind/seed-0001"
        tr = load_truth(d / "sim/truth.csv")
        s = json.loads((d / "sim/summary.json").read_text())
        miss = s["landing"]["miss_distance_m"]
        sc = Scene(tr, "Precision landing in a 6 m/s crosswind",
                   "sil-precision · precision_crosswind · seed 1 · one SIL flight: C++ fsw against the Rust simulator",
                   "telemetry", extra={"source": "source: truth.csv and events.csv of scripts/sil.sh --scenario "
                                       "sim/scenarios/precision_crosswind.toml --seeds 1 (hoverslam main 8233d1c)"})
        t_end = s["touchdowns"][0]["met_s"] + 1.5
        meta["render-crosswind"] = encode(sc, 1.0, t_end, a.out / "clips/render-crosswind.mp4")
        meta["render-crosswind"]["truth_miss_m"] = miss
        still(sc, 20.0, a.out / "stills/render-crosswind-divert.png")
        still(sc, s["touchdowns"][0]["met_s"] + 1.0, a.out / "stills/render-crosswind-landed.png")
        plt.close(sc.fig)

    if not only or "s7" in only:
        d = fl / "s7/S7"
        tr = load_truth(d / "sim/truth.csv")
        s = json.loads((d / "sim/summary.json").read_text())
        res = json.loads((fl / "s7/results.json").read_text())
        flight = next(f for f in res if f["case"] == "S7")
        onset = flight["onset_met_s"]
        iso = flight_isolation(flight)
        sh = sensor_health(fl / "rt-s7/export/sensor_health.csv")
        sc = Scene(tr, "A sensor unit fails in flight: receiver B drifts away",
                   "catalogue case S7 · seed 1 · three GNSS receivers, measurement management on",
                   "sensors", extra={"sensor_health": sh, "onset": onset, "isolated": iso,
                                     "source": "source: truth.csv of scripts/sil-fdir.sh --cases S7; test statistic from "
                                     "hs-ground export-csv sensor_health.csv of the same flight in real time"})
        t_end = s["touchdowns"][0]["met_s"] + 1.5
        meta["render-s7"] = encode(sc, 12.0, t_end, a.out / "clips/render-s7.mp4")
        meta["render-s7"].update(onset_met_s=onset, isolated_met_s=iso)
        still(sc, iso + 1.0, a.out / "stills/render-s7-isolated.png")
        plt.close(sc.fig)

    if not only or "x1" in only:
        tri = fl / "triplex"
        tr = load_truth(tri / "X1/sim/truth.csv")
        ghost = load_truth(tri / "simplex-seed-1/sim/truth.csv")
        same = hashlib.sha256((tri / "X1/sim/truth.csv").read_bytes()).hexdigest() == \
            hashlib.sha256((tri / "simplex-seed-1/sim/truth.csv").read_bytes()).hexdigest()
        ch = voter_channels(fl / "rt-x1/export/voter.csv", tr["met_s"][-1])
        s = json.loads((tri / "X1/sim/summary.json").read_text())
        sc = Scene(tr, "A replica fails: fsw B crashes in DIVERT",
                   "triplex X1 · precision_landing · seed 1 · three fsw replicas voted by hs-voter",
                   "voter", extra={"channels": ch, "source": "source: truth.csv of scripts/sil-triplex.sh --seeds 1 --cases X1 "
                                   "(X1 and simplex seed 1); channel states from hs-ground export-csv voter.csv"},
                   ghost=ghost)
        t_end = s["touchdowns"][0]["met_s"] + 1.5
        meta["render-x1"] = encode(sc, 12.0, t_end, a.out / "clips/render-x1.mp4")
        meta["render-x1"]["truth_identical"] = same
        still(sc, 22.0, a.out / "stills/render-x1-overlay.png")
        plt.close(sc.fig)

    for name, m in meta.items():  # one file per render: the renders run in parallel
        (a.work / f"{name}.json").write_text(json.dumps(m, indent=2) + "\n")
    print(json.dumps(meta, indent=2), file=sys.stderr)
    return 0


def flight_isolation(flight: dict) -> float:
    """MET of the first isolation of the faulted unit (sil_fdir results.json)."""
    isos = flight.get("isolations") or []
    if not isos:
        raise RuntimeError("S7 flight has no isolation")
    return min(float(i["met_s"]) for i in isos)


def voter_channels(path: Path, t_end: float) -> dict[str, list[tuple[float, float, str]]]:
    """Each channel's state over time from hs-ground's voter.csv (VoterStatus)."""
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    out = {}
    for c in "ABC":
        col, fcol = f"{c.lower()}_state", f"{c.lower()}_fault"
        spans, cur, start = [], None, 0.0
        for r in rows:
            st, t = r[col], float(r["met_s"])
            if r[fcol] not in ("", "NONE"):
                st = f"{st}: {r[fcol]}"
            if st != cur:
                if cur is not None:
                    spans.append((start, t, cur))
                cur, start = st, t
        spans.append((start, t_end, cur))
        out[c] = spans
    return out


if __name__ == "__main__":
    sys.exit(main())
