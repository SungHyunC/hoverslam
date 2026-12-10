#!/usr/bin/env python3
"""The drawn stills: the architecture diagram, the title and closing cards and the
"what testing caught" card, 1920x1080 PNGs in <out>/stills/. Every word and number on them
comes from the README at main 8233d1c. The numbers are read from data.json, except the
architecture's link labels and the parts' own descriptions, which are the README's
Architecture section as written."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
import style  # noqa: E402


def rgb(h: str) -> tuple[int, int, int]:
    h = h.lstrip("#")
    return tuple(int(h[i:i + 2], 16) for i in (0, 2, 4))


def font(size: int, bold: bool = False, mono: bool = False) -> ImageFont.FreeTypeFont:
    path = (style.FONT_MONO_BOLD if bold else style.FONT_MONO) if mono else (style.FONT_BOLD if bold else style.FONT)
    return ImageFont.truetype(path, size)


def canvas() -> tuple[Image.Image, ImageDraw.ImageDraw]:
    im = Image.new("RGB", (style.W, style.H), rgb(style.SURFACE))
    return im, ImageDraw.Draw(im)


def fit(d, text, size, width, bold=False):
    while size > 14 and d.textlength(text, font=font(size, bold=bold)) > width:
        size -= 1
    return font(size, bold=bold)


def box(d, xy, title, lines, accent=style.BLUE, tag=None, body=24):
    x0, y0, x1, y1 = xy
    d.rounded_rectangle(xy, radius=14, fill=rgb(style.PANEL), outline=rgb(style.AXIS), width=2)
    d.rectangle((x0 + 2, y0 + 14, x0 + 9, y1 - 14), fill=rgb(accent))
    inner = x1 - x0 - 50
    d.text((x0 + 28, y0 + 20), title, font=fit(d, title, 32, inner, bold=True), fill=rgb(style.TEXT))
    y = y0 + 70
    if tag:
        d.text((x0 + 28, y), tag, font=font(22, bold=True), fill=rgb(accent))
        y += 38
    for ln in lines:
        d.text((x0 + 28, y), ln, font=fit(d, ln, body, inner), fill=rgb(style.TEXT2))
        y += body + 10


def arrow(d, p0, p1, label=None, dashed=False, color=style.TEXT2, label_dy=-34, width=3, head=True, label_dx=0):
    import math
    x0, y0 = p0
    x1, y1 = p1
    if dashed:
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) // 14))
        for i in range(0, n, 2):
            a, b = i / n, min((i + 1) / n, 1)
            d.line((x0 + (x1 - x0) * a, y0 + (y1 - y0) * a, x0 + (x1 - x0) * b, y0 + (y1 - y0) * b), fill=rgb(color), width=width)
    else:
        d.line((x0, y0, x1, y1), fill=rgb(color), width=width)
    ang = math.atan2(y1 - y0, x1 - x0)
    s = 16
    if head:
        d.polygon([(x1, y1), (x1 - s * math.cos(ang - 0.45), y1 - s * math.sin(ang - 0.45)),
                   (x1 - s * math.cos(ang + 0.45), y1 - s * math.sin(ang + 0.45))], fill=rgb(color))
    if label:
        f = font(20)
        tw = d.textlength(label, font=f)
        d.text(((x0 + x1) / 2 - tw / 2 + label_dx, (y0 + y1) / 2 + label_dy), label, font=f, fill=rgb(style.TEXT))


def header(d, title, sub=None):
    d.text((80, 58), title, font=font(52, bold=True), fill=rgb(style.TEXT))
    if sub:
        d.text((80, 128), sub, font=font(28), fill=rgb(style.TEXT2))


def architecture(data) -> Image.Image:
    v = lambda k: data["values"][k]["value"]  # noqa: E731
    frames = v("nav.crosscheck_frames")
    sim_khz, fsw_hz, states = v("arch.sim_rate_hz") // 1000, v("arch.fsw_rate_hz"), v("nav.states")
    im, d = canvas()
    header(d, "Five parts in one lockstep loop",
           "Every packet is a CCSDS packet over UDP, defined once for C++ and Rust")
    top, bot = 330, 610
    # TruthState along the top: hs-sim -> hs-ground (simulation only)
    arrow(d, (250, top), (250, 262), None, dashed=True, width=2, head=False)
    arrow(d, (250, 262), (1735, 262), None, dashed=True, width=2, head=False)
    arrow(d, (1735, 262), (1735, top - 2), None, dashed=True, width=2)
    t = "TruthState (simulation only), for the ground station's error views"
    d.text((560, 226), t, font=font(20), fill=rgb(style.TEXT2))
    box(d, (80, top, 440, bot), "hs-sim", [f"6-DoF physics at {sim_khz} kHz", "sensors, actuators, wind", "the clock master"],
        accent=style.AQUA, tag="Rust")
    box(d, (680, top + 20, 960, bot - 20), "hs-voter", ["votes 3 replicas", "bit for bit", "triplex only"],
        accent=style.ORANGE, tag="Rust")
    for off in (40, 20):
        d.rounded_rectangle((1060 + off, top + off, 1400 + off, bot + off), radius=14, fill=rgb("#1a1e24"),
                            outline=rgb(style.AXIS), width=2)
    box(d, (1060, top, 1400, bot), "hs-fsw", [f"GNC at {fsw_hz} Hz", "modes, abort, FDIR", "no allocation in flight",
                                             "3 replicas in triplex"], accent=style.BLUE, tag="C++20")
    box(d, (1610, top, 1860, bot - 60), "hs-ground", ["record, replay,", "uplink"], accent=style.AQUA, tag="Rust")
    box(d, (1610, 760, 1860, 900), "dashboard", [], accent=style.AQUA, tag="TypeScript")
    arrow(d, (1735, bot - 60), (1735, 758), "WebSocket", label_dy=-12, label_dx=70)
    # main loop arrows
    arrow(d, (440, 420), (678, 420), f"SensorFrame {fsw_hz} Hz")
    arrow(d, (678, 520), (440, 520), "ActuatorCommand", label_dy=10)
    arrow(d, (960, 420), (1058, 420))
    arrow(d, (1058, 520), (960, 520))
    arrow(d, (1440, 400), (1608, 400), "telemetry")
    arrow(d, (1608, 480), (1440, 480), "commands", label_dy=10)
    # navigation callout
    d.line((1230, bot + 40, 1230, 720), fill=rgb(style.BLUE), width=3)
    d.rounded_rectangle((680, 720, 1500, 880), radius=14, fill=rgb(style.PANEL), outline=rgb(style.BLUE), width=2)
    d.text((710, 742), f"Navigation: a {states}-state EKF", font=font(32, bold=True), fill=rgb(style.TEXT))
    d.text((710, 794), "in C++ (the one that flies), Rust and Python;", font=font(24), fill=rgb(style.TEXT2))
    d.text((710, 830), f"bit-identical on {frames:,} recorded frames", font=font(24), fill=rgb(style.TEXT2))
    d.text((80, 990), "Simplex: hs-sim talks to one hs-fsw directly. Triplex: hs-voter sits between them and runs three.",
           font=font(22), fill=rgb(style.TEXT2))
    return im


def title_card() -> Image.Image:
    im, d = canvas()
    d.text((140, 330), "hoverslam", font=font(150, bold=True), fill=rgb(style.TEXT))
    d.text((146, 520), "Propulsive-landing flight software,", font=font(54), fill=rgb(style.TEXT))
    d.text((146, 592), "tested in software-in-the-loop simulation", font=font(54), fill=rgb(style.TEXT))
    d.rectangle((146, 700, 446, 706), fill=rgb(style.ORANGE))
    d.text((146, 740), "C++20 · Rust · TypeScript · Python", font=font(34), fill=rgb(style.TEXT2))
    return im


def close_card() -> Image.Image:
    im, d = canvas()
    d.text((140, 250), "hoverslam", font=font(110, bold=True), fill=rgb(style.TEXT))
    d.text((146, 400), style.REPO_URL, font=font(56, mono=True), fill=rgb(style.BLUE))
    rows = [("flight software", "C++20, 100 Hz, no allocation in flight"),
            ("simulator", "Rust, 6-DoF at 1 kHz, the lockstep clock master"),
            ("navigation", "19-state EKF, bit-identical in C++, Rust, Python"),
            ("voter", "Rust, three fsw replicas voted bit for bit"),
            ("ground station", "Rust with a TypeScript dashboard")]
    y = 540
    for k, v in rows:
        d.text((146, y), k, font=font(32, bold=True), fill=rgb(style.TEXT))
        d.text((520, y), v, font=font(32), fill=rgb(style.TEXT2))
        y += 58
    return im


def caught(data) -> list[tuple[str, list[str]]]:
    """The README's "What testing caught" items, their numbers from data.json."""
    v = lambda k: data["values"][k]["value"]  # noqa: E731
    late = " and ".join(f"{x}" for x in v("caught.fdir10_late_s"))
    hover = v("caught.lower_height_hover")
    lo, hi = v("caught.lower_height_impact_mps")
    n = v("caught.lower_height_cases")
    return [
        (f"FDIR-10's {v('drift.fdir10_limit_s')} s, at its edge",
         [f"A {v('caught.fdir10_study_seeds')}-seed study gave about {v('caught.fdir10_margin_s')} s of margin.",
          f"{v('caught.fdir10_dispersed_flights')} dispersed flights found two past it:",
          f"{late} s, all safe (#42)."]),
        ("An unbounded lower-height rule",
         [f"One height fault on a legal {hover['height_m']} m, {hover['duration_s']} s hover",
          f"ran out of propellant: {lo}-{hi} m/s impacts.",
          f"{v('caught.lower_height_before_fail')} of {n} failed before the bound; {n} land now."]),
        ("A stale bit-flip target",
         ["A new field moved the flip onto a word", "rewritten every cycle: a test that passed",
          "while testing nothing. Flips now name fields."]),
        ("Events lost on long flights",
         ["The harness checked CRCs in Python, bit",
          f"by bit; on CI's {v('caught.socket_buffer_kb')} KB buffer it fell behind",
          f"after about {v('caught.events_lost_after_s')} s. The {v('caught.local_socket_buffer_mb')} MB local buffer hid it."]),
    ]


def caught_card(data, highlight: int | None = None) -> Image.Image:
    im, d = canvas()
    header(d, "What testing caught", "From the README's stage-3 list")
    for i, (t, lines) in enumerate(caught(data)):
        x0 = 80 + (i % 2) * 900
        y0 = 230 + (i // 2) * 330
        on = highlight is None or highlight == i
        d.rounded_rectangle((x0, y0, x0 + 860, y0 + 290), radius=16, fill=rgb(style.PANEL),
                            outline=rgb(style.ORANGE if (highlight == i) else style.AXIS), width=4 if highlight == i else 2)
        d.text((x0 + 36, y0 + 30), t, font=font(38, bold=True), fill=rgb(style.TEXT if on else style.MUTED))
        y = y0 + 104
        for ln in lines:
            d.text((x0 + 36, y), ln, font=font(29), fill=rgb(style.TEXT2 if on else style.MUTED))
            y += 46
    return im


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    data = json.loads((a.out / "data.json").read_text(encoding="utf-8"))
    o = a.out / "stills"
    o.mkdir(parents=True, exist_ok=True)
    architecture(data).save(o / "architecture.png", optimize=True)
    title_card().save(o / "title.png", optimize=True)
    close_card().save(o / "close.png", optimize=True)
    caught_card(data).save(o / "what-testing-caught.png", optimize=True)
    print("stills.py: architecture, title, close, what-testing-caught", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
