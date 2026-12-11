#!/usr/bin/env python3
"""Composes the hero clip, the stills and the contact sheet from the rendered 3D pictures, in the
look of media/render.py's frames (1920 x 1080, background #16191e, DejaVu Sans, a title and
subtitle at the top, a source line at the bottom right), with a HUD from the same truth log
that moved the vehicle.

  compose.py clip   --frames <dir> --flight <run dir> --commit <sha> --out <mp4>
  compose.py stills --stills <dir> --flight <run dir> --commit <sha> --out <dir>
  compose.py sheet  --frames <dir> --flight <run dir> --commit <sha> --out <png>

Playback is real time: video frame k is Blender frame round(30 (T0 + k/30)), i.e. MET T0 + k/30;
the clock on screen is that MET. The clip ends with the last truth row, held still for
cut.HOLD_S with the clock stopped (said on screen). H.264 yuv420p, 30 fps, faststart, as
media/render.py encodes.

The footer's commit: the --commit given (stamp.py at compose time) when the pictures' recorded
stamp (rendered_at.txt, written by make_3d.sh before the render) is the same and clean (no
-dirty); otherwise compose.py refuses, unless --review, which marks the frame "review frame, not
for publishing" and names both commits. A clip and the poster get a <name>.stamp.json beside them
with both stamps, which overview_3d.sh reads. Needs numpy, Pillow, matplotlib (for its DejaVu
fonts) and imageio-ffmpeg (media/requirements.txt's versions).
"""

from __future__ import annotations

import argparse
import bisect
import json
import math
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))

from PIL import Image, ImageDraw, ImageFont  # noqa: E402

import cut  # noqa: E402
import stamp as stamps  # noqa: E402
import flight as F  # noqa: E402
import story  # noqa: E402
import style  # noqa: E402

TOP = 124      # title band [px]
HUD_H = 96     # HUD and source band [px]

# The three clips. pic_h: the 3D picture's height (build.py --picture-height); a fault clip's
# picture is shorter and the strip under it (STRIP_H) tells the fault from the logs (story.py).
FLIGHTS = {
    "crosswind": {
        "title": "Precision landing in a 6 m/s mean crosswind with turbulence",
        "subtitle": "precision_crosswind seed 1, in 3D · C++ flight software against the Rust 6-DOF simulator",
        "pic_h": 860,
        "run": "tools/sil/hs_sil.py precision_crosswind seed 1, hs-sim --render-export",
        "make": "media/blender/make_3d.sh",
    },
    "s7": {
        "title": "A sensor fails in flight: GNSS receiver B drifts away",
        "subtitle": "catalogue case S7, seed 1, in 3D · three GNSS receivers, measurement management on",
        "pic_h": 680,
        "run": "sil_fdir.py --cases S7 --render-export, hs-ground export-csv",
        "make": "media/blender/make_3d.sh --flight s7",
    },
    "x1": {
        "title": "A flight computer fails: replica B crashes in DIVERT",
        "subtitle": "triplex case X1, seed 1, in 3D · three flight-software replicas voted by hs-voter",
        "pic_h": 680,
        "run": "sil_triplex.py --cases X1 --render-export, hs-ground export-csv",
        "make": "media/blender/make_3d.sh --flight x1",
    },
}
STRIP_H = 180  # a fault clip's strip [px]: 1080 = TOP + pic_h + STRIP_H + HUD_H

# The crosswind clip's names, kept for the stills and the sheet.
TITLE = FLIGHTS["crosswind"]["title"]
SUBTITLE = FLIGHTS["crosswind"]["subtitle"]
PIC_H = FLIGHTS["crosswind"]["pic_h"]
BOTTOM = HUD_H


VEHICLE = F.load_vehicle()
_LIFTOFF: dict = {}


def liftoff(fl: F.Flight) -> float:
    if id(fl) not in _LIFTOFF:
        _LIFTOFF[id(fl)] = F.liftoff_time(fl)
    return _LIFTOFF[id(fl)]


def rgb(h: str) -> tuple[int, int, int]:
    h = h.lstrip("#")
    return tuple(int(h[i:i + 2], 16) for i in (0, 2, 4))


_FONTS: dict = {}


def font(size: int, bold: bool = False, mono: bool = False) -> ImageFont.FreeTypeFont:
    key = (size, bold, mono)
    if key not in _FONTS:
        path = (style.FONT_MONO_BOLD if bold else style.FONT_MONO) if mono else (style.FONT_BOLD if bold else style.FONT)
        _FONTS[key] = ImageFont.truetype(path, size)
    return _FONTS[key]


def source_line(commit: str, name: str = "crosswind") -> str:
    # The command that makes the files (make_3d.sh's "flights" step), not a paraphrase of it.
    f = FLIGHTS[name]
    return f"source: {f['make']}, hoverslam {commit} ({f['run']}) · plume, dust, look illustrative"


def no_overlap(d: ImageDraw.ImageDraw, left: tuple, right: tuple, what: str) -> None:
    """left/right: (text, font). Raises if the two would touch on one line."""
    wl = d.textlength(left[0], font=left[1])
    wr = d.textlength(right[0], font=right[1])
    if 42 + wl + 30 > style.W - 42 - wr:
        raise ValueError(f"{what}: {left[0]!r} and {right[0]!r} overlap")


def header(d: ImageDraw.ImageDraw, title: str, subtitle: str, right1: str, right2: str) -> None:
    W = style.W
    no_overlap(d, (title, font(42, bold=True)), (right1, font(39, mono=True)), "title")
    d.text((42, 50), title, font=font(42, bold=True), fill=rgb(style.TEXT), anchor="lm")
    no_overlap(d, (subtitle, font(26)), (right2, font(26)), "header")
    d.text((42, 94), subtitle, font=font(26), fill=rgb(style.TEXT2), anchor="lm")
    d.text((W - 42, 50), right1, font=font(39, mono=True), fill=rgb(style.TEXT), anchor="rm")
    d.text((W - 42, 94), right2, font=font(26), fill=rgb(style.TEXT2), anchor="rm")


def hud(d: ImageDraw.ImageDraw, s: F.Sample, fl: F.Flight, tp: F.Pad) -> None:
    """One row of telemetry under the picture, every value from the logs at the frame's time:

    GEAR HEIGHT  the lowest footpad above the pad as drawn (flight.gear_height: the exported
                 contact points raised by the logged leg compression); truth.csv's altitude_m is
                 the base centre, which sits about 1 cm below the pad on compressed legs
    THRUST       actual thrust as a share of vehicle.toml's max_thrust_n; once engine_on_cmd is 0
                 it reads "cut-off" with the thrust still tailing off through the engine's lag,
                 and "off" before the first ignition
    WIND AT VEHICLE  truth.csv's wind at the vehicle (the scenario's steady wind plus Dryden turbulence)
    """
    w = s.wind
    ws = math.hypot(w[0], w[1])
    speed = math.sqrt(sum(v * v for v in s.vel))
    pct = 100 * s.thrust_n / VEHICLE.max_thrust_n
    if s.engine_on:
        thrust = f"{pct:4.0f} %"
    elif s.t < liftoff(fl):
        thrust = "off"
    else:
        thrust = f"cut-off {pct:.0f}%" if round(pct) >= 1 else "cut-off"
    gear = round(F.gear_height(s, fl.geometry), 2) + 0.0  # + 0.0: no "-0.00"
    fields = [
        ("MODE", s.mode.replace("_", " ")),
        ("GEAR HEIGHT", f"{gear:6.2f} m"),
        ("SPEED", f"{speed:5.2f} m/s"),
        ("THRUST", thrust),
        (f"TO {tp.name}", f"{F.distance_to_pad(s, fl.geometry, tp):6.2f} m"),
        ("WIND AT VEHICLE", f"{ws:4.1f} m/s from {F.wind_from_deg(w):03.0f}°"),
    ]
    y0 = style.H - HUD_H
    x = 42
    widths = [330, 250, 250, 230, 270, 420]
    for (k, v), wdt in zip(fields, widths):
        d.text((x, y0 + 20), k, font=font(17), fill=rgb(style.TEXT2), anchor="lm")
        d.text((x, y0 + 48), v, font=font(26, bold=True, mono=True), fill=rgb(style.TEXT), anchor="lm")
        x += wdt


REVIEW_FRAME = False  # set by main: the pictures' stamp is not the clean one composing them (--review)


def footer(d: ImageDraw.ImageDraw, left: str, commit: str, name: str = "crosswind") -> None:
    src = source_line(commit, name)
    left = stamps.footer_left(left, REVIEW_FRAME)  # compose.py --review: the label, and room for two commits
    no_overlap(d, (left, font(16)), (src, font(15)), "footer")
    d.text((42, style.H - 12), left, font=font(16), fill=rgb(style.TEXT2), anchor="ls")
    d.text((style.W - 42, style.H - 12), src, font=font(15), fill=rgb(style.TEXT2), anchor="rs")


# ---------------------------------------------------------------- a fault clip's strip

KIND_COLOUR = {"injected": style.ORANGE, "detected": style.BLUE, "landed": style.AQUA}
FLASH_S = 3.0  # an event's banner is filled for this long after it, then outlined


def state_colour(state: str) -> str:
    if state in ("OK", "LIVE"):
        return style.AQUA
    if state.startswith("SUSPECT"):
        return style.ORANGE
    return style.MUTED  # ISOLATED, EXCLUDED, ...


def strip(d: ImageDraw.ImageDraw, st: story.Story, t: float, t_end: float) -> None:
    """The fault told from the logs, under the picture: the latest event as a banner, each
    unit's state and the timeline of the whole flight with a cursor at t."""
    y0 = TOP + FLIGHTS[st.name.lower()]["pic_h"]
    W = style.W
    # Banner: the latest event, filled for FLASH_S after it happens.
    e = st.last_event(t)
    bx0, bx1, by0, by1 = 42, W - 42, y0 + 8, y0 + 48
    ym = (by0 + by1) // 2
    if e is None:
        text = {"S7": "No fault yet: the three GNSS receivers agree",
                "X1": "No fault yet: the three replicas vote unanimously"}[st.name]
        d.rounded_rectangle((bx0, by0, bx1, by1), 8, outline=rgb(style.GRID), width=2)
        d.text((bx0 + 16, ym), text, font=font(24), fill=rgb(style.TEXT2), anchor="lm")
    else:
        same = [x for x in st.events if abs(x.met_s - e.met_s) < 1e-9]  # X1: the crash and its isolation
        fresh = t - e.met_s < FLASH_S
        lead = f"T+{e.met_s:5.2f}  "
        f_lead, f_text = font(24, bold=True, mono=True), font(24, bold=True)
        w_lead = d.textlength(lead, font=f_lead)
        widths = [d.textlength(x.text, font=f_text) + 32 for x in same]
        src = f"from: {e.source}" if len(same) == 1 else ""
        if bx0 + w_lead + sum(widths) + d.textlength(src, font=font(17)) + 40 > bx1:
            raise ValueError(f"banner: {[x.text for x in same]} too long")
        x = bx0
        for k, (ev, wd) in enumerate(zip(same, widths)):
            col = rgb(KIND_COLOUR[ev.kind])
            right = bx1 if k == len(same) - 1 else x + (w_lead if k == 0 else 0) + wd
            if fresh:
                d.rounded_rectangle((x, by0, right, by1), 8, fill=col)
            else:
                d.rounded_rectangle((x, by0, right, by1), 8, outline=col, width=3)
            fg = rgb(style.SURFACE) if fresh else rgb(style.TEXT)
            tx = x + 16
            if k == 0:
                d.text((tx, ym), lead, font=f_lead, fill=fg, anchor="lm")
                tx += w_lead
            d.text((tx, ym), ev.text, font=f_text, fill=fg, anchor="lm")
            x = right + 6
        if src:
            d.text((bx1 - 14, ym), src, font=font(17), fill=rgb(style.SURFACE) if fresh else rgb(style.TEXT2),
                   anchor="rm")

    # States, left: one row per unit; S7 adds each receiver's statistic over its threshold and
    # the faulted receiver's injected error (the fault table's ramp at t), X1 the vote.
    ly = y0 + 66
    if st.name == "S7":
        # The states and statistics are the ground station's (they lag fsw's events by its downlink);
        # the injected error is not logged: it is the fault table's ramp at t (story.ramp_offset_m).
        d.text((42, ly), "RECEIVER (ground station)", font=font(17), fill=rgb(style.TEXT2), anchor="lm")
        d.text((470, ly), "statistic ÷ threshold", font=font(17), fill=rgb(style.TEXT2), anchor="rm")
        d.text((680, ly), "error (fault table)", font=font(17), fill=rgb(style.TEXT2), anchor="rm")
    else:
        d.text((42, ly), "REPLICA (ground station)", font=font(17), fill=rgb(style.TEXT2), anchor="lm")
    for k, u in enumerate("ABC"):
        y = ly + 30 + 28 * k
        state = st.state_at(u, t)
        d.rounded_rectangle((42, y - 11, 64, y + 11), 4, fill=rgb(state_colour(state)))
        d.text((76, y), u, font=font(22, bold=True, mono=True), fill=rgb(style.TEXT), anchor="lm")
        label = state.replace("ISOLATED EXITED", "ISOLATED · exited")
        d.text((106, y), label, font=font(22, bold=True), fill=rgb(style.TEXT), anchor="lm")
        if st.name == "S7":
            ts, vs = st.series[u]
            # The last value the station received, until the receiver is isolated (its line ends).
            if ts and t >= ts[0] and state in ("OK", "SUSPECT"):
                i = bisect.bisect_right(ts, t + 1e-9) - 1
                d.text((470, y), f"{vs[i]:5.2f}×", font=font(20, mono=True), fill=rgb(style.TEXT), anchor="rm")
            else:
                d.text((470, y), "-", font=font(20, mono=True), fill=rgb(style.TEXT2), anchor="rm")
            if u == st.facts["unit"]:
                off = story.ramp_offset_m(st.facts["fault"], st.facts["onset_met_s"], t)
                d.text((680, y), f"{off:5.1f} m", font=font(20, bold=True, mono=True),
                       fill=rgb(style.ORANGE if off > 0 else style.TEXT2), anchor="rm")
            else:
                d.text((680, y), "none", font=font(20, mono=True), fill=rgb(style.TEXT2), anchor="rm")
    if st.name == "X1":
        vote = st.state_at("vote", t).replace("_", " ")
        d.text((680, ly), "vote", font=font(17), fill=rgb(style.TEXT2), anchor="rm")
        d.text((680, ly + 30), vote, font=font(20, bold=True, mono=True), fill=rgb(style.TEXT), anchor="rm")
        # The flight is unaffected: this truth.csv against the simplex flight of the same seed.
        same = st.facts["truth_identical"]
        d.text((680, ly + 60), "truth.csv vs the simplex flight", font=font(17), fill=rgb(style.TEXT2), anchor="rm")
        d.text((680, ly + 86), "identical, bit for bit" if same else "DIFFERS", font=font(20, bold=True),
               fill=rgb(style.AQUA if same else style.ORANGE), anchor="rm")

    # Timeline, right: MET 0 .. t_end, events marked, cursor at t.
    px0, px1, py0, py1 = 730, W - 42, y0 + 62, y0 + STRIP_H - 14
    d.rectangle((px0, py0, px1, py1), fill=rgb(style.PANEL))
    X = lambda m: px0 + (px1 - px0) * m / t_end  # noqa: E731
    if st.name == "S7":
        top = story.STAT_CLIP * 1.04
        Y = lambda v: py1 - (py1 - py0) * min(v, story.STAT_CLIP) / top  # noqa: E731
        yt = Y(1.0)
        for xx in range(int(px0), int(px1), 14):  # the threshold, dashed
            d.line((xx, yt, xx + 7, yt), fill=rgb(style.GATE), width=1)
        d.text((px0 + 8, yt - 4), "isolation threshold", font=font(14), fill=rgb(style.TEXT2), anchor="ls")
        cols = {"A": style.AQUA, "B": style.ORANGE, "C": style.BLUE}
        ends: list[tuple[float, float, str]] = []
        for u in sorted("ABC", key=lambda u: u == st.facts["unit"]):
            ts, vs = st.series[u]
            pts = [(X(a), Y(b)) for a, b in zip(ts, vs)]
            if len(pts) > 1:
                d.line(pts, fill=rgb(cols[u]), width=3 if u == st.facts["unit"] else 2)
            if pts:
                ends.append((pts[-1][0], pts[-1][1], u))
        for x, y, u in story.spread_labels(ends, min_dy=14.0, near_dx=24.0):
            d.text((x + 4, y), u, font=font(14, bold=True), fill=rgb(cols[u]), anchor="lm")
        # docs/messages.md: a receiver's statistic is the largest of the pairs it belongs to, so B's
        # drift lifts A's and C's too; said here, or A and C over the line while OK look wrong. The
        # clip is said only when a value was clipped.
        clip = f", clipped at {story.STAT_CLIP:g}×" if story.clipped(st.series) else ""
        caption = (f"each receiver's largest pairwise statistic ÷ threshold (B's pairs lift A and C){clip} · "
                   "lines end at isolation · as the ground station received them")
    else:
        lane = (py1 - py0 - 16) / 3
        for k, u in enumerate("ABC"):
            ya, yb = py0 + 16 + k * lane + 3, py0 + 16 + (k + 1) * lane - 3
            ch = st.states[u] + [(t_end, None)]
            for (m0, s0), (m1, _) in zip(ch, ch[1:]):
                d.rectangle((X(m0), ya, X(min(m1, t_end)), yb), fill=rgb(state_colour(s0)))
            d.text((px0 + 6, (ya + yb) / 2), u, font=font(14, bold=True), fill=rgb(style.SURFACE), anchor="lm")
        caption = "each replica's state, live (aqua) or isolated (grey), as the ground station received the voter's status"
    word = {"injected": "fault", "detected": "isolated", "landed": "touchdown"}
    placed: list[float] = []
    # Event markers in a colour no series or state uses (dotted), the cursor solid with a cap.
    for ev in st.events:
        xe = X(ev.met_s)
        for yy in range(int(py0), int(py1), 6):
            d.line((xe, yy, xe, min(yy + 3, py1)), fill=rgb(style.GATE), width=1)
        if any(abs(xe - q) < 2 for q in placed):  # same instant: one label, on the right
            d.text((xe + 5, py0 + 3), word[ev.kind], font=font(14, bold=True), fill=rgb(style.GATE), anchor="la")
        else:
            d.text((xe - 5, py0 + 3), word[ev.kind], font=font(14, bold=True), fill=rgb(style.GATE), anchor="ra")
        placed.append(xe)
    d.text(((px0 + px1) / 2, py1 + 2), caption, font=font(13), fill=rgb(style.TEXT2), anchor="ma")
    d.text((px0, py1 + 2), "0 s", font=font(13), fill=rgb(style.TEXT2), anchor="la")
    d.text((px1, py1 + 2), f"{t_end:.0f} s", font=font(13), fill=rgb(style.TEXT2), anchor="ra")
    xc = X(min(t, t_end))
    d.line((xc, py0 - 4, xc, py1 + 4), fill=rgb(style.TEXT), width=3)
    d.polygon([(xc - 6, py0 - 10), (xc + 6, py0 - 10), (xc, py0 - 3)], fill=rgb(style.TEXT))


# ---------------------------------------------------------------- frames and clips

def frame_image(pic: Path, s: F.Sample, fl, tp, commit: str, hold: bool = False, name: str = "crosswind",
                st: story.Story | None = None, speed: float = 1.0) -> Image.Image:
    f = FLIGHTS[name]
    im = Image.new("RGB", (style.W, style.H), rgb(style.SURFACE))
    p = Image.open(pic).convert("RGB")
    if p.size != (style.W, f["pic_h"]):
        raise ValueError(f"{pic}: {p.size}, expected {(style.W, f['pic_h'])} for {name}")
    im.paste(p, (0, TOP))
    d = ImageDraw.Draw(im)
    cam, label = cut.shot_at(s.t)
    pace = "real time" if speed == 1 else f"shown at {speed:g}× real time"
    header(d, f["title"], f["subtitle"], f"T+{s.t:6.2f} s",
           "still: the simulation has ended" if hold else f"{pace} · simulator truth")
    if st is not None:
        strip(d, st, s.t, fl.t_end)
    hud(d, s, fl, tp)
    footer(d, f"{cut.camera_text(cam, f['pic_h'])} · {label}", commit, name)
    return im


def ffmpeg() -> str:
    import ffpin  # media/ffpin.py: the pinned build only
    return ffpin.exe()


def blender_frame(t: float) -> int:
    return int(round(t * F.FPS))


def load_story(a) -> story.Story | None:
    if a.name == "crosswind":
        return None
    return story.from_json(json.loads(a.story.read_text()))


def clip(a) -> dict:
    """The clip: real time (--speed 1) from cut.T0 to the log's end, then the last frame held for
    cut.HOLD_S; or, for the overview, --speed 2 from --t0 to --t1 (no hold: video.py holds)."""
    fl = F.load_flight(a.flight)
    st = load_story(a)
    tp = {p.name: p for p in F.load_pads()}["TP-1"]
    t0 = cut.T0 if a.t0 is None else a.t0
    t1 = fl.t_end if a.t1 is None else min(a.t1, fl.t_end)
    if a.t1_after_touchdown is not None:
        t1 = min(fl.summary["touchdowns"][0]["met_s"] + a.t1_after_touchdown, fl.t_end)
    if a.speed == 1:
        ts = F.frame_times(t0, t1)
        hold_n = int(round(cut.HOLD_S * F.FPS))
    else:
        n = int(round((t1 - t0) / a.speed * F.FPS))  # media/render.py's encode: the same frame count
        ts = [round((t0 + k * a.speed / F.FPS) * F.FPS) / F.FPS for k in range(n)]
        hold_n = 0
    a.out.parent.mkdir(parents=True, exist_ok=True)
    cmd = [ffmpeg(), "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{style.W}x{style.H}",
           "-r", str(style.FPS), "-i", "-", "-c:v", "libx264", "-preset", "medium", "-crf", str(a.crf),
           "-pix_fmt", "yuv420p", "-movflags", "+faststart", "-map_metadata", "-1", "-fflags", "+bitexact",
           "-flags:v", "+bitexact", str(a.out)]
    p = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    n = 0
    last = None
    for t in ts:
        pic = a.frames / f"f{blender_frame(t):05d}.png"
        s = F.sample(fl, t)
        im = frame_image(pic, s, fl, tp, a.commit, name=a.name, st=st, speed=a.speed)
        p.stdin.write(im.tobytes())
        n += 1
        last = (pic, s)
    if hold_n:
        held = frame_image(last[0], last[1], fl, tp, a.commit, hold=True, name=a.name, st=st).tobytes()
        for _ in range(hold_n):
            p.stdin.write(held)
    p.stdin.close()
    if p.wait() != 0:
        raise RuntimeError("ffmpeg failed")
    # Pacing check: frame k's clock is t0 + speed k / 30, and the video's flight span is the log's.
    return {"name": a.name, "speed": a.speed, "frames": n + hold_n, "flight_frames": n, "hold_frames": hold_n,
            "fps": style.FPS, "met_first_s": ts[0], "met_last_s": ts[-1], "video_s": (n + hold_n) / style.FPS,
            "flight_video_s": n / style.FPS}


def frames_out(a) -> dict:
    """Single composed frames (PNG) at the MET list given, for review and the before/after sheet;
    --poster also writes the first as a 1280 x 720 JPEG."""
    fl = F.load_flight(a.flight)
    st = load_story(a)
    tp = {p.name: p for p in F.load_pads()}["TP-1"]
    a.out.mkdir(parents=True, exist_ok=True)
    made = []
    for x in a.met.split(","):
        t = round(float(x) * F.FPS) / F.FPS
        hold = t > fl.t_end
        t = min(t, F.frame_times(cut.T0, fl.t_end)[-1])  # the clip's last frame, as its hold shows it
        pic = a.frames / f"f{blender_frame(t):05d}.png"
        im = frame_image(pic, F.sample(fl, t), fl, tp, a.commit, hold=hold, name=a.name, st=st, speed=a.speed)
        out = a.out / f"{a.prefix}T+{float(x):05.2f}.png"
        im.save(out, optimize=True)
        made.append(str(out))
        if a.poster and len(made) == 1:
            im.resize((1280, 720), Image.LANCZOS).save(a.out / "poster.jpg", quality=90, optimize=True)
            made.append(str(a.out / "poster.jpg"))
    return {"frames": made}


STILL_TEXT = {
    "vehicle-on-pad": ("The H-1 hopper on LP-1", "an original design at the simulator's scale: 6.0 m long, 1.2 m across, "
                       "legs on a 1.5 m footprint radius (config/vehicle.toml)"),
    "engine-and-gimbal": ("Engine and two-axis gimbal", "pivot at the simulator's gimbal point, 2.5 m below the nominal CoM; "
                          "ring about body y, engine about the ring's x (docs/icd.md)"),
    "leg-and-footpad": ("Landing leg and footpad", "footpad at the simulator's contact point; the shock absorber's stroke "
                        "is the logged leg compression"),
    "in-flight": ("In flight at T+12 s, climbing toward the hover", "attitude, gimbal angles and thrust from truth.csv of the same flight"),
}


def review_mark(d: ImageDraw.ImageDraw, title: str) -> None:
    """On a still or the contact sheet composed with --review: REVIEW_LABEL at the top right, in
    the title's row (their source lines leave no room at the bottom)."""
    label = stamps.footer_left("", REVIEW_FRAME)
    if label:
        no_overlap(d, (title, font(42, bold=True)), (label, font(26, bold=True)), "review label")
        d.text((style.W - 42, 50), label, font=font(26, bold=True), fill=rgb(style.ORANGE), anchor="rm")


def stills(a) -> dict:
    a.out.mkdir(parents=True, exist_ok=True)
    made = []
    for name, (title, sub) in STILL_TEXT.items():
        src = a.stills / f"still-{name}.png"
        if not src.exists():
            continue
        im = Image.new("RGB", (style.W, style.H), rgb(style.SURFACE))
        im.paste(Image.open(src).convert("RGB"), (0, TOP))
        d = ImageDraw.Draw(im)
        d.text((42, 50), title, font=font(42, bold=True), fill=rgb(style.TEXT), anchor="lm")
        review_mark(d, title)
        if d.textlength(sub, font=font(26)) > style.W - 84:
            raise ValueError(f"still {name}: the subtitle is wider than the frame")
        d.text((42, 94), sub, font=font(26), fill=rgb(style.TEXT2), anchor="lm")
        d.text((42, TOP + PIC_H + 40), "Cycles path tracing · procedural model, materials and sky: no image "
               "textures or imported assets", font=font(20), fill=rgb(style.TEXT2), anchor="lm")
        d.text((style.W - 42, style.H - 12), f"source: media/blender/make_3d.sh at hoverslam {a.commit} (model: rocket.py; "
               "pose: tools/sil/hs_sil.py precision_crosswind seed 1) · the vehicle's look is illustrative, "
               "its dimensions are the simulator's",
               font=font(15), fill=rgb(style.TEXT2), anchor="rs")
        out = a.out / f"hoverslam-3d-{name}.png"
        im.save(out, optimize=True)
        made.append(str(out))
    return {"stills": made}


def sheet(a) -> dict:
    fl = F.load_flight(a.flight)
    n = 12
    t0, t1 = cut.T0, fl.t_end
    ts = [t0 + (t1 - t0) * k / (n - 1) for k in range(n)]
    ts = [round(t * F.FPS) / F.FPS for t in ts]
    im = Image.new("RGB", (style.W, style.H), rgb(style.SURFACE))
    d = ImageDraw.Draw(im)
    title = "Contact sheet: twelve frames across the flight"
    d.text((42, 50), title, font=font(42, bold=True), fill=rgb(style.TEXT), anchor="lm")
    review_mark(d, title)
    d.text((42, 94), "precision_crosswind seed 1, LP-1 to TP-1 · the hero clip's cameras at evenly spaced times",
           font=font(26), fill=rgb(style.TEXT2), anchor="lm")
    cols, rows = 4, 3
    gap = 18
    w = (style.W - 2 * 42 - (cols - 1) * gap) // cols
    h = int(w * PIC_H / style.W)
    y0 = TOP + 20
    for k, t in enumerate(ts):
        r, c = divmod(k, cols)
        pic = Image.open(a.frames / f"f{blender_frame(t):05d}.png").convert("RGB").resize((w, h), Image.LANCZOS)
        x = 42 + c * (w + gap)
        y = y0 + r * (h + 62)
        im.paste(pic, (x, y))
        s = F.sample(fl, t)
        cam, _ = cut.shot_at(t)
        d.text((x, y + h + 18), f"T+{t:5.2f} s  {s.mode.replace('_', ' ')}", font=font(20, bold=True),
               fill=rgb(style.TEXT), anchor="lm")
        d.text((x, y + h + 43), f"gear {round(F.gear_height(s, fl.geometry), 2) + 0.0:5.2f} m · {cam}", font=font(18), fill=rgb(style.TEXT2), anchor="lm")
    d.text((style.W - 42, style.H - 12), source_line(a.commit), font=font(15), fill=rgb(style.TEXT2), anchor="rs")
    a.out.parent.mkdir(parents=True, exist_ok=True)
    im.save(a.out, optimize=True)
    return {"sheet": str(a.out), "met_s": ts}


def main(argv: list[str] | None = None) -> int:
    global REVIEW_FRAME
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("clip", "stills", "sheet", "frames"):
        p = sub.add_parser(name)
        p.add_argument("--flight", type=Path, required=True)
        p.add_argument("--commit", required=True, help="stamp.py's stamp now")
        p.add_argument("--review", action="store_true",
                       help="review frames: if the pictures were rendered at another commit, name both")
        p.add_argument("--out", type=Path, required=True)
        if name in ("clip", "sheet", "frames"):
            p.add_argument("--frames", type=Path, required=True)
        if name in ("clip", "frames"):
            p.add_argument("--name", choices=sorted(FLIGHTS), default="crosswind")
            p.add_argument("--story", type=Path, help="story.py's JSON (s7, x1)")
            p.add_argument("--speed", type=float, default=1.0, help="1: real time; 2: the overview's 2x")
        if name == "stills":
            p.add_argument("--stills", type=Path, required=True)
        if name == "clip":
            p.add_argument("--crf", type=int, default=20)
            p.add_argument("--t0", type=float, help="first MET [s] (default cut.T0)")
            p.add_argument("--t1", type=float, help="last MET [s] (default the log's end)")
            p.add_argument("--t1-after-touchdown", type=float,
                           help="last MET: this long after the first touchdown (summary.json), as media/render.py")
        if name == "frames":
            p.add_argument("--met", required=True, help="comma list of MET [s]; past the log's end: the held frame")
            p.add_argument("--prefix", default="")
            p.add_argument("--poster", action="store_true", help="also poster.jpg (1280x720) of the first")
    a = ap.parse_args(argv)
    if getattr(a, "name", "crosswind") != "crosswind" and a.story is None:
        ap.error(f"--name {a.name} needs --story")
    rendered = stamps.read_rendered(a.stills if a.cmd == "stills" else a.frames)
    composed = a.commit
    try:
        a.commit, REVIEW_FRAME = stamps.footer_commit(rendered, composed, a.review)
    except stamps.StaleFrames as e:
        print(f"compose.py: {e}", file=sys.stderr)
        return 1
    # The record beside a clip or poster: the old one goes first, so a compose stopped half way
    # never leaves a new file beside an old record (overview_3d.sh then refuses: no record).
    made = [a.out] if a.cmd == "clip" else [a.out / "poster.jpg"] if a.cmd == "frames" and a.poster else []
    for f in made:
        stamps.sidecar(f).unlink(missing_ok=True)
    res = {"clip": clip, "stills": stills, "sheet": sheet, "frames": frames_out}[a.cmd](a)
    res["stamp"] = {"rendered_at": rendered, "composed_at": composed, "footer": a.commit, "review": REVIEW_FRAME}
    ff = None
    if a.cmd == "clip":  # an encoded clip records the ffmpeg build it was encoded with (media/ffpin.py)
        import ffpin
        ff = ffpin.version()
    for f in made:
        stamps.write_sidecar(f, rendered, composed, a.commit, REVIEW_FRAME, ff)
    print("compose.py: " + json.dumps(res), file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
