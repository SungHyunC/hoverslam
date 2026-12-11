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
media/render.py encodes. Needs numpy, Pillow, matplotlib (for its DejaVu fonts) and
imageio-ffmpeg (media/requirements.txt's versions).
"""

from __future__ import annotations

import argparse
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
import flight as F  # noqa: E402
import style  # noqa: E402

TOP = 124      # title band [px]
PIC_H = 860    # the 3D picture
BOTTOM = style.H - TOP - PIC_H  # HUD and source band (96 px)

TITLE = "Precision landing in a 6 m/s mean crosswind with turbulence"
SUBTITLE = "precision_crosswind seed 1, in 3D · C++ flight software against the Rust 6-DOF simulator"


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


def source_line(commit: str) -> str:
    # The command that makes the files (make_3d.sh's "flights" step), not a paraphrase of it.
    return (f"source: media/blender/make_3d.sh at hoverslam {commit}: tools/sil/hs_sil.py precision_crosswind seed 1, "
            "hs-sim --render-export · plume, dust and the vehicle's look are illustrative")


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
    WIND AT VEHICLE  truth.csv's wind at the vehicle (steady 6 m/s plus Dryden turbulence)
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
    y0 = TOP + PIC_H
    x = 42
    widths = [330, 250, 250, 230, 270, 420]
    for (k, v), wdt in zip(fields, widths):
        d.text((x, y0 + 20), k, font=font(17), fill=rgb(style.TEXT2), anchor="lm")
        d.text((x, y0 + 48), v, font=font(26, bold=True, mono=True), fill=rgb(style.TEXT), anchor="lm")
        x += wdt


def footer(d: ImageDraw.ImageDraw, left: str, commit: str) -> None:
    no_overlap(d, (left, font(16)), (source_line(commit), font(15)), "footer")
    d.text((42, style.H - 12), left, font=font(16), fill=rgb(style.TEXT2), anchor="ls")
    d.text((style.W - 42, style.H - 12), source_line(commit), font=font(15), fill=rgb(style.TEXT2), anchor="rs")


def frame_image(pic: Path, s: F.Sample, fl, tp, commit: str, hold: bool = False) -> Image.Image:
    im = Image.new("RGB", (style.W, style.H), rgb(style.SURFACE))
    im.paste(Image.open(pic).convert("RGB"), (0, TOP))
    d = ImageDraw.Draw(im)
    cam, label = cut.shot_at(s.t)
    header(d, TITLE, SUBTITLE, f"T+{s.t:6.2f} s",
           "still: the simulation has ended" if hold else "real time · simulator truth")
    hud(d, s, fl, tp)
    footer(d, f"{cut.CAMERA_TEXT[cam]} · {label}", commit)
    return im


def ffmpeg() -> str:
    import imageio_ffmpeg
    return imageio_ffmpeg.get_ffmpeg_exe()


def blender_frame(t: float) -> int:
    return int(round(t * F.FPS))


def clip(a) -> dict:
    fl = F.load_flight(a.flight)
    tp = {p.name: p for p in F.load_pads()}["TP-1"]
    ts = F.frame_times(cut.T0, fl.t_end)
    hold_n = int(round(cut.HOLD_S * F.FPS))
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
        im = frame_image(pic, s, fl, tp, a.commit)
        p.stdin.write(im.tobytes())
        n += 1
        last = (pic, s)
    held = frame_image(last[0], last[1], fl, tp, a.commit, hold=True).tobytes()
    for _ in range(hold_n):
        p.stdin.write(held)
    p.stdin.close()
    if p.wait() != 0:
        raise RuntimeError("ffmpeg failed")
    # Real-time check: frame k's clock is T0 + k / 30, and the video's flight span is the log's.
    return {"frames": n + hold_n, "flight_frames": n, "hold_frames": hold_n, "fps": style.FPS,
            "met_first_s": ts[0], "met_last_s": ts[-1], "video_s": (n + hold_n) / style.FPS,
            "flight_video_s": n / style.FPS, "flight_met_span_s": ts[-1] - ts[0] + 1 / style.FPS}


STILL_TEXT = {
    "vehicle-on-pad": ("The H-1 hopper on LP-1", "an original design at the simulator's scale: 6.0 m long, 1.2 m across, "
                       "legs on a 1.5 m footprint radius (config/vehicle.toml)"),
    "engine-and-gimbal": ("Engine and two-axis gimbal", "the pivot at the simulator's gimbal point, 2.5 m below the nominal CoM; "
                          "the ring turns about body y, the engine about the ring's x (docs/icd.md)"),
    "leg-and-footpad": ("Landing leg and footpad", "footpad at the simulator's contact point; the shock absorber's stroke "
                        "is the logged leg compression"),
    "in-flight": ("In flight at T+12 s, climbing toward the hover", "attitude, gimbal angles and thrust from truth.csv of the same flight"),
}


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
    d.text((42, 50), "Contact sheet: twelve frames across the flight", font=font(42, bold=True), fill=rgb(style.TEXT),
           anchor="lm")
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


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    for name in ("clip", "stills", "sheet"):
        p = sub.add_parser(name)
        p.add_argument("--flight", type=Path, required=True)
        p.add_argument("--commit", required=True)
        p.add_argument("--out", type=Path, required=True)
        if name in ("clip", "sheet"):
            p.add_argument("--frames", type=Path, required=True)
        if name == "stills":
            p.add_argument("--stills", type=Path, required=True)
        if name == "clip":
            p.add_argument("--crf", type=int, default=20)
    a = ap.parse_args()
    res = {"clip": clip, "stills": stills, "sheet": sheet}[a.cmd](a)
    print("compose.py: " + json.dumps(res), file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
