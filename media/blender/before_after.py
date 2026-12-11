#!/usr/bin/env python3
"""The before/after sheet: for each shot that changed, a frame of the old video beside the same
moment of the new one, both taken from the encoded videos with ffmpeg.

  before_after.py --out <png> --row "<label>|<before.mp4>|<seconds>|<after.mp4>|<seconds>" ...

Each row names the moment twice, as a time into each video: the caller works out the times
(make_3d.sh --overview does, from the clips' flight spans and the overview's scene times).
Needs Pillow, matplotlib (DejaVu fonts) and imageio-ffmpeg.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))

from PIL import Image, ImageDraw  # noqa: E402

import compose  # noqa: E402  (fonts, colours, ffmpeg)
import style  # noqa: E402

CELL_W, CELL_H = 960, 540  # each frame at half size
LABEL_H, HEAD_H, GAP = 70, 120, 16


def grab(video: Path, t: float) -> Image.Image:
    """The first frame of video at or after t seconds, RGB."""
    if not video.is_file():
        raise SystemExit(f"before_after.py: {video} is missing")
    cmd = [compose.ffmpeg(), "-v", "error", "-i", str(video), "-ss", f"{t:.4f}", "-frames:v", "1",
           "-f", "rawvideo", "-pix_fmt", "rgb24", "-"]
    raw = subprocess.run(cmd, check=True, capture_output=True).stdout
    if len(raw) != style.W * style.H * 3:
        raise SystemExit(f"before_after.py: {video} at {t:.3f} s gave {len(raw)} bytes, not a {style.W}x{style.H} frame")
    return Image.frombytes("RGB", (style.W, style.H), raw)


def parse_row(s: str) -> tuple[str, Path, float, Path, float]:
    p = s.split("|")
    if len(p) != 5:
        raise SystemExit(f"before_after.py: --row needs label|before|seconds|after|seconds, got {s!r}")
    return p[0], Path(p[1]), float(p[2]), Path(p[3]), float(p[4])


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--row", action="append", required=True, type=parse_row)
    ap.add_argument("--source", default="", help="source line, bottom right")
    a = ap.parse_args()

    W = 2 * CELL_W + 3 * GAP
    row_h = LABEL_H + CELL_H + GAP
    H = HEAD_H + len(a.row) * row_h + 40
    im = Image.new("RGB", (W, H), compose.rgb(style.SURFACE))
    d = ImageDraw.Draw(im)
    d.text((GAP + 8, 40), "Before and after: the shots that change", font=compose.font(40, bold=True),
           fill=compose.rgb(style.TEXT), anchor="ls")
    d.text((GAP + 8, 80), "left: the 2D render (clips) or the published overview · right: the same moment, new "
           "(3D, or the ground station recorded again) · times are seconds into each video", font=compose.font(20), fill=compose.rgb(style.TEXT2),
           anchor="ls")
    d.text((GAP + CELL_W // 2, HEAD_H - 8), "before", font=compose.font(22, bold=True),
           fill=compose.rgb(style.TEXT2), anchor="ms")
    d.text((2 * GAP + CELL_W + CELL_W // 2, HEAD_H - 8), "after", font=compose.font(22, bold=True),
           fill=compose.rgb(style.TEXT2), anchor="ms")
    rows = []
    for i, (label, bv, bt, av, at) in enumerate(a.row):
        y = HEAD_H + i * row_h
        d.text((GAP + 8, y + 32), label, font=compose.font(24, bold=True), fill=compose.rgb(style.TEXT),
               anchor="ls")
        for j, (v, t) in enumerate(((bv, bt), (av, at))):
            x = GAP + j * (CELL_W + GAP)
            im.paste(grab(v, t).resize((CELL_W, CELL_H), Image.LANCZOS), (x, y + LABEL_H))
            d.text((x + 6, y + LABEL_H - 8), f"{v.name} @ {t:.2f} s", font=compose.font(16, mono=True),
                   fill=compose.rgb(style.TEXT2), anchor="ls")
        rows.append({"label": label, "before": [bv.name, bt], "after": [av.name, at]})
    if a.source:
        d.text((W - GAP, H - 14), a.source, font=compose.font(16), fill=compose.rgb(style.TEXT2), anchor="rs")
    a.out.parent.mkdir(parents=True, exist_ok=True)
    im.save(a.out, optimize=True)
    print(json.dumps({"sheet": str(a.out), "size": [W, H], "rows": rows}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
