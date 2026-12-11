#!/usr/bin/env python3
"""Guards the 3D overview: every frame outside its three flight scenes must be the frame the 2D
overview has there, when both are cut from the same media/out (overview_3d.sh cuts both).

  overview_guard.py --data <data.json> --two <2D mp4> --three <3D mp4>
                    --two-hashes <json> --three-hashes <json> [--out <guard.json>]

The flight scenes' frames are taken from media/video.py's own scene list. Two checks, both over
every other frame, and both exact:
- composed: each frame as composed, before encoding (video.py --frame-hashes, a sha256 per frame),
  must be the same in both cuts;
- encoded: both MP4s are decoded, and each frame must be the same, pixel for pixel. video.py
  encodes every scene on its own and joins the scenes without re-encoding, so a scene's encoded
  frames depend only on its own composed frames: no rate-control look-ahead reaches across a cut.
  For a frame that differs, the largest 8x8 block's mean absolute difference (0-255, over RGB) is
  reported.
Exit 1 if any frame fails either check or the frame counts differ. Needs numpy and imageio-ffmpeg.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import style  # noqa: E402

FPS = style.FPS  # media/video.py's frame rate and size are style's
W, H = style.W, style.H

BLOCK = 8


def flight_frames(data: dict) -> tuple[int, list[tuple[int, int, str]]]:
    """(total frames, [(first, end, title)] of the flight scenes), from video.py's scenes."""
    import video  # media/video.py (imageio-ffmpeg); here, so the pure functions test without it

    spans, n0 = [], 0
    for s in video.scenes(video.Values(data)):
        n = int(round(s.dur * FPS))
        if s.visual.startswith(("clips/render-", "clips/3d-")):
            spans.append((n0, n0 + n, s.title))
        n0 += n
    return n0, spans


def frames(path: Path):
    import imageio_ffmpeg

    cmd = [imageio_ffmpeg.get_ffmpeg_exe(), "-v", "error", "-i", str(path), "-f", "rawvideo", "-pix_fmt", "rgb24",
           "-"]
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE)
    size = W * H * 3
    while True:
        b = p.stdout.read(size)
        if len(b) < size:
            break
        yield np.frombuffer(b, np.uint8).reshape(H, W, 3)
    p.wait()


def block_score(a: np.ndarray, b: np.ndarray) -> float:
    d = np.abs(a.astype(np.int16) - b.astype(np.int16)).mean(axis=2)
    h, w = (d.shape[0] // BLOCK) * BLOCK, (d.shape[1] // BLOCK) * BLOCK
    return float(d[:h, :w].reshape(h // BLOCK, BLOCK, w // BLOCK, BLOCK).mean(axis=(1, 3)).max())


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--data", type=Path, required=True)
    ap.add_argument("--two", type=Path, required=True)
    ap.add_argument("--three", type=Path, required=True)
    ap.add_argument("--two-hashes", type=Path, required=True)
    ap.add_argument("--three-hashes", type=Path, required=True)
    ap.add_argument("--out", type=Path)
    a = ap.parse_args(argv)
    total, spans = flight_frames(json.loads(a.data.read_text(encoding="utf-8")))
    skip = np.zeros(total, bool)
    for f0, f1, _ in spans:
        skip[f0:f1] = True
    h2 = json.loads(a.two_hashes.read_text(encoding="utf-8"))["frames"]
    h3 = json.loads(a.three_hashes.read_text(encoding="utf-8"))["frames"]
    composed = [k for k in range(min(len(h2), len(h3), total)) if not skip[k] and h2[k] != h3[k]]
    encoded, compared, n = [], 0, -1
    for n, (x, y) in enumerate(zip(frames(a.two), frames(a.three))):
        if n < total and not skip[n]:
            compared += 1
            if not np.array_equal(x, y):
                encoded.append((n, round(block_score(x, y), 3)))
    counts = {"expected": total, "two_hashes": len(h2), "three_hashes": len(h3), "decoded": n + 1}
    ok = not composed and not encoded and len(set(counts.values())) == 1
    worst = max(encoded, key=lambda e: e[1], default=(-1, 0.0))
    res = {"pass": ok, "frame_counts": counts, "flight_scenes": [list(s) for s in spans],
           "frames_compared": compared, "composed_frames_differing": len(composed), "composed_first": composed[:10],
           "encoded_frames_differing": len(encoded), "encoded_first": encoded[:20],
           "largest_block_diff": worst[1], "largest_at_frame": worst[0],
           "largest_at_s": round(worst[0] / FPS, 3) if worst[0] >= 0 else None}
    if a.out:
        a.out.write_text(json.dumps(res, indent=1) + "\n")
    print(f"overview_guard.py: {compared} frames outside the flight scenes; differing as composed: "
          f"{len(composed)}, as encoded: {len(encoded)} (largest 8x8 block difference {worst[1]:.2f}); "
          f"frame counts {counts}: {'pass' if ok else 'FAIL'}", file=sys.stderr)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
