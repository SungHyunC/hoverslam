#!/usr/bin/env python3
"""Guards the 3D overview: every frame outside its three flight scenes must be the frame the 2D
overview has there, when both are cut from the same media/out (overview_3d.sh cuts both).

  overview_guard.py --data <data.json> --two <2D mp4> --three <3D mp4>
                    --two-hashes <json> --three-hashes <json> [--tolerance 8] [--out <guard.json>]

The flight scenes' frames are taken from media/video.py's own scene list. Two checks, both over
every other frame:
- exact: each frame as composed, before encoding (video.py --frame-hashes, a sha256 per frame),
  must be the same in both cuts;
- encoded: both MP4s are decoded and compared in 8x8 blocks; a frame's score is its largest
  block's mean absolute difference (0-255, over RGB). It must be 0, except in the window before
  each flight scene: x264's rate control looks ahead rc_lookahead frames (video.py's -preset slow:
  50; read here from the settings x264 writes into each MP4, which must agree), so a frame up to
  that many frames before a scene whose frames differ is coded slightly differently. In those
  windows --tolerance (default 8) bounds the score (measured: up to 7.2, all within 41 frames).
Exit 1 if any frame fails either check or the frame counts differ. Needs numpy and imageio-ffmpeg.
"""

from __future__ import annotations

import argparse
import json
import re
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


def lookahead(path: Path) -> int:
    """rc_lookahead from the encoder settings x264 writes into the stream (its SEI text)."""
    with open(path, "rb") as f:
        head = f.read(4 << 20)
    i = head.find(b"x264 - core")
    m = re.search(rb"rc_lookahead=(\d+)", head[i:i + 4096]) if i >= 0 else None
    if m is None:
        raise SystemExit(f"overview_guard.py: no x264 rc_lookahead setting in {path}")
    return int(m.group(1))


def windows(total: int, spans: list[tuple[int, int, str]], n: int) -> np.ndarray:
    """True for the n frames before each flight scene (where the encoded frames may differ)."""
    w = np.zeros(total, bool)
    for f0, _, _ in spans:
        w[max(0, f0 - n):f0] = True
    return w


def common_lookahead(two: Path, three: Path) -> int:
    """The rc_lookahead both MP4s were encoded with; SystemExit if they differ."""
    la = {lookahead(two), lookahead(three)}
    if len(la) != 1:
        raise SystemExit(f"overview_guard.py: the two MP4s were encoded with different rc_lookahead: {sorted(la)}")
    return la.pop()


def judge(scores: dict[int, float], near: np.ndarray, tolerance: float) -> tuple[list, list, int]:
    """(frames over the tolerance inside the windows, non-zero frames outside them, non-zero frames
    inside): scores by frame, for the frames outside the flight scenes; near: the windows."""
    over, outside, nonzero_near = [], [], 0
    for n, sc in scores.items():
        if near[n]:
            nonzero_near += sc > 0
            if sc > tolerance:
                over.append((n, round(sc, 2)))
        elif sc > 0:
            outside.append((n, round(sc, 2)))
    return over, outside, nonzero_near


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
    ap.add_argument("--tolerance", type=float, default=8.0)
    ap.add_argument("--out", type=Path)
    a = ap.parse_args(argv)
    total, spans = flight_frames(json.loads(a.data.read_text(encoding="utf-8")))
    skip = np.zeros(total, bool)
    for f0, f1, _ in spans:
        skip[f0:f1] = True
    look = common_lookahead(a.two, a.three)
    near = windows(total, spans, look) & ~skip
    h2 = json.loads(a.two_hashes.read_text(encoding="utf-8"))["frames"]
    h3 = json.loads(a.three_hashes.read_text(encoding="utf-8"))["frames"]
    exact_diff = [k for k in range(min(len(h2), len(h3), total)) if not skip[k] and h2[k] != h3[k]]
    scores, n = {}, -1
    for n, (x, y) in enumerate(zip(frames(a.two), frames(a.three))):
        if n < total and not skip[n]:
            scores[n] = block_score(x, y)
    compared = len(scores)
    worst = max(((sc, k) for k, sc in scores.items()), default=(0.0, -1))
    over, outside, nonzero_near = judge(scores, near, a.tolerance)
    counts = {"expected": total, "two_hashes": len(h2), "three_hashes": len(h3), "decoded": n + 1}
    ok = not over and not outside and not exact_diff and len(set(counts.values())) == 1
    res = {"pass": ok, "frame_counts": counts, "flight_scenes": [list(s) for s in spans],
           "frames_compared": compared, "exact_frames_differing": len(exact_diff), "exact_first": exact_diff[:10],
           "rc_lookahead": look, "window_frames": int(near.sum()), "window_nonzero": int(nonzero_near),
           "outside_window_nonzero": len(outside), "outside_first": outside[:20],
           "tolerance": a.tolerance, "largest_block_diff": round(worst[0], 3), "largest_at_frame": worst[1],
           "largest_at_s": round(worst[1] / FPS, 3), "frames_over": len(over), "over": over[:50]}
    if a.out:
        a.out.write_text(json.dumps(res, indent=1) + "\n")
    print(f"overview_guard.py: {compared} frames outside the flight scenes; composed frames differing: "
          f"{len(exact_diff)}; encoded: {len(outside)} non-zero outside the {look}-frame windows before the flight "
          f"scenes, {nonzero_near} non-zero inside, largest 8x8 block difference {worst[0]:.2f} at "
          f"{worst[1] / FPS:.2f} s, {len(over)} over {a.tolerance:g}; frame counts {counts}: {'pass' if ok else 'FAIL'}", file=sys.stderr)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
