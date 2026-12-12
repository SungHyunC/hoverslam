#!/usr/bin/env python3
"""Guards the 3D overview: every frame outside its three flight scenes must be the frame the 2D
overview has there, when both are cut from the same media/out (overview_3d.sh cuts both).

  overview_guard.py --data <data.json> --two <2D mp4> --three <3D mp4>
                    --two-hashes <json> --three-hashes <json> [--out <guard.json>]

The length is fixed, not taken from the files: EXPECTED_FRAMES, 150 s at 30 fps, the published
overview's length and its captions'. Video.py's scene list must add up to it (a wrong list does not
pass by agreeing with itself), each frame-hash list must have it, and each MP4 must decode to
exactly that many frames, counted on its own, with ffmpeg exiting 0. Each MP4's stream must also
say 1920x1080, 30 fps, yuv420p and 150.00 s (probe), and its packets must be evenly timed: read
without decoding (framemd5 of a stream copy), every packet lasts exactly 1/30 s in the stream's time
base and their timestamps, in order, step by exactly that from the first (packets). A 30.001 fps tag
or uneven frame times, which `ffmpeg -i` still prints as 30 fps and 150.00 s, fail here.

Then two checks over every frame outside the flight scenes (their spans from video.py's scene
list), both exact:
- composed: each frame as composed, before encoding (video.py --frame-hashes, a sha256 per frame),
  must be the same in both cuts;
- encoded: both MP4s are decoded, and each frame must be the same, pixel for pixel. video.py
  encodes every scene on its own and joins the scenes without re-encoding, so a scene's encoded
  frames depend only on its own composed frames: no rate-control look-ahead reaches across a cut.
  For a frame that differs, the largest 8x8 block's mean absolute difference (0-255, over RGB) is
  reported.
Exit 1 if anything fails; the first differing frames are named on stderr and all in --out. The
ffmpeg build (media/ffpin.py, the pinned one only) is recorded. Needs numpy and imageio-ffmpeg.
"""

from __future__ import annotations

import argparse
import itertools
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
# The overview's length: the published hoverslam-overview.mp4 and its VTT run 150 s at 30 fps.
EXPECTED_SECONDS = 150
EXPECTED_FRAMES = EXPECTED_SECONDS * FPS
STREAM = {"width": W, "height": H, "fps": "30", "pix_fmt": "yuv420p", "duration_s": 150.0}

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


def parse_probe(stderr: str) -> dict:
    """Size, frame rate, pixel format and duration of the first video stream, from `ffmpeg -i`."""
    out: dict = {}
    m = re.search(r"Duration: (\d+):(\d+):(\d+(?:\.\d+)?)", stderr)
    if m:
        out["duration_s"] = round(int(m.group(1)) * 3600 + int(m.group(2)) * 60 + float(m.group(3)), 3)
    m = re.search(r"Stream #\d+:\d+.*?: Video: [^,]+, (\w+)(?:\([^)]*\))?, (\d+)x(\d+)[^\n]*?, ([\d.]+(?:k)?) fps",
                  stderr)
    if m:
        out.update(pix_fmt=m.group(1), width=int(m.group(2)), height=int(m.group(3)), fps=m.group(4))
    return out


def probe(path: Path) -> dict:
    import ffpin  # media/ffpin.py: the pinned build only

    r = subprocess.run([ffpin.exe(), "-hide_banner", "-i", str(path)], capture_output=True, text=True, timeout=120)
    return parse_probe(r.stderr)


def stream_faults(p: dict) -> list[str]:
    """What in a probe differs from STREAM."""
    bad = [f"{k} {p.get(k)!r}, not {v!r}" for k, v in STREAM.items() if k != "duration_s" and p.get(k) != v]
    d = p.get("duration_s")
    if d is None or abs(d - STREAM["duration_s"]) > 0.005:
        bad.append(f"duration {d!r} s, not {STREAM['duration_s']} s")
    return bad


def parse_packets(text: str) -> tuple[tuple[int, int] | None, list[tuple[int, int]]]:
    """(the time base as (num, den), [(pts, duration)] of stream 0's packets) from ffmpeg's framemd5."""
    tb, out = None, []
    for line in text.splitlines():
        m = re.match(r"#tb 0: (\d+)/(\d+)", line)
        if m:
            tb = (int(m.group(1)), int(m.group(2)))
        elif line and not line.startswith("#"):
            f = [x.strip() for x in line.split(",")]
            if f[0] == "0":
                out.append((int(f[2]), int(f[3])))
    return tb, out


def packet_faults(tb: tuple[int, int] | None, packets: list[tuple[int, int]], n: int = EXPECTED_FRAMES) -> list[str]:
    """What in a file's packet timing is not n frames of exactly 1/FPS s each, evenly spaced."""
    if tb is None:
        return ["packets: no time base"]
    num, den = tb
    if den % (FPS * num):
        return [f"packets: time base {num}/{den} cannot hold 1/{FPS} s exactly"]
    step = den // (FPS * num)
    bad = []
    if len(packets) != n:
        bad.append(f"packets {len(packets)}, not {n}")
    odd = [d for _, d in packets if d != step]
    if odd:
        bad.append(f"packets: {len(odd)} last other than {step}/{den} s (first: {odd[0]})")
    pts = sorted(t for t, _ in packets)
    gaps = [(k, b - a) for k, (a, b) in enumerate(zip(pts, pts[1:])) if b - a != step]
    if gaps:
        k, g = gaps[0]
        bad.append(f"packets: {len(gaps)} timestamp steps other than {step} (first: {g} after frame {k})")
    return bad


def packets(path: Path) -> tuple[tuple[int, int] | None, list[tuple[int, int]]]:
    """The video packets' time base and timing, read without decoding; SystemExit if ffmpeg fails."""
    import ffpin  # media/ffpin.py: the pinned build only

    r = subprocess.run([ffpin.exe(), "-v", "error", "-i", str(path), "-map", "0:v:0", "-c", "copy", "-f", "framemd5",
                        "-"], capture_output=True, text=True, timeout=300)
    if r.returncode != 0:
        raise SystemExit(f"overview_guard.py: ffmpeg could not read the packets of {path} (exit {r.returncode})")
    return parse_packets(r.stdout)


def frames(path: Path):
    """Each decoded frame, RGB; SystemExit if ffmpeg does not exit 0 (a damaged or partial file)."""
    import ffpin  # media/ffpin.py: the pinned build only

    cmd = [ffpin.exe(), "-v", "error", "-i", str(path), "-f", "rawvideo", "-pix_fmt", "rgb24", "-"]
    p = subprocess.Popen(cmd, stdout=subprocess.PIPE)
    size = W * H * 3
    while True:
        b = p.stdout.read(size)
        if len(b) < size:
            break
        yield np.frombuffer(b, np.uint8).reshape(H, W, 3)
    if p.wait() != 0:
        raise SystemExit(f"overview_guard.py: ffmpeg could not decode all of {path} (exit {p.returncode})")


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
    import ffpin

    scene_total, spans = flight_frames(json.loads(a.data.read_text(encoding="utf-8")))
    skip = np.zeros(EXPECTED_FRAMES, bool)
    for f0, f1, _ in spans:
        skip[f0:f1] = True
    h2 = json.loads(a.two_hashes.read_text(encoding="utf-8"))["frames"]
    h3 = json.loads(a.three_hashes.read_text(encoding="utf-8"))["frames"]
    streams = {"two": probe(a.two), "three": probe(a.three)}
    faults = [f"{k}: {f}" for k, p in streams.items() for f in stream_faults(p)]
    faults += [f"{k}: {f}" for k, path in (("two", a.two), ("three", a.three)) for f in packet_faults(*packets(path))]
    composed = [k for k in range(min(len(h2), len(h3), EXPECTED_FRAMES)) if not skip[k] and h2[k] != h3[k]]
    encoded, compared, n2, n3 = [], 0, 0, 0
    for n, (x, y) in enumerate(itertools.zip_longest(frames(a.two), frames(a.three))):
        n2 += x is not None
        n3 += y is not None
        if x is None or y is None or n >= EXPECTED_FRAMES or skip[n]:
            continue
        compared += 1
        if not np.array_equal(x, y):
            encoded.append((n, round(block_score(x, y), 3)))
    counts = {"expected": EXPECTED_FRAMES, "scene_list": scene_total, "two_hashes": len(h2),
              "three_hashes": len(h3), "two_decoded": n2, "three_decoded": n3}
    faults += [f"{k} {v}, not {EXPECTED_FRAMES}" for k, v in counts.items() if v != EXPECTED_FRAMES]
    ok = not composed and not encoded and not faults
    worst = max(encoded, key=lambda e: e[1], default=(-1, 0.0))
    res = {"pass": ok, "ffmpeg": ffpin.version(), "frame_counts": counts, "streams": streams, "faults": faults,
           "flight_scenes": [list(s) for s in spans], "frames_compared": compared,
           "composed_frames_differing": len(composed), "composed_first": composed[:10],
           "encoded_frames_differing": len(encoded), "encoded_first": encoded[:20],
           "largest_block_diff": worst[1], "largest_at_frame": worst[0],
           "largest_at_s": round(worst[0] / FPS, 3) if worst[0] >= 0 else None}
    if a.out:
        a.out.write_text(json.dumps(res, indent=1) + "\n")
    first = [f"{k} at {k / FPS:.2f} s" for k in sorted({*composed[:5], *(e[0] for e in encoded[:5])})[:5]]
    print(f"overview_guard.py: {compared} frames outside the flight scenes; differing as composed: "
          f"{len(composed)}, as encoded: {len(encoded)}"
          + (f" (first: {', '.join(first)}; largest 8x8 block difference {worst[1]:.2f} at frame {worst[0]})"
             if first else "")
          + (f"; {'; '.join(faults)}" if faults else "")
          + f"; ffmpeg {ffpin.version()}: {'pass' if ok else 'FAIL'}", file=sys.stderr)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
