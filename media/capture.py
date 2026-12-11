#!/usr/bin/env python3
"""Captures the real ground-station dashboard while it replays a real SIL flight.

For each view: `hs-ground replay <recording> --speed 4x --exit-at-end --start-delay 6` (the
recording `hs-ground live` made of the real-time flight, media/fly.py), headless Chromium
(Playwright) at 1920x1080, the page scrolled to the view's panel under the dashboard's sticky
header, one screenshot as often as the browser allows from the first MET to the end of the
replay. The frames are laid on a 30 fps timeline by their wall-clock time (each output frame
shows the newest screenshot), a label in the corner says it is a 4x replay, and ffmpeg
writes a H.264 clip. The last frame is also kept as a still.

  gs-crosswind   rt-crosswind, the top of the page: charts, mode timeline, divert map
  gs-s7          rt-s7, the Sensors panel with the events and the link
  gs-x1          rt-x1, the Voter panel
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont
from playwright.sync_api import sync_playwright

sys.path.insert(0, str(Path(__file__).resolve().parent))
import style  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
SPEED = 4
START_DELAY = 6.0

# name: (flight, scroll anchor: CSS selector or None for the top, pixels kept above it, page zoom)
VIEWS = {
    "gs-crosswind": ("rt-crosswind", None, 0, 0.82),
    "gs-s7": ("rt-s7", "#sensors-panel", 62, 1.0),
    "gs-x1": ("rt-x1", "#voter-panel", 62, 1.0),
}


def label(img: Image.Image, text: str) -> Image.Image:
    d = ImageDraw.Draw(img)
    f = ImageFont.truetype(style.FONT_BOLD, 26)
    w = d.textlength(text, font=f)
    x, y = style.W - w - 36, style.H - 62
    d.rounded_rectangle((x - 16, y - 10, x + w + 16, y + 40), radius=8, fill=(22, 25, 30), outline=(90, 98, 110))
    d.text((x, y), text, font=f, fill=(239, 239, 239))
    return img


def capture(name: str, work: Path, out: Path, port_base: int, ground: Path) -> dict:
    flight, anchor, above, zoom = VIEWS[name]
    rec = sorted((work / "flights" / flight / "rec").glob("*.hsrec"))[0]
    fdir = work / "capture" / name
    fdir.mkdir(parents=True, exist_ok=True)
    for old in fdir.glob("*.jpg"):
        old.unlink()
    log = open(fdir / "replay.log", "wb")
    url = f"http://127.0.0.1:{port_base + 180}/"
    stamps: list[float] = []
    rp = None
    try:
        with sync_playwright() as pw:
            # The browser is up before the replay starts, so the capture begins at T+0.
            b = pw.chromium.launch()
            pg = b.new_page(viewport={"width": style.W, "height": style.H}, locale="en-US", timezone_id="UTC")
            pg.goto("about:blank")
            rp = subprocess.Popen([str(ground), "replay", str(rec), "--speed", f"{SPEED}x", "--exit-at-end",
                                   "--start-delay", str(START_DELAY), "--port-base", str(port_base)],
                                  cwd=ROOT, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            for tries in range(100):
                try:
                    pg.goto(url)
                    break
                except Exception as e:
                    if tries == 99:
                        raise RuntimeError(f"the dashboard at {url} did not load in 100 tries (see {fdir / 'replay.log'})") from e
                    pg.wait_for_timeout(100)
            if zoom != 1.0:
                pg.evaluate(f"() => {{ document.body.style.zoom = '{zoom}'; }}")
            # The first MET: the replay has begun.
            pg.wait_for_function("() => /MET\\s*[0-9]/.test(document.querySelector('header')?.innerText || '')",
                                 timeout=int((START_DELAY + 20) * 1000))
            scroll = ("() => { const e = document.querySelector(%r); if (e) window.scrollTo(0, "
                      "e.getBoundingClientRect().top + window.scrollY - %d); }" % (anchor, above)) if anchor else \
                "() => window.scrollTo(0, 0)"
            t0 = time.monotonic()
            k = 0
            end = None
            while True:
                pg.evaluate(scroll)
                png = pg.screenshot(type="jpeg", quality=92)
                stamps.append(time.monotonic() - t0)
                (fdir / f"f{k:05d}.jpg").write_bytes(png)
                k += 1
                if end is None and rp.poll() is not None:
                    end = time.monotonic()
                if end is not None and time.monotonic() - end > 1.0:
                    break
                if time.monotonic() - t0 > 120:
                    raise RuntimeError("replay did not end")
            b.close()
    finally:
        if rp is not None and rp.poll() is None:
            os.killpg(rp.pid, signal.SIGINT)
            try:
                rp.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(rp.pid, signal.SIGKILL)
                rp.wait()
        log.close()
    # A constant 30 fps timeline: each output frame shows the newest screenshot.
    n_out = int(stamps[-1] * style.FPS) + 1
    out.mkdir(parents=True, exist_ok=True)
    clip = out / "clips" / f"{name}.mp4"
    clip.parent.mkdir(parents=True, exist_ok=True)
    import ffpin  # media/ffpin.py: the pinned build only
    cmd = [ffpin.exe(), "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
           "-s", f"{style.W}x{style.H}", "-r", str(style.FPS), "-i", "-", "-c:v", "libx264", "-preset", "medium",
           "-crf", "23", "-pix_fmt", "yuv420p", "-movflags", "+faststart", "-map_metadata", "-1", str(clip)]
    p = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    j, cur, cur_i = 0, None, -1
    text = f"ground station replay · {SPEED}× real time"
    for f in range(n_out):
        t = f / style.FPS
        while j + 1 < len(stamps) and stamps[j + 1] <= t:
            j += 1
        if j != cur_i:
            cur = label(Image.open(fdir / f"f{j:05d}.jpg").convert("RGB"), text)
            cur_i = j
        p.stdin.write(cur.tobytes())
    p.stdin.close()
    if p.wait() != 0:
        raise RuntimeError("ffmpeg failed")
    still = out / "stills" / f"{name}.png"
    still.parent.mkdir(parents=True, exist_ok=True)
    Image.open(fdir / f"f{len(stamps) - 1:05d}.jpg").convert("RGB").save(still, optimize=True)
    return {"recording_of": flight, "screenshots": len(stamps), "seconds": n_out / style.FPS,
            "mean_fps": round(len(stamps) / stamps[-1], 1), "speed": SPEED}


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--work", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--port-base", type=int, default=31200)
    ap.add_argument("--only", default="")
    a = ap.parse_args()
    ground = Path(os.environ["CARGO_TARGET_DIR"]) / "release" / "hs-ground"
    only = set(filter(None, a.only.split(",")))
    for name in VIEWS:
        if only and name not in only:
            continue
        print(f"capture.py: {name}", file=sys.stderr)
        meta = capture(name, a.work, a.out, a.port_base, ground)
        (a.work / f"{name}.json").write_text(json.dumps(meta, indent=2) + "\n")
        print(json.dumps(meta), file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
