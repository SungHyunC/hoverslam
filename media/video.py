#!/usr/bin/env python3
"""The overview video: hoverslam-overview.mp4 (1920x1080, 30 fps, H.264, no audio), its captions
burned in and also written as hoverslam-overview.vtt, and storyboard.md, all from one scene list.

Every number a caption says is looked up in data.json by key (`V(key)`), and the storyboard lists
each key's source. The picture is the clips and stills already in <out>, scaled into the upper part
of the frame; captions sit below it, on the plain surface, so they never cover a chart or a render's
telemetry strip."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import subprocess
import sys
import tempfile
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ffpin  # noqa: E402  (the pinned ffmpeg: imageio-ffmpeg's own build)
import stills  # noqa: E402
import style  # noqa: E402

FPS = style.FPS
W, H = style.W, style.H
# The picture area: 83.5 % of the frame, centred horizontally, near the top.
PW, PH = 1604, 902
PX, PY = (W - PW) // 2, 12
# Captions: at most 2 lines of at most 42 characters, centred in the band below the picture,
# whose bottom (1026 px) stays inside the 5 % bottom safe margin.
CAP_MAX_CHARS, CAP_MAX_LINES = 42, 2
CAP_FONT = 38
CAP_LINE = 48
CAP_TOP, CAP_BOTTOM = PY + PH + 8, H - 54
FADE = 8  # frames through the surface colour at each scene boundary

SURFACE = np.array(stills.rgb(style.SURFACE), dtype=np.uint8)

# The flight shots: the 2D renders (media/render.py) or their 3D remakes (media/blender,
# make_3d.sh's hoverslam-3d-<flight>-2x.mp4, copied to clips/3d-<flight>-2x.mp4): the same
# flights over the same spans at the same 2x speed, so every scene, timing and caption is kept.
FLIGHT_SHOTS = "2d"


def flight_clip(name: str) -> str:
    return f"clips/render-{name}.mp4" if FLIGHT_SHOTS == "2d" else f"clips/3d-{name}-2x.mp4"


class Values:
    """data.json's values; records which keys the current scene used."""

    def __init__(self, data: dict):
        self.v = data["values"]
        self.used: list[str] = []

    def __call__(self, key: str, fmt: str = "{}") -> str:
        if key not in self.v:
            raise KeyError(f"video.py: {key} is not in data.json")
        if key not in self.used:
            self.used.append(key)
        return fmt.format(self.v[key]["value"])

    def raw(self, key: str):
        self(key)
        return self.v[key]["value"]

    def take(self) -> list[str]:
        u, self.used = self.used, []
        return u


@dataclass
class Scene:
    title: str
    visual: str               # a path under <out>: an .mp4 clip or a .png still, or "caught:<i>"
    dur: float                # seconds
    captions: list[tuple[float, float, str]]   # (start, end) within the scene, text with \n
    keys: list[str] = field(default_factory=list)
    clip_start: float = 0.0   # seconds into the clip
    note: str = ""


def scene_length_faults(S: list[Scene]) -> list[str]:
    """Each scene that does not last a whole number of milliseconds. The scenes are encoded one by
    one and joined by the concat demuxer, which starts each at the previous one's MP4 duration,
    stored in milliseconds: a scene of a fraction of a millisecond (at 30 fps, a frame count that
    is not a multiple of 3) starts the next one up to 10 ticks of 1/15360 s late, and
    overview_guard.py's packet check fails the cut."""
    bad = []
    for k, s in enumerate(S):
        n = int(round(s.dur * FPS))
        if (n * 1000) % FPS:
            bad.append(f"scene {k} ({s.title}): {n} frames, {n * 1000 / FPS:.3f} ms")
    return bad


def scenes(V: Values) -> list[Scene]:
    S: list[Scene] = []

    def add(title, visual, dur, caps, **kw):
        s = Scene(title, visual, dur, caps, **kw)
        s.keys = V.take()
        S.append(s)

    add("Title", "stills/title.png", 5.0,
        [(0.4, 5.0, "hoverslam: flight software for a\npropulsive landing, tested in simulation")])

    V("nav.states")
    add("What it is", "stills/architecture.png", 16.0, [
        (0.0, 4.0, f"A Rust 6-DoF simulator at {V.raw('arch.sim_rate_hz') // 1000} kHz is the\nclock master, in lockstep with fsw"),
        (4.0, 8.0, f"Flight software: C++20 at {V('arch.fsw_rate_hz')} Hz,\nwith no allocation in flight"),
        (8.0, 12.0, f"Navigation: a {V('nav.states')}-state EKF, bit-identical\nin C++, Rust and Python"),
        (12.0, 16.0, "A Rust voter for triplex fsw, and a Rust\nground station with a TS dashboard"),
    ])

    cw = [r for r in V.raw("stage2.scenarios") if r["scenario"].startswith("Crosswind")][0]
    add("Precision landing in wind", flight_clip("crosswind"), 18.0, [
        (0.0, 4.5, f"Crosswind, seed 1: lift off from LP-1,\ndivert {V('stage2.divert_m')} m and land on TP-1"),
        (4.5, 9.0, "The wind blows across the divert;\nfsw sees only sensor packets"),
        (9.0, 13.5, f"It lands {V('flight.crosswind.truth_miss_m')} m from the pad centre,\n"
                    f"touching down at {V('flight.crosswind.touchdown_down_mps')} m/s"),
        (13.5, 18.0, f"Stage 2: all {cw['passed']} crosswind seeds land,\n"
                     f"median {cw['truth_median_m']:.2f} m, worst {cw['truth_max_m']:.2f} m off"),
    ])
    add("Precision landing: the ground station", "clips/gs-crosswind.mp4", 10.0, [
        (0.0, 5.0, "The same flight on the ground station,\nreplayed from its recording"),
        (5.0, 10.0, "Recorded live, replayed here at 4x\nreal time in the real dashboard"),
    ])

    s7_lat = V("flight.s7.latency_s", "{:.1f}")
    ramp = V("latency.S7.fault")  # "receiver ramp over 20 s"
    # "this flight lands on target", below
    if V.raw("flight.s7.class") != "ON_TARGET":
        raise SystemExit(f"video.py: flight.s7.class is {V.raw('flight.s7.class')!r}, not ON_TARGET")
    add("A sensor unit fails (S7)", flight_clip("s7"), 13.0, [
        (0.0, 4.5, f"Case S7: one of three GNSS receivers\nramps away over {ramp.split(' over ')[1]}"),
        (4.5, 9.0, f"fsw isolates it {s7_lat} s after onset\nand flies on with the other two"),
        (9.0, 13.0, f"Over the campaign: median {V('latency.S7.median_s', '{:.1f}')} s,\n"
                    f"worst {V('latency.S7.max_s', '{:.1f}')} s; this flight lands on target"),
    ], note="S7 seed 1, measurement management on")
    V("flight.s7.onset_met_s")
    V("flight.s7.isolation_met_s")
    S[-1].keys += V.take()
    add("A sensor unit fails: the ground station", "clips/gs-s7.mp4", 10.0, [
        (0.0, 10.0, "The ground station's sensor view: the\nreceiver's test statistic, then isolation"),
    ])
    crash_s = V.raw("flight.x1.crash_tick") // 1000
    # "the flight is the simplex flight, bit for bit", below
    if V.raw("flight.x1.truth_identical") is not True:
        raise SystemExit("video.py: flight.x1.truth_identical is not true: X1 is not the simplex flight")
    add("A replica fails (X1)", flight_clip("x1"), 12.0, [
        (0.0, 6.0, f"Triplex: three fsw replicas, voted bit\nfor bit every cycle; B crashes at {crash_s} s"),
        (6.0, 12.0, "The voter isolates B; the flight is the\nsimplex flight, bit for bit"),
    ], note="X1 seed 1, simplex seed 1 drawn under it" if FLIGHT_SHOTS == "2d" else
        "X1 seed 1; its strip compares its truth.csv with simplex seed 1's")
    add("A replica fails: the ground station", "clips/gs-x1.mp4", 9.0, [
        (0.0, 9.0, "The ground station's voter view marks\nreplica B isolated, A and C agreeing"),
    ])

    camp = ["fdir_sensor_faults", "fdir_second_fault", "fdir_relay_faults", "fdir_control",
            "fdir_common_drift", "fdir_pad", "triplex"]
    total = sum(V.raw(f"stage3.{c}.flights") for c in camp)
    safe = sum(V.raw(f"stage3.{c}.safe") for c in camp)
    if not total == V.raw("stage3.flights_weekly") == safe:  # "every one is safe", below
        raise SystemExit(f"video.py: {safe} safe of {total} flights")
    add("Results: the weekly Monte Carlo", "charts/01-campaigns.png", 10.0, [
        (0.0, 5.0, f"The weekly run: {total:,} flights in {len(camp)}\ncampaigns, and every one is safe"),
        (5.0, 10.0, "Each clears its gate"),
    ])
    h = [r["safe"] for r in V.raw("relay.history")]
    add("Results: relay faults over time", "charts/02-relay-history.png", 8.0, [
        (0.0, 8.0, f"Relay faults: {h[0]} safe of 1000 in stage 2,\nthen {h[1]}, then {h[2]} of {h[2]}"),
    ])
    add("Results: cycle times", "charts/05-voter-overhead.png", 9.0, [
        (0.0, 4.5, f"The voter adds a median {V('voter.added_median_us')} µs to a\n"
                   f"{V.raw('voter.frame_us') // 1000} ms cycle; 99th percentile {V('voter.added_p99_us')} µs"),
        (4.5, 9.0, f"fsw's worst cycle with management on:\n"
                   f"{V('fsw.worst_cycle_managed_us')} µs of its {V('fsw.cycle_budget_ms')} ms budget"),
    ])

    V.raw("caught.fdir10_late_s")  # the two late flights, which the first card's "two" counts
    caught = [
        lambda: (f"FDIR-10's {V('drift.fdir10_limit_s')} s had about {V('caught.fdir10_margin_s')} s of margin;\n"
                 f"{V('caught.fdir10_dispersed_flights')} flights found two past it, all safe"),
        lambda: ("An unbounded rule turned one height fault\n"
                 f"into a {'-'.join(str(x) for x in V.raw('caught.lower_height_impact_mps'))} m/s impact; it is bounded now"),
        lambda: "A bit flip landed on a word rewritten\nevery cycle: a test that tested nothing",
        lambda: (f"A slow CRC check lost events on CI's\n{V('caught.socket_buffer_kb')} KB buffer; "
                 f"a {V('caught.local_socket_buffer_mb')} MB buffer hid it"),
    ]
    for i, c in enumerate(caught):
        add(f"What testing caught ({i + 1} of {len(caught)})", f"caught:{i}", 5.0, [(0.0, 5.0, c())])

    add("Close", "stills/close.png", 10.0, [
        (0.5, 5.5, f"{style.REPO_URL}"),
        (5.5, 10.0, "Every number here is from the README\nor the weekly run's records"),
    ])
    return S


def check_caption(text: str) -> None:
    lines = text.split("\n")
    if len(lines) > CAP_MAX_LINES or any(len(ln) > CAP_MAX_CHARS for ln in lines):
        raise ValueError(f"caption too long: {lines!r} ({[len(ln) for ln in lines]})")


def caption_layer(text: str) -> np.ndarray:
    """The caption band (rows CAP_TOP..CAP_BOTTOM) with the text drawn, RGB."""
    band = Image.new("RGB", (W, CAP_BOTTOM - CAP_TOP), tuple(SURFACE))
    d = ImageDraw.Draw(band)
    f = ImageFont.truetype(style.FONT, CAP_FONT)
    lines = text.split("\n")
    y = (band.height - CAP_LINE * len(lines)) // 2 + 2
    for ln in lines:
        tw = d.textlength(ln, font=f)
        d.text(((W - tw) / 2, y), ln, font=f, fill=(255, 255, 255))
        y += CAP_LINE
    return np.asarray(band)


class Source:
    """Frames of a scene's visual at the picture size, PW x PH, RGB uint8."""

    def __init__(self, out: Path, s: Scene):
        self.proc = None
        self.last = None
        if s.visual.startswith("caught:"):
            data = json.loads((out / "data.json").read_text(encoding="utf-8"))
            im = stills.caught_card(data, int(s.visual.split(":")[1]))
            self.last = np.asarray(im.resize((PW, PH), Image.LANCZOS))
        elif s.visual.endswith(".png"):
            im = Image.open(out / s.visual).convert("RGB")
            self.last = np.asarray(im.resize((PW, PH), Image.LANCZOS))
        else:
            cmd = [ffpin.exe(), "-v", "error", "-ss", f"{s.clip_start:.3f}",
                   "-t", f"{s.dur:.3f}", "-i", str(out / s.visual), "-vf", f"fps={FPS},scale={PW}:{PH}:flags=lanczos",
                   "-f", "rawvideo", "-pix_fmt", "rgb24", "-"]
            self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE)

    def frame(self) -> np.ndarray:
        if self.proc is not None:
            buf = self.proc.stdout.read(PW * PH * 3)
            if len(buf) == PW * PH * 3:
                self.last = np.frombuffer(buf, np.uint8).reshape(PH, PW, 3)
            else:  # the clip ended: hold its last frame
                self.close()
        return self.last

    def close(self):
        if self.proc is not None:
            self.proc.stdout.close()
            self.proc.wait()
            self.proc = None


def clip_seconds(path: Path) -> float:
    import imageio_ffmpeg

    ffpin.exe()  # count_frames_and_secs runs imageio-ffmpeg's ffmpeg: the pinned one only
    n, _ = imageio_ffmpeg.count_frames_and_secs(str(path))
    return n / FPS


def vtt_time(t: float) -> str:
    ms = int(round(t * 1000))
    return f"{ms // 3600000:02d}:{ms // 60000 % 60:02d}:{ms // 1000 % 60:02d}.{ms % 1000:03d}"


def write_vtt(S: list[Scene], path: Path) -> None:
    out, t0 = ["WEBVTT", ""], 0.0
    for s in S:
        for a, b, text in s.captions:
            out += [f"{vtt_time(t0 + a)} --> {vtt_time(t0 + b)}", text, ""]
        t0 += s.dur
    path.write_text("\n".join(out), encoding="utf-8", newline="\n")


def write_storyboard(S: list[Scene], data: dict, holds: dict, path: Path) -> None:
    vals = data["values"]
    total = sum(s.dur for s in S)
    L = ["# hoverslam overview: storyboard", "",
         f"`hoverslam-overview.mp4`: {total:.0f} s, 1920x1080, {FPS} fps, H.264, no audio. Captions are burned in "
         "and also in `hoverslam-overview.vtt`, with the same text and timing. Generated by `media/video.py` "
         "from the same scene list as the video; every number in a caption is a `data.json` key, listed with "
         "its source under the scene.", "",
         "The flights: crosswind seed 1 (stage-2 scenario `precision_crosswind`, measurement management off); "
         "S7 seed 1 (`sil_fdir.py`, the `precision_landing_managed` sequence, management on); X1 seed 1 "
         "(`sil_triplex.py`, `precision_landing`, triplex, with simplex seed 1). Each was also flown in real "
         "time with `hs-ground live` recording it; the real-time truth is byte-identical to the as-fast-as-"
         "possible flight rendered here (`flight.rt-*.truth_identical_to_afap` in data.json)."
         + ("" if FLIGHT_SHOTS == "2d" else
            " In this cut the three flight scenes are the 3D remakes (media/blender/make_3d.sh): the same flights "
            "flown again through the same runners with `hs-sim --render-export`, whose results are identical file "
            "for file (make_3d.sh's inert.json), shown at 2x over the spans the 2D renders showed."), "",
         f"Editing: each cut fades through the background colour over {FADE} frames; a clip shorter than its "
         "scene holds its last frame, and a longer one is cut at the scene's end, as the Visual column says.", "",
         "| # | Time | Scene | Visual | Captions |", "|---|---|---|---|---|"]
    t0 = 0.0
    for i, s in enumerate(S, 1):
        caps = "<br>".join(f"{vtt_time(t0 + a)[3:8]}-{vtt_time(t0 + b)[3:8]} “{c.replace(chr(10), ' / ')}”"
                           for a, b, c in s.captions)
        vis = s.visual if not s.visual.startswith("caught:") else "stills/what-testing-caught.png (one card highlighted)"
        if s.visual in holds:
            vis += f" ({holds[s.visual]})"
        if s.note:
            vis += f"; {s.note}"
        L.append(f"| {i} | {vtt_time(t0)[3:8]}-{vtt_time(t0 + s.dur)[3:8]} | {s.title} | `{vis}` | {caps} |")
        t0 += s.dur
    L += ["", "## Sources, by scene", ""]
    for i, s in enumerate(S, 1):
        if not s.keys:
            continue
        L.append(f"**{i}. {s.title}**")
        L.append("")
        for k in s.keys:
            v = vals[k]
            val = json.dumps(v["value"], ensure_ascii=False)
            if len(val) > 60:
                val = val[:57] + "..."
            L.append(f"- `{k}` = {val} {v['unit']}: {v['source']}")
        L.append("")
    L += ["## Not from data.json", "",
          "- The architecture's parts and links: the README's Architecture section.",
          "- The caught items' wording: the README's Stage 3, What testing caught (their numbers: the `caught.*` keys).",
          ("- Renders: the flights' truth.csv and fsw's event log; ground-station clips: the real dashboard "
           if FLIGHT_SHOTS == "2d" else
           "- 3D renders (media/blender/make_3d.sh, Blender Cycles): the flights' truth.csv and render export, "
           "the fault strips from fsw's events, hs-voter's summary and hs-ground export-csv; the vehicle's look, "
           "the plume and the dust are illustrative; ground-station clips: the real dashboard ")
          + "(ground/web) on `hs-ground replay` of the real-time recording, in headless Chromium.", ""]
    path.write_text("\n".join(L), encoding="utf-8", newline="\n")


X264 = ["-c:v", "libx264", "-preset", "slow"]


def encode_segment(path: Path, crf: int) -> subprocess.Popen:
    """An encoder for one scene: raw RGB frames on stdin, H.264 in its own MP4. Every scene of
    every cut uses these settings, so equal frames give an equal stream (x264 is deterministic for
    the same input, settings and machine)."""
    return subprocess.Popen(
        [ffpin.exe(), "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-an", *X264, "-crf", str(crf), "-pix_fmt", "yuv420p",
         "-map_metadata", "-1", str(path)], stdin=subprocess.PIPE)


def join_segments(segments: list[Path], mp4: Path, listing: Path, timeout: float = 600) -> None:
    """The scenes' MP4s joined in order by ffmpeg's concat demuxer, the streams copied, not
    re-encoded; faststart, no metadata but the title."""
    assert not any("'" in str(p) for p in segments), segments  # the listing quotes each path in '...'
    listing.write_text("".join(f"file '{p}'\n" for p in segments), encoding="utf-8")
    r = subprocess.run([ffpin.exe(), "-v", "error", "-y", "-f", "concat", "-safe", "0",
                        "-i", str(listing), "-c", "copy", "-movflags", "+faststart", "-map_metadata", "-1",
                        "-metadata", "title=hoverslam overview", str(mp4)], timeout=timeout)
    if r.returncode != 0:
        raise SystemExit("video.py: joining the scenes failed")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--crf", type=int, default=20)
    ap.add_argument("--plan-only", action="store_true", help="write the VTT and storyboard, no video")
    ap.add_argument("--frame-hashes", type=Path,
                    help="also write each composed frame's sha256, before encoding, as JSON (overview_3d.sh's guard)")
    ap.add_argument("--flight-shots", choices=("2d", "3d"), default="2d",
                    help="the flight scenes: the 2D renders, or the 3D clips in clips/3d-<flight>-2x.mp4")
    a = ap.parse_args()
    global FLIGHT_SHOTS
    FLIGHT_SHOTS = a.flight_shots
    data = json.loads((a.out / "data.json").read_text(encoding="utf-8"))
    V = Values(data)
    S = scenes(V)
    for s in S:
        for _, _, c in s.captions:
            check_caption(c)
        cs = [(x, y) for x, y, _ in s.captions]
        assert all(0 <= x < y <= s.dur + 1e-9 for x, y in cs), (s.title, cs)
        assert all(cs[i][1] <= cs[i + 1][0] + 1e-9 for i in range(len(cs) - 1)), (s.title, cs)
    total = sum(s.dur for s in S)
    assert 120 <= total <= 180, total
    bad = scene_length_faults(S)
    if bad:  # at plan time, so --plan-only fails in seconds, not the guard after the join
        raise SystemExit("video.py: every scene must last a whole number of milliseconds (a multiple of "
                         f"{FPS // math.gcd(FPS, 1000)} frames): " + "; ".join(bad))

    holds = {}
    for s in S:
        if s.visual.endswith(".mp4"):
            secs = clip_seconds(a.out / s.visual) - s.clip_start
            if secs + 1e-6 < s.dur:
                holds[s.visual] = f"{secs:.1f} s of clip, last frame held {s.dur - secs:.1f} s"
            elif secs > s.dur + 0.05:
                holds[s.visual] = f"first {s.dur:.1f} s of a {secs:.1f} s clip"

    write_vtt(S, a.out / "hoverslam-overview.vtt")
    write_storyboard(S, data, holds, a.out / "storyboard.md")
    print(f"video.py: {len(S)} scenes, {total:.1f} s; storyboard.md and the VTT written", file=sys.stderr)
    for k, v in holds.items():
        print(f"  {k}: {v}", file=sys.stderr)
    if a.plan_only:
        return 0

    mp4 = a.out / "hoverslam-overview.mp4"
    blank_band = np.broadcast_to(SURFACE, (CAP_BOTTOM - CAP_TOP, W, 3))
    frame = np.empty((H, W, 3), np.uint8)
    n_total = 0
    hashes: list[str] | None = [] if a.frame_hashes else None
    # Each scene is encoded on its own (encode_segment) and the segments are joined without
    # re-encoding (join_segments): a scene's encoded frames depend only on its own composed frames,
    # so two cuts that differ only in the flight scenes decode equal everywhere else, exactly.
    with tempfile.TemporaryDirectory(prefix="video-segments-") as tmp:
        segments = []
        for k, s in enumerate(S):
            seg = Path(tmp) / f"scene-{k:02d}.mp4"
            enc = encode_segment(seg, a.crf)
            src = Source(a.out, s)
            bands = [(int(round(x * FPS)), int(round(y * FPS)), caption_layer(c)) for x, y, c in s.captions]
            n = int(round(s.dur * FPS))
            for i in range(n):
                frame[:] = SURFACE
                frame[PY:PY + PH, PX:PX + PW] = src.frame()
                band = blank_band
                for x, y, bnd in bands:
                    if x <= i < y:
                        band = bnd
                frame[CAP_TOP:CAP_BOTTOM] = band
                j = min(i, n - 1 - i)
                if j < FADE:  # through the surface colour at each cut
                    w = (j + 1) / (FADE + 1)
                    out = (frame * w + SURFACE * (1 - w)).astype(np.uint8)
                else:
                    out = frame
                raw = out.tobytes()
                if hashes is not None:
                    hashes.append(hashlib.sha256(raw).hexdigest())
                enc.stdin.write(raw)
            src.close()
            enc.stdin.close()
            if enc.wait() != 0:
                raise SystemExit(f"video.py: ffmpeg failed on scene {k} ({s.title})")
            segments.append(seg)
            n_total += n
        join_segments(segments, mp4, Path(tmp) / "segments.txt")
    if hashes is not None:
        a.frame_hashes.write_text(json.dumps({"fps": FPS, "frames": hashes}) + "\n", encoding="utf-8")
    mb = mp4.stat().st_size / 1e6
    print(f"video.py: {mp4.name}, {n_total} frames ({n_total / FPS:.1f} s), {mb:.1f} MB", file=sys.stderr)
    if mb > 30:
        raise SystemExit("video.py: over 30 MB; raise --crf")
    return 0


if __name__ == "__main__":
    sys.exit(main())
