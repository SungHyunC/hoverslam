# media

The media that explains hoverslam: a 2.5-minute captioned overview video, and the charts and
stills for a slide deck. Everything is made from real SIL flights flown here, the real ground
station dashboard, and the records of the stage-3 weekly Monte Carlo run
([run 48340606695](https://github.com/SungHyunC/hoverslam/actions/runs/48340606695)). That run
ran on `cd73c97`, the #40 branch. The published overview, its poster and the three flight clips
on the slides are the 3D set ([3D](#3d), below), made at main `5358e0f`: `make_all.sh`, then
`blender/make_3d.sh` for each of the three flights, then `blender/overview_3d.sh`. The slides'
charts are from the earlier run at main `8233d1c`, the commit whose README they cite.
Nothing is drawn by hand. The captions' numbers, the cards' numbers and the
charts' data are keys in `data.json`, each with its source; a few labels in the drawing code
(the voter chart's note on its worst round trip, some chart titles, the architecture's
link labels) are the README's own words and numbers, typed in.

## Regenerate

On Linux (WSL 2 Ubuntu 24.04 was used), with the repository's own prerequisites
([docs/dev-setup.md](../docs/dev-setup.md): CMake, Ninja, a C++20 compiler, Rust, Python 3.12)
and these:

- [`gh`](https://cli.github.com/), signed in, to download the run's artifacts;
- `python3-venv` (stock Ubuntu has no `ensurepip`), `curl` and `xz-utils` (for Node.js);
- Chromium's system libraries for Playwright, once, with sudo:
  `sudo ~/.cache/hoverslam/media/venv/bin/python -m playwright install-deps chromium` after
  `setup.sh` (or the same under your `$MEDIA_CACHE`).

```sh
gh run download 48340606695 -D ~/hoverslam-run \
  -n campaign-fdir_sensor_faults -n campaign-fdir_second_fault -n campaign-fdir_relay_faults \
  -n campaign-fdir_control -n campaign-fdir_common_drift -n campaign-fdir_pad \
  -n campaign-triplex -n voter-overhead
media/make_all.sh --run-dir ~/hoverslam-run
```

Those 8 artifacts (about 27 MB) are all `data.py` reads; `make_all.sh` checks for each before
it flies anything.

GitHub keeps the run's artifacts for 90 days (until 2027-03-09); to rebuild after that, keep a
copy of the downloaded directory.

Most of the time goes to the 200 flights of the twin step (the common-drift campaign and each
flight's fault-free twin). Options:
`--port-base P` (default 30000; uses P to P+1599, so 1024 to 63936), `--jobs N` (1-4, default 4),
`--skip-setup`, `--skip-build`. Tools and builds go to `$MEDIA_CACHE` (default
`~/.cache/hoverslam/media`; the builds in `build/<key>/`, one per checkout, so two clones can share
the cache), outputs to `media/out/` (ignored by git).

| Step | Script | Makes |
|---|---|---|
| Pinned tools | `setup.sh` | Python venv (`requirements.txt`), Node.js, Playwright's Chromium |
| Builds | `build.sh` | hs-fsw (+ the fault relay, the nav replay), hs-sim, hs-ground, hs-voter, the dashboard |
| Flights | `fly.py` | crosswind seed 1, S7 seed 1, X1 seed 1 (+ simplex seed 1), each also flown in real time and recorded by `hs-ground live`; fails unless each real-time flight is the same flight |
| Twin flights | `scripts/drift-twins.sh` | FDIR-10's second clause, for the common-drift chart; required (`data.py --no-twins` builds without it, by hand only) |
| Renders | `render.py` | `clips/render-*.mp4`, `stills/render-*.png` |
| Captures | `capture.py` | `clips/gs-*.mp4`, `stills/gs-*.png`: the dashboard in headless Chromium, on `hs-ground replay` of the recordings |
| Numbers | `data.py` | `data.json`: every number, with its source, cross-checked against the README |
| Charts | `charts.py` | `charts/*.svg`, `charts/*.png` |
| Stills | `stills.py` | the architecture diagram, title, close and "what testing caught" cards |
| Video | `video.py` | `hoverslam-overview.mp4`, `hoverslam-overview.vtt`, `storyboard.md` |

## Pinned versions

| Tool | Version |
|---|---|
| Python packages | numpy 2.1.3, matplotlib 3.9.2, Pillow 11.0.0, Playwright 1.49.1, imageio-ffmpeg 0.5.1 |
| ffmpeg | 4.2.2 static, from imageio-ffmpeg 0.5.1 (libx264); `ffpin.py` refuses any other, and `IMAGEIO_FFMPEG_EXE` |
| Chromium | Playwright 1.49.1's headless shell (Chromium 131) |
| Node.js | v24.11.1 (for the dashboard build, `npm ci` against ground/web's lockfile) |
| Font | DejaVu Sans, as shipped in matplotlib 3.9.2 |
| Rust, C++ | the repository's own (`rust-toolchain.toml`, `Cargo.lock`, CMake) |

## Outputs

```
out/
  hoverslam-overview.mp4   1920x1080, 30 fps, H.264 yuv420p, faststart, no audio, captions burned in
                           (each scene encoded on its own, the scenes joined without re-encoding);
                           the cut with the 2D renders: the published overview is overview_3d.sh's
                           cut with the 3D shots (3D, below)
  hoverslam-overview.vtt   the same captions, same timing
  storyboard.md            scenes, timings, captions, and each caption number's source
  data.json                every number used, with its source
  charts/                  7 charts, SVG + 1920x1080 PNG
  stills/                  renders, dashboard screenshots, architecture, cards (1920x1080 PNG)
  clips/                   the clips the video uses (each under 10 MB)
```

Flights are shown at 2x real time (renders) and 4x (dashboard replays); each says so on
screen. Renders show the simulator's truth; the fault views add the ground station's own
telemetry export (`hs-ground export-csv`) of the same flight, flown in real time. Lockstep
makes the two pacings fly the same flight: `fly.py` fails unless each real-time truth is
byte-identical to the as-fast-as-possible one, and `video.py` checks the data behind its
"lands on target" and "bit for bit" captions before it draws them.

What is not data: the plume's length follows the true thrust, with a small flicker on top that
is cosmetic only (the 2D renders). In the 3D shots, which the published overview shows, more is
illustrative: the plume's shape and light, the dust, and the airframe dimensions other than the
simulator's (`rocket.VISUAL_ONLY`); [blender/README.md, Geometry](blender/README.md#geometry)
lists them. The S7 sensor chart clips the test statistic at 2.4× the threshold, as its
label says. The video's clip trims and last-frame holds are listed per scene in `storyboard.md`, and its
fades at each cut are described there.

Colours are the dataviz palette's dark categorical slots (blue `#338ced`, orange `#e76624`,
aqua `#00a888`) on `#16191e`, checked for colour-vision deficiency; series also differ by
label, position or line weight. Captions are at most 2 lines of 42 characters, white on the
plain background below the picture, inside the bottom safe area.

## 3D

The overview's three flights in 3D (Blender 5.2, Cycles): the crosswind landing (a hero clip,
four stills, a contact sheet), and the two fault flights, S7 (a GNSS receiver ramps away and fsw
isolates it) and X1 (a flight-software replica crashes and the voter isolates it). The vehicle
and its gimbal, legs and plume are driven by each flight's logs, in real time; for the fault
flights a strip under the picture shows, from the logs, when the fault came, what the software
did and when it did it. One command per flight regenerates them into `media/blender/out/`, and
one more cuts the overview with the 3D shots, the cut that is published:

```
media/blender/make_3d.sh --flight crosswind      # and --flight s7, --flight x1
media/blender/overview_3d.sh --published <mp4>    # after make_all.sh; <mp4>: the overview to compare with
```

The published set was made this way at main `5358e0f`; its before/after sheet compares it with
the 2D overview that was published before it. Of what these commands make, the site shows the
overview cut with the 3D shots, its poster and the three flight clips on the slides; the four
stills and the contact sheet are made but not published.

The 3D overview keeps every scene, caption and timing: its flight shots are the same flights over
the same spans at the same 2x speed (`video.py --flight-shots 3d` takes `clips/3d-<flight>-2x.mp4`
in place of `clips/render-<flight>.mp4`). `overview_3d.sh` cuts both versions from the same
`media/out` and fails unless their VTTs are equal byte for byte and every frame outside the three
flight scenes is the same in both. The ground-station scenes are not the same frames from one
run to the next: `make_all.sh` records them again from the real dashboard on every run, so they
show the same flight replayed, with the station's own clock, datagram counts and timings of that
run. The published overview's are those of the run at `5358e0f`.
[blender/README.md](blender/README.md) has the steps,
the frame conventions, which dimensions are the simulator's and which are visual only, what the
fault strip draws from which log, and the fidelity check's limits and last results.
