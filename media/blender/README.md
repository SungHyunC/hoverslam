# media/blender: the crosswind landing in 3D

A Blender remake of the overview video's crosswind flight (sil-precision's
`precision_crosswind`, seed 1: LP-1 to TP-1 in a 6 m/s mean crosswind with Dryden turbulence): one hero clip, four stills
and a contact sheet. The vehicle is an original model at the simulator's scale. Every motion in
the picture is the simulator's own log, resampled to the video's frames: nothing is keyed by
hand, simulated by Blender or smoothed.

## Regenerate

```
media/blender/make_3d.sh [--port-base 37000] [--samples 48] [--still-samples 512] [--skip-build]
                         [--out DIR] [--skip-render]
```

On Linux or WSL, with the repository's prerequisites ([docs/dev-setup.md](../../docs/dev-setup.md))
and Blender 5.2: `$BLENDER` if set, else `blender` on `PATH`, else the newest
`C:\Program Files\Blender Foundation\Blender *\blender.exe` seen from WSL. Every Blender step
(`build.py`, `check.py`, `render.py`) first lowers its own priority (below normal on Windows,
`nice 10` elsewhere; `scene.below_normal_priority`). `--skip-render` stops after `check.py`. Caches go under `$MEDIA_CACHE`
(default `~/.cache/hoverslam-3d`); outputs go to `media/blender/out/`, which is git-ignored:

```
out/
  hoverslam-3d-crosswind.mp4          1920x1080, 30 fps, H.264 yuv420p, faststart, no audio
  hoverslam-3d-vehicle-on-pad.png     the four stills (Cycles, 512 samples)
  hoverslam-3d-engine-and-gimbal.png
  hoverslam-3d-leg-and-footpad.png
  hoverslam-3d-in-flight.png
  hoverslam-3d-contact-sheet.png      12 frames across the flight
  check.json                          the fidelity check's numbers (below)
  flight/  scene.blend  frames/  stills/   intermediates
```

The steps:

| Step | File | What it does |
|---|---|---|
| Flights | `tools/sil/hs_sil.py` | flies the crosswind case twice, plain and with `hs-sim --render-export`, and fails unless the two `truth.csv` are byte-identical |
| Scene | `build.py` | builds the vehicle (`rocket.py`), the site and effects (`scene.py`) and keys every moving part at every frame from the logs (`flight.py`) |
| Check | `check.py` | evaluates the scene as the renderer does and compares it with the logs; any failure stops the run |
| Pictures | `render.py` | the clip's frames (each frame from the camera `cut.py` names) and the stills |
| Compose | `compose.py` | title, HUD and source line around the pictures; H.264 encode; contact sheet |

What CI covers: the `media 3D (pure Python)` job runs `test_flight.py` (`python3 -m unittest
discover -s media/blender -p 'test_*.py'`): the log reader, resampling, quaternion code, the HUD's
derived values, the cut and its captions. It does not run Blender. Its convention tests check
Python's side only: the world mapping is an identity function, and the gimbal test uses a Python
re-implementation of Blender's Euler XYZ. The Blender side (what the scene actually evaluates to)
is checked locally by `check.py`, which `make_3d.sh` runs before any picture; the last local
result is under "Last local check" below.

## What drives the picture

| In the picture | From |
|---|---|
| Vehicle position and attitude | `truth.csv` (100 Hz): position lerped, attitude slerped to each frame's time, quaternion sign kept continuous |
| Engine gimbal (ring about body y, engine about the ring's x) | `truth.csv` `gimbal_x_rad`, `gimbal_y_rad`, plus the run's thrust misalignment from `render_geometry.json` |
| Plume length, brightness and light | `truth.csv` `thrust_n` (fraction of maximum thrust) |
| Leg stroke | `render.csv` `leg_compression_i_m` (the contact model's spring compression) |
| Windsocks, dust drift | `truth.csv` `wind_x/y_mps` |
| HUD | mode and speed from `truth.csv`; gear height (lowest footpad as drawn: the exported contact points raised by the logged leg compression; `truth.csv`'s `altitude_m` is the base centre, about 1 cm below the pad on loaded legs); thrust as a share of 20 kN, shown as "cut-off" once `engine_on_cmd` is 0 while it tails off through the engine's lag, and "off" before launch; distance from the base centre to TP-1; wind at the vehicle (steady 6 m/s plus turbulence; the windsocks show this same wind, not the wind at the masts) |

`hs-sim --render-export DIR` is opt-in and read-only: it writes `DIR/render.csv` (per logged
tick: aerodynamic force, contact force, thrust direction in body axes, each leg's compression)
and `DIR/render_geometry.json` (leg contact points, base, nose and gimbal point in body axes after
the run's CoM offset, the thrust misalignment, the contact model's constants). The test
`render_export_changes_nothing` (sim/tests/cli.rs) flies the same case with and without it and
requires a byte-identical `truth.csv` and the same summary; `render_force_split_matches_loads`
(sim/src/dynamics.rs) checks that the exported forces add up, bit for bit, to the forces the
integrator uses.

Playback is real time: video frame k shows mission elapsed time 1.0 s + k/30 (Blender frame
k + 30), so the video clock, the HUD's T+ and the simulator's time agree in every shot. The clip
is 1,077 flight frames (T+1.00 to T+36.87, the last truth row) plus a 60-frame (2 s) hold with
the clock stopped ("still: the simulation has ended" on screen): 1,137 frames. The scene keys
1,107 Blender frames (0 to 1,106); frames 0 to 29 are pre-roll, not in the clip.

Every frame's source line names the command that made the files: `media/blender/make_3d.sh` at
a commit, whose flight step is `tools/sil/hs_sil.py` with `precision_crosswind`, seed 1, and
`hs-sim --render-export`.

## Conventions

- World: the simulator's ENU (x east, y north, z up), metres, origin at LP-1's center. Blender's
  world is the same frame, 1 Blender unit = 1 m, so the mapping is the identity
  (`flight.to_blender_vec`, `to_blender_quat`). That the built scene is not mirrored is asserted
  in Blender by `check.py`'s properness block (below), not by the Python tests.
- Body: origin at the CoM, +z toward the nose; attitude is Hamilton `(w, x, y, z)`, body to
  world. The thrust line is `Ry(dy) Rx(dx) e_z` ([docs/icd.md](../../docs/icd.md)); Blender's XYZ
  Euler on the ring (y) and engine (x) children gives the same matrix (tested).
- Hierarchy (`rocket.py`): `HS_vehicle` (location = CoM, rotation = attitude) > `HS_structure`
  (offset by the run's CoM dispersion) > `HS_gimbal_ring` > `HS_engine` > `HS_nozzle_exit`;
  `HS_foot_i` at leg i's contact point plus its stroke, with `HS_footpad_i` (origin at its lowest
  point), `HS_strut_i` and `HS_piston_i`.

## Geometry

From `config/vehicle.toml` (and checked against the run's `render_geometry.json` by
`flight.check_geometry` before anything is built): length 6.0 m, diameter 1.2 m, base 3.0 m
below the CoM, four legs at 45° + k·90° on a 1.5 m footprint radius at the base plane, gimbal
pivot 2.5 m below the CoM. `check.py` measures the built model: length and tank radius within
1 mm. Pads, their landing zones and positions are `config/site.toml`'s.

Visual only (`rocket.VISUAL_ONLY`): every other dimension of the airframe, engine and legs; the
section breaks, seams, raceway, lines, panels and wordmark; the engine size (sized for 20 kN at
2 MPa, area ratio about 5); the gimbal actuators' layout; level footpads on a ball joint and the
leg's hinge and brace layout; GNSS patches on the nose at the simulator's antenna azimuths and
heights (its phase centres sit 7-8 cm inboard of the skin); altimeter housings under the aft
skirt at units B and C (unit A's mount is on the axis, inside the engine, so its housing is drawn
at azimuth 240°). The plume, its light and the dust are illustrative: their size and brightness
follow the logged thrust and height, their shape does not come from any model. The site's
props (container, van, light towers, barriers, rocks) and the terrain are scenery.

## Fidelity check

`check.py` evaluates the scene through Blender's depsgraph (constraints and parenting included)
at all 1,107 Blender frames (the clip's 1,077 flight frames and 30 pre-roll frames). Each row
says whether it is independent of the code that wrote the keys, or self-consistency only
(it proves the keys, parenting and constraints were applied, not that the convention is right).

| Check | Limit | Kind | What it proves |
|---|---|---|---|
| Pose at the 369 frames on a truth row (Blender frames 0 to 1,104 in steps of 3) against the raw CSV row: position, the three body axes through a Hamilton matrix written in `check.py`, the nozzle axis against `render.csv`'s `thrust_dir` | 1 mm, 0.01° | independent (no `flight.py`, no interpolation) | the drawn pose and thrust line are the simulator's, quaternion convention included |
| Pose at all frames against `flight.sample` (lerp, slerp) | 1 mm, 0.01° | self-consistency | the in-between frames hold the resampled values |
| Nozzle axis at all frames: Rust's `thrust_dir` rotated by the truth attitude | 0.01° | independent of the keys (gimbal angles are keyed, `thrust_dir` is Rust's own) | the gimbal hierarchy reproduces the ICD thrust line |
| Properness: vehicle matrix determinant +1 at every frame; every camera's determinant +1; pad labels determinant +1, faces +Z, text +X along LP-1 to TP-1; TP-1's bearing from LP-1 in the Blender pads, in the raw truth (first to last row) and in the rendered vehicle path, against the scenario's target pad in `config/site.toml` (53.13°); TP-1 on the side of LP-1 in CAM_wide that a right-handed camera at its position must see | 1e-4, 0.5° | independent | the world is not mirrored or axis-swapped: any mirror flips a determinant, a bearing or the pads' left-right order. Its own controls mirror the built world in x and in y; each must fail at least one assertion (they fail 8 and 9 of 12) |
| Footpad lowest point vs the simulator's leg tip height, at first contact and at rest on LP-1 and TP-1; never more than 1 cm below the pad | 1 cm | independent (tip from the exported contact points and truth attitude, footpad from the evaluated mesh) | the legs touch where the simulator's contact model touches |
| Dynamics: m·a of the rendered path vs thrust along the rendered nozzle + gravity + logged aero and contact forces | log floor + 0.005 m/s² RMS | independent (physics) | the drawn motion is explained by the drawn thrust |
| Dynamics controls, each one-sided: path mirrored in x, path with x and y swapped, nozzle mirrored in x, attitude conjugated | over 5x the rendered RMS | | the dynamics check detects a path/nozzle inconsistency |
| Joint mirror controls (path and nozzle mirrored together in x, in y, swapped): reported only | none | | not relied on: with path and nozzle mirrored together only the logged drag stays unmirrored, so how far these rise above the floor depends on the flight (east-west, about 0.0045 m/s² on this one, below the 0.005 limit). Handedness is the properness row's job |
| Windsock heading vs logged wind | 0.5° | self-consistency (same `atan2` as the keys) | the socks were keyed |
| Dust puff centroid drift vs the logged wind integral | 2° | self-consistency (same `wind_integral` as the keys) | the puffs were keyed |
| Length (base plane to nose tip) and tank shell radius vs `config/vehicle.toml` | 1 mm | independent (measured on the evaluated mesh) | the model is at the simulator's scale |

Why these limits: a pixel is 8 mm at the pad camera (50 mm lens, 22.6 m) and about 1 mm in the
engine and leg stills (2 m away); 1 mm at the nose, 3 m from the CoM, is 0.02°; the leg spring
compresses about 1 cm at rest. The dynamics floor is the same 1/30 s kernel run on the logs
themselves (100 Hz samples of a 1 kHz integration).

## Last local check

`check.py` at 574de3e on the scene `build.py` made from precision_crosswind seed 1 (truth.csv
sha256 da52e718…77d2), run locally with Blender 5.2.2. Rerun it with
`media/blender/make_3d.sh --skip-render`; it writes `out/check.json`.

| Check | Result | Limit |
|---|---|---|
| Independent pose, 369 frames on truth rows: position / body axes / nozzle axis | 2e-06 m / 3.9e-06° / 4.7e-06° | 1 mm / 0.01° / 0.01° |
| Properness: 12 assertions on the built scene | all pass | all |
| Properness controls: world mirrored in x / in y | 8 / 9 of 12 assertions fail | at least 1 each |
| Bearing of TP-1 from LP-1: pads / raw truth / rendered path (scenario: 53.13°) | 53.13° / 53.09° / 53.09° | ±0.5° |
| Pose at all 1,107 frames vs flight.sample (self-consistency): position / attitude | 2.1e-06 m / 5e-06° | 1 mm / 0.01° |
| Nozzle axis at all frames vs render.csv thrust_dir | 1.7e-05° | 0.01° |
| Footpad vs leg tip: first contact / rest LP-1 / rest TP-1 / lowest below pad | 1.3e-07 / 3.4e-07 / 3.5e-07 / 3.5e-07 m | 1 cm |
| Dynamics RMS: rendered / floor from the logs | 0.042367 / 0.042367 m/s² | floor + 0.005 |
| One-sided controls: path x-mirror / x-y swap / nozzle x-mirror / attitude conjugated | 1.664 / 0.328 / 1.665 / 1.896 m/s² | over 5x rendered |
| Joint controls (reported only), excess over floor: mirror x / mirror y / swap | 0.0045 / 0.0188 / 0.0153 m/s² | none |
| Windsock / dust drift (self-consistency) | 4.5e-06° / 0.006° | 0.5° / 2° |
| Length / tank radius | 6.0000 m / 0.6000 m | 6.0 / 0.6 m ± 1 mm |
