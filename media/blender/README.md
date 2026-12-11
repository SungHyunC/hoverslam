# media/blender: the crosswind landing in 3D

A Blender remake of the overview video's crosswind flight (sil-precision's
`precision_crosswind`, seed 1: LP-1 to TP-1 in a 6 m/s crosswind): one hero clip, four stills
and a contact sheet. The vehicle is an original model at the simulator's scale. Every motion in
the picture is the simulator's own log, resampled to the video's frames: nothing is keyed by
hand, simulated by Blender or smoothed.

## Regenerate

```
media/blender/make_3d.sh [--port-base 37000] [--samples 48] [--still-samples 512] [--skip-build] [--out DIR]
```

On Linux or WSL, with the repository's prerequisites ([docs/dev-setup.md](../../docs/dev-setup.md))
and Blender 5.2: `$BLENDER` if set, else `blender` on `PATH`, else the newest
`C:\Program Files\Blender Foundation\Blender *\blender.exe` seen from WSL. Blender lowers its own
priority (below normal on Windows, `nice 10` elsewhere). Caches go under `$MEDIA_CACHE`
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

`test_flight.py` holds the pure-Python tests (frame conventions, resampling, the cut and its
captions). CI runs them in the `media 3D` job: `python3 -m unittest discover -s media/blender -p 'test_*.py'`.

## What drives the picture

| In the picture | From |
|---|---|
| Vehicle position and attitude | `truth.csv` (100 Hz): position lerped, attitude slerped to each frame's time, quaternion sign kept continuous |
| Engine gimbal (ring about body y, engine about the ring's x) | `truth.csv` `gimbal_x_rad`, `gimbal_y_rad`, plus the run's thrust misalignment from `render_geometry.json` |
| Plume length, brightness and light | `truth.csv` `thrust_n` (fraction of maximum thrust) |
| Leg stroke | `render.csv` `leg_compression_i_m` (the contact model's spring compression) |
| Windsocks, dust drift | `truth.csv` `wind_x/y_mps` |
| HUD | `truth.csv`: mode, altitude, speed, throttle, distance from the base center to TP-1, wind |

`hs-sim --render-export DIR` is opt-in and read-only: it writes `DIR/render.csv` (per logged
tick: aerodynamic force, contact force, thrust direction in body axes, each leg's compression)
and `DIR/render_geometry.json` (leg contact points, base, nose and gimbal point in body axes after
the run's CoM offset, the thrust misalignment, the contact model's constants). The test
`render_export_changes_nothing` (sim/tests/cli.rs) flies the same case with and without it and
requires a byte-identical `truth.csv` and the same summary; `render_force_split_matches_loads`
(sim/src/dynamics.rs) checks that the exported forces add up, bit for bit, to the forces the
integrator uses.

Playback is real time: video frame k shows mission elapsed time 1.0 s + k/30, so the video
clock, the HUD's T+ and the simulator's time agree in every shot. The clip ends on the last truth
row and holds it for 2 s with the clock stopped ("still: the simulation has ended" on screen).

## Conventions

- World: the simulator's ENU (x east, y north, z up), metres, origin at LP-1's center. Blender's
  world is the same frame, 1 Blender unit = 1 m, so the mapping is the identity
  (`flight.to_blender_vec`, `to_blender_quat`; tested for a determinant of +1).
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
at all 1,107 frames, independently of the keys `build.py` wrote:

| Check | Limit | Why that limit |
|---|---|---|
| Vehicle position vs resampled truth | 1 mm | a pixel is 8 mm at the pad camera (50 mm lens, 22.6 m) and about 1 mm in the engine and leg stills (2 m away) |
| Vehicle attitude | 0.01° | 1 mm at the nose, 3 m from the CoM, is 0.02° |
| Nozzle axis vs logged thrust line | 0.01° | same |
| Footpad lowest point vs the simulator's leg tip height, at first contact and at rest on LP-1 and TP-1 | 1 cm | the task's contact tolerance; the spring compresses about 1 cm at rest |
| Footpad below the pad surface, any frame | 1 cm | same |
| Dynamics: m·a of the rendered path vs thrust along the rendered nozzle + gravity + logged aero and contact forces | log floor + 0.005 m/s² RMS | the floor is the same 1/30 s kernel run on the logs themselves (the logs are 100 Hz samples of a 1 kHz integration) |
| Dynamics controls: positions mirrored in x, x and y swapped, nozzle mirrored, attitude conjugated | must exceed 5x the floor | proves the check would catch a handedness or axis error |
| Windsock heading vs logged wind | 0.5° | |
| Dust puff centroid drift vs the logged wind integral | 2° | |

The dynamics check is the handedness check: with a mirrored axis the thrust that the picture
shows no longer explains the path the picture shows.
