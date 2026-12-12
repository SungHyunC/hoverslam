# media/blender: the overview's flights in 3D

The overview video's three flight shots, rendered in Blender; the published overview uses them
in place of the 2D renders (made at main `5358e0f`). Each flight is flown again through the runner
that flew it, with `hs-sim --render-export` added:

| Flight | Runner | What happens |
|---|---|---|
| crosswind | `tools/sil/hs_sil.py`, sil-precision's `precision_crosswind`, seed 1 | LP-1 to TP-1 in a 6 m/s mean crosswind with Dryden turbulence: the hero clip, four stills, a contact sheet and the overview's poster |
| s7 | `tools/sil/sil_fdir.py --cases S7`, seed 1 | GNSS receiver B's position ramps away from T+17 s; fsw isolates it and lands on TP-1 |
| x1 | `tools/sil/sil_triplex.py --cases X1`, seed 1 | three fsw replicas voted by `hs-voter`; replica B's process crashes at T+16 s and the voter isolates it |

The vehicle is an original model at the simulator's scale. Every motion in the picture is the
simulator's own log, resampled to the video's frames: nothing is keyed by hand, simulated by
Blender or smoothed. A fault changes nothing in the 3D picture that the simulator did not log:
the picture is the truth, and what the fault and the software did is drawn in a strip under it,
from the logs (below).

## Regenerate

```
media/blender/make_3d.sh [--flight crosswind|s7|x1] [--port-base 37000] [--samples 48]
                         [--still-samples 512] [--skip-build] [--out DIR] [--skip-render]
                         [--stall-seconds 300]
media/blender/overview_3d.sh --published <mp4> [--out DIR]   # after make_all.sh and all three flights
```

On Linux or WSL, with the repository's prerequisites ([docs/dev-setup.md](../../docs/dev-setup.md))
and Blender 5.2: `$BLENDER` if set, else `blender` on `PATH`, else the newest
`C:\Program Files\Blender Foundation\Blender *\blender.exe` seen from WSL. Every Blender step
(`build.py`, `check.py`, `render.py`) first lowers its own priority (below normal on Windows,
`nice 10` elsewhere; `priority.py`) and reads it back: each prints the priority it then has, and
`render.py` records it in `render-clip.json` and `render-stills.json`. It never raises it: a
Blender already at idle or below normal is left there. If the priority cannot be lowered, or does
not read back as idle or below normal, the step stops before its own work: on a shared PC a render
at normal priority is not run. Blender itself starts at the priority of the shell that runs it and
stays there for a few seconds, while it starts and loads the `.blend`, until the script lowers
it. `--skip-render` stops after `check.py`.
The render steps run under `watch.sh`: if Blender writes nothing for `--stall-seconds` (default
300; a frame prints a line every 1-6 s), it is stopped by its PID and the run fails, instead of
waiting for ever on a Blender that Windows has ended. Both scripts end by running `public.py`:
`make_3d.sh` over every file in `--out` but the intermediates (its own `flight/`, `frames/` and
`stills/`, and `scene.blend` and `scene.blend1`), `overview_3d.sh` over every file it copies out. The set is published, so an
absolute path (any machine root, a drive, a UNC path, also URL-encoded or right after other text),
the home directory, the user name or the host name, in any case, fails the run. Names are looked for
everywhere, web addresses included; only an `http(s)://` address's own path is not a local path.
Binaries are checked too: PNG text chunks, JPEG APPn and COM segments and MP4 tags get every check;
the raw bytes, read as ASCII and UTF-16, get needles long enough not to be there by chance (a root
followed by a path, a UNC host with its share, `X:\Users\<name>\`, `/mnt/<drive>/`, the longer
names). Their chance rates per byte are computed (a part repeated n or more times counts every
longer run too) and add up to at most 1e-12 (`public.py --rates` lists them), so new random bytes, such as
another render's, do not fail a run. Their limits, in raw bytes only (the text and metadata
checks still catch these): the drive needle is case-exact (`c:\users\bob\` and `C:\USERS\bob\`
pass), and a user folder name under 3 characters passes. Only the repository's address is allowed (`ALLOWED`). `render.py` turns Blender's own
metadata stamps off (`no_metadata`: no `.blend` path, date, host, frame, camera or scene in the PNGs).
What Cycles still writes is not identifying: its timing (`tEXt` `cycles.ViewLayer.samples`,
`total_time`, `render_time`, `synchronization_time`) and an `eXIf` with the resolution. `stamps.json` names each
clip as `<flight>/<file>`.
Caches go under `$MEDIA_CACHE` (default `~/.cache/hoverslam-3d`); outputs go to
`media/blender/out/`, which is git-ignored:

```
out/<flight>/
  hoverslam-3d-<flight>.mp4           1920x1080, 30 fps, H.264 yuv420p, faststart, no audio; real time
  hoverslam-3d-<flight>-2x.mp4        the overview's cut: 2x over the 2D render's span
  check.json                          the fidelity check's numbers (below)
  inert.json (s7: + inert-relay.json) the render export's file-by-file comparison (below)
  story.json                          s7, x1: the strip's events and states (story.py)
  flight/  scene.blend  frames/       intermediates
out/crosswind/ also
  hoverslam-3d-vehicle-on-pad.png     the four stills (Cycles, 512 samples)
  hoverslam-3d-engine-and-gimbal.png
  hoverslam-3d-leg-and-footpad.png
  hoverslam-3d-in-flight.png
  hoverslam-3d-contact-sheet.png      12 frames across the flight
  poster.jpg                          the overview's poster: T+20 s as the overview shows it
out/overview/                         overview_3d.sh
  hoverslam-overview.mp4  hoverslam-overview.vtt  storyboard.md  poster.jpg
  guard.json                          the guard's result (below)
  stamps.json                         each 3D clip's and the poster's commits (compose.py's .stamp.json)
  before-after.png                    each shot that differs from the --published overview, old beside new
$MEDIA_CACHE/work/overview/           overview_3d.sh's own: the media/out copy, both cuts (2d/, 3d/) with
                                      each frame's sha256; removed and made again on each run
```

The steps:

| Step | File | What it does |
|---|---|---|
| Flights | `tools/sil/hs_sil.py`, `sil_fdir.py`, `sil_triplex.py`; `inert.py` | flies the case twice through its runner, plain and with `--render-export`, and fails unless every result file matches (below); for s7 and x1 also the real-time twin `media/fly.py` records with `hs-ground` |
| Story | `story.py` | s7, x1: the fault's events and each unit's state over time, from the runner's logs and `hs-ground export-csv` |
| Scene | `build.py` | builds the vehicle (`rocket.py`), the site and effects (`scene.py`) and keys every moving part at every frame from the logs (`flight.py`) |
| Check | `check.py` | evaluates the scene as the renderer does and compares it with the logs; any failure stops the run |
| Pictures | `render.py` | the clip's frames (each frame from the camera `cut.py` names) and the stills |
| Compose | `compose.py` | title, HUD, the fault strip and source line around the pictures; H.264 encode; contact sheet; poster |
| Overview | `overview_3d.sh`, `overview_guard.py`, `before_after.py` | `media/video.py` cuts the overview twice from one copy of `media/out`, with the 2D renders and with the three 2x clips; fails unless the VTTs are equal byte for byte and every frame outside the three flight scenes is the same (the guard, below); the before/after sheet against the overview given as `--published` (for the published set, the 2D overview the README linked before it) |

What CI covers: the `media 3D (pure Python)` job runs `test_flight.py` and `test_story.py` (`python3 -m unittest
discover -s media/blender -p 'test_*.py'`): the log reader, resampling, quaternion code, the HUD's
derived values, the cut and its captions, the fault story's decoding and events, the
short picture's framing, and `inert.py`. It does not run Blender. Its convention tests check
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

`make_3d.sh` proves it again for each runner the clips use, on the files the runner writes
(`inert.py`; the hashes are in `out/<flight>/inert.json`): each flight is flown plain and with
the export, and every listed file must be byte-identical, or for JSON equal once its
host-dependent values are dropped. Those are named by path, per kind of file (`inert.HOST_PATHS`),
so the same key elsewhere is still compared:

| File | Values dropped |
|---|---|
| `summary.json` (hs-sim) | wall time, speed factor, fsw's longest cycle and its overruns (cycles over the 10 ms budget); under `link`: the round-trip times, how many SimHello packets the simulator sent before its peer was listening, the sensor frames the simulator's link sent again after a late answer, with the late answers it then dropped, and the real-time deadline misses (0 under afap pacing) |
| `voter.json` (hs-voter) | the host-timed counters (`inert.VOTER_HOST`): the longest vote latency; hs-sim's frames sent again and answered from the cached vote or dropped (`sim_duplicates_answered`, `sim_duplicates_dropped`); downlink copies dropped as duplicates or too old (`telemetry_dropped`); the real-time deadline counts (`deadline_misses`, `host_overruns`); each channel's longest answer time and planner wait, cycles over budget (`loop_overruns`) and datagrams sent again on the voter's 20 ms link timer (`retransmissions`) |
| `relay.json` (the fault relay) | the time each event was received (`events[].met_s`); the fault's start and end and every event's content are compared |
| `replay.json` (the nav replay) | how long the replay took on this machine |
| `report.json` (`hs_sil.py`, `sil_triplex.py`) | the command lines and output directories (the export side's include `--render-export`), the binaries' absolute paths (`config.fsw`, `config.sim`), the machine (`host.platform`, `host.cpus`), the ports chosen (`port_base`), and the host timing above as each report repeats it (`overruns`, `retransmissions`, the exec-time statistics, and `flights[].voter`'s host-timed counters) |

These differ between any two runs of the same flight on one machine; the lockstep keeps the flight
itself the same. hs-voter's clock is the host's (`Instant::now` in `voter/hs-voter/src/main.rs`), so
its timers (the 20 ms link retransmission; hs-sim's resend of a frame not yet answered) fire by
how fast the host answers: on three clean runs X1's `sim_duplicates_dropped` was 1 plain and 2 with
the export, then 2 and 1, then 1 and 0.

### Every counter

Each value of these files is a flight result, compared, or host timing, dropped; a value not in
`inert.HOST_PATHS` is compared. The counters, file by file:

| File | Flight results (compared) | Host timing (dropped) |
|---|---|---|
| `summary.json` | `final_tick`, `sim_time_s`, `exit_code`, `end`; every `flight.*`, `touchdown*`, `landing.*`, `dispersions.*` and `pass.*` value; `touchdown_count`, `hover_time_s`, propellant; `clamped_throttle_commands`, `clamped_gimbal_commands`; `link.frames_sent`, `link.commands_received` (one per cycle in lockstep), `link.decode_errors` (0 unless a datagram is corrupt); `fsw.cycles_completed` | `wall_time_s`, `speed_factor`; `fsw.exec_time_max_us`, `fsw.overruns`; `link.*_round_trip_us`, `link.round_trips_over_2ms`, `link.hellos_sent`, `link.retransmissions`, `link.dropped_packets`, `link.deadline_misses` |
| `voter.json` | `frames`, `votes`, `results.*`, `last_vote`, `no_majority_votes`, `exit_code`, `pacing`; `decode_errors`, `send_errors`, `uplink_oversize` (0 unless a datagram or a socket fails); `stamps_command`, `stamps_plan_take`, `stamps_plan_late`, `ground_command_answers` (ground commands; a late plan would change the commands and so `truth.csv`); `telemetry_forwarded` (each downlink packet once), `status_sent` (one per status tick), `recording_bytes`, `recording_overflow`, `downlinks_identical`; per channel `channel`, `state`, `fault`, `isolated_tick`, `miscompares`, `omissions` (an isolation; on a 5 s timeout, only a hung replica reaches it), `last_stamp_acked`, `downlink_datagrams`, `downlink_digest`, `exit` | `vote_latency_max_us`, `sim_duplicates_answered`, `sim_duplicates_dropped`, `telemetry_dropped`, `deadline_misses`, `host_overruns`; per channel `answer_time_max_us`, `planner_wait_max_us`, `loop_overruns`, `retransmissions` |
| `relay.json` | the fault (`gnss_offset_m`, `altimeter_offset_m`, `ramp_s`, `gnss_outage`, `after_*`, `duration_s`, `below_range_m`), `hover_entry_met_s`, `fault_start_met_s`, `fault_end_met_s` (by MET), `frames`, `fixes_modified`, `fixes_dropped`, `altimeter_modified`, `final.*`; each event's `kind`, `fault`, `code`, `mode_to`, `value` | `events[].met_s` (when the relay received the event) |
| `replay.json` | `frames`, `ignored_frames`, `final_status`, `final_counts`, `management` | `elapsed_s`, `throughput_frames_per_s`, `step_us.*` |
| `report.json` (`hs_sil.py`) | `schema`, `interrupted`, `config` but the paths and command (scenario, sequence, seeds, bounds), `aggregate.runs`/`passed`/`failed`; every `runs[].metrics` value and `aggregate.stats` statistic but those dropped (the flight's: altitude, hover, touchdown, miss, propellant, `cycles`, `events_sent`, `events_dropped`, `fsw_events`, `clamped_commands`, modes); `runs[].name`, `seed`, `pass`, `fsw_exit`, `sim_exit` | `wall_time_s`, `config.command`, `config.fsw`, `config.sim`, `host.*`, `runs[].dir`, `runs[].sim_args`, `runs[].port_base`; in `runs[].metrics` and `aggregate.stats`: `wall_time_s`, the `exec_*_us` statistics, `retransmissions`, `overruns`, `max_round_trip_us` |
| `report.json` (`sil_triplex.py`) | `pass`; per flight `key`, `seed`, `pacing`, `title`, `pass`, `sim_pass`, `sim_failed`, `failures`, `sim_exit`, `fsw_exit`, `truth_outside`, `truth_identical`, and `voter`'s flight results as in `voter.json` | `command`; per flight `command`, `sim_command`, `port_base`, `wall_s`, and `voter`'s host timing as in `voter.json` |

`fsw_landed.json` and `results.json` hold flight results only and are compared whole. Left out: each flight's `commands.txt` (its command lines, which name the output
directories and `--render-export` itself) and the logs (`fsw.log`, `sim.log`, `relay.log`,
`voter.log`: host timing and paths).

| Runner | Flights | Files compared |
|---|---|---|
| `hs_sil.py` (hs-fsw + hs-sim) | crosswind, seed 1 | `truth.csv`, `events.csv`, `summary.json`, `fsw_landed.json`, `report.json` |
| `sil_fdir.py` (hs-fsw + hs-sim's fault table) | S7, seed 1 | `truth.csv`, `events.csv`, `summary.json`, the sensor log `S7.hssens`, the nav replay `replay.hsnav` and `replay.json`, `fsw_landed.json`, `results.json` |
| `sil_fdir.py` (hs-fsw + hs-fsw-fault-relay + hs-sim) | R6-DIVERT, seeds 1-3 (S7 has no relay; this is the relay's path) | each seed's `truth.csv`, `events.csv`, `summary.json`, sensor log, `relay.json`, `replay.json`; `results.json` |
| `sil_triplex.py` (hs-voter + 3 hs-fsw + hs-sim) | X1 seed 1, and its simplex and fault-free triplex flights | each one's `truth.csv`, `summary.json`; `voter.json`; `report.json` |

Playback is real time: video frame k shows mission elapsed time 1.0 s + k/30 (Blender frame
k + 30), so the video clock, the HUD's T+ and the simulator's time agree in every shot. The
crosswind clip is 1,077 flight frames (T+1.00 to T+36.87, the last truth row) plus a 60-frame
(2 s) hold with the clock stopped ("still: the simulation has ended" on screen): 1,137 frames.
The scene keys 1,107 Blender frames (0 to 1,106); frames 0 to 29 are pre-roll, not in the clip.
The 2x cuts (`-2x.mp4`) show frame k at T0 + 2k/30 over the span the 2D render showed (crosswind
from T+1 s, s7 and x1 from T+12 s, each to 1.5 s after touchdown), say "shown at 2x real time" in
the header, and keep the HUD's clock on mission time; they have no hold (`video.py` holds).

Every frame's source line names the command that made the files: `media/blender/make_3d.sh
--flight <flight>` at a commit, and the runner with `--render-export` (and, for s7 and x1,
`hs-ground export-csv`, which the strip reads). The footer's commit is the one both the 3D
pictures were rendered at and the frame was composed at (`stamp.py`: HEAD, `-dirty` for any
change in the tree); if the two differ, or the stamp is `-dirty` (two dirty trees can differ),
`compose.py` refuses, and with `--review` names both and marks the frame "review frame, not for
publishing". `make_3d.sh` refuses a dirty tree before it renders, unless `--review`. Running
`render.py` by hand into a recorded set bypasses the stamp: those frames carry the set's commit
whether or not they were rendered at it.

### What the pipeline removes

The pipeline removes a folder only when it can show the folder is its own: recursively only in its
cache work folders (`$MEDIA_CACHE/work/3d-<flight>`, `$MEDIA_CACHE/work/overview`; `--out` may not
be inside them), and in `--out` only through `owned.py` or by a fixed file name. Every removal in
`make_3d.sh`, `overview_3d.sh` and the Python they run, which `test_removals.py` keeps complete
(a new one fails it until it is listed):

| Where | What is removed | Bounded by |
|---|---|---|
| `make_3d.sh` | `$work/plain`, `$work/export`, `$work/media` (recursive) | the cache's work folder for the flight |
| `make_3d.sh` | `*.hssens`, `*.hsnav` in `$out/flight` | files of the flight copy just made |
| `make_3d.sh` | `$out/check.json` | one file by name |
| `owned.py` (via `stamp.py --render-set`) | the files of `$out/frames`, `$out/stills` | every entry is a PNG named `f#####.png` or `still-<name>.png` (or that name with `.part`), or `render-clip.json`, `render-stills.json`, `rendered_at.txt`; no sub-folder, no link, and the folder not a link; else nothing is removed |
| `frameio.py` (in `render.py`) | in `$out/frames`, `$out/stills`: leftover `<picture>.part` files, and frames that do not end in a PNG's `IEND` chunk; a picture's older copy, replaced by its finished `.part` | render.py's own picture folders, which `stamp.py --render-set` has checked (row above) |
| `owned.py --remove-copy` | `$out/flight` (recursive) | the folder carries `.make_3d-flight-copy`, which `make_3d.sh` writes into the empty folder before it copies the run in; else nothing is removed |
| `compose.py` | `<clip>.stamp.json`, `poster.stamp.json` | one file by name, beside the file being written |
| `overview_3d.sh` | `$MEDIA_CACHE/work/overview` (recursive); moves inside it | the cache's work folder |
| `media/video.py` | its temporary folder of scene segments (`tempfile`, `video-segments-*`) | its own, made and removed in the same run when the joined MP4 is written |
| `media/fly.py` | the files in `<--work>/<flight>/rec` | its own recording folder; `make_3d.sh` passes `--work "$work/media"` |
| `tools/sil/hs_sil.py` | `<--out>/<run>/sim` (recursive), three named files of the run, `seed-*` folders holding its `commands.txt` | the runner's `--out`, which `make_3d.sh` sets under `$work` (`test_removals.py` checks every call) |
| `tools/sil/sil_fdir.py` | the relay's record file, merged into the run's sensor log | the same |

Overwritten in `--out`, by fixed names only: `make_3d.sh`'s `inert.json`, `inert-relay.json`,
`story.json`, `scene.blend` (Blender keeps the last as `scene.blend1`), `check.json`, the frames
and stills in their own folders, the clips, stills, contact sheet and poster with their
`.stamp.json`; `overview_3d.sh`'s seven named files (`RESULTS`).

Before any removal, both scripts resolve `MEDIA_CACHE`, `--out` and their work folders with
`paths.sh`. It makes each folder and takes its physical absolute path (`cd -P`, `pwd -P`), so
relative paths, links and trailing slashes compare as the folders they name. A path that cannot be
resolved stops the script with nothing removed. A work folder that is a link is refused, and so is
an `--out` that is the work folder or inside it. `test_removals.py` runs both scripts on these
cases: a trailing slash, a relative or linked `MEDIA_CACHE`, a linked `--out`, an `--out` not made
yet, a linked work folder, an unresolvable path, and `/` as `MEDIA_CACHE` or `--out`.

What `test_removals.py`'s scan does not see: a removal whose command is held in a variable or built
by `eval`, backticks or `$(...)`; `rsync --delete`; a truncating redirect (`> file`); `python -c`;
or one run through `subprocess` or `os.system`. The scanned files use no `eval`, backticks or
`rsync`, and no command substitution that builds a removal. Three of the forms are used, and none
removes anything:
- The truncating redirects write files in the work folders: `$work/requirements.txt`, the runner
  logs (`$work/...log`), `$work/check.log` and the render logs (`$work/render-clip.log`,
  `$work/render-stills.log`, through `watch.sh`) in `make_3d.sh`, and `$w/stamps.json` in
  `overview_3d.sh`.
- The subprocesses are git and wslpath (read only), ffmpeg (encoding the files listed above),
  Blender, and the flight binaries, which write under the runner's `--out` in `$work`.
- `python -c` runs three times, in `overview_3d.sh`'s `at`, `r2` and `r1`. Each is arithmetic on
  its arguments that prints one number (the before/after sheet's frame times) and touches no file.
A new use of any of these forms would have to be caught in review.

### What a rerun keeps

A run killed part-way (a stall, a closed session) leaves files behind; the next run keeps only
what it can show is whole:

| Step | Kept on a rerun | What protects it |
|---|---|---|
| `render.py clip` (frames) | the frames already rendered at the same clean commit (`rendered_at.txt`) | each frame is rendered to `f#####.png.part` (Blender writes that exact name: `use_file_extension` off) and renamed only once it ends in `IEND`; on a rerun every `.part` is removed and a frame that does not end in `IEND` is rendered again (`frameio.py`). A `.part` matches no `f*.png` glob or frame count. Another commit's set is removed (`stamp.py --render-set`) |
| `render.py stills` | nothing: every still is rendered again | the same `.part` and rename; leftovers removed |
| `compose.py` | nothing: every clip, still and sheet is composed again | each output's `.stamp.json` is removed before it is written and written after it, and `overview_3d.sh` refuses a clip without one |
| `media/video.py` | nothing | the scene segments are in a temporary folder of that run (`video-segments-*`) |
| the flights (`$work/plain`, `export`, `media`) | nothing | removed and run again on every run |
| `$out/flight` | nothing | the mark goes in first, so a copy cut short is removed by the next run, which copies the run again |
| `overview_3d.sh` | nothing | `$MEDIA_CACHE/work/overview` is removed and made again on every run |
| the build (`build.sh`, `make_3d.sh`) | the build folders | CMake, Ninja and Cargo rebuild what changed; a folder configured from another checkout is refused (`build_folder_ok` in `env.sh`) |
| `setup.sh` | the venv, Node | `pip install` runs on every run; Node is kept only if it is the pinned version and `npm --version` runs |
| `make_3d.sh`'s venv (`$MEDIA_CACHE/venv`) | the venv | `pip install -r` of the pinned lines (numpy, matplotlib, Pillow, imageio-ffmpeg) runs on every run; unless `--skip-render`, the ffmpeg pin is checked before the render (`ffpin.exe()`) |
| `scene.blend` (and Blender's `scene.blend1`) | nothing | `build.py` writes it again on every run, before `check.py` reads it |
| `check.json`, `inert.json`, `story.json` | nothing | written again on every run; `check.json` is removed before `check.py` runs, so a failed check leaves none |
| `render.py frames` | nothing | no script calls it; it writes through the same `.part` and rename |

`make_all.sh`'s work folders, under `$MEDIA_CACHE/work`:

| Folder | Kept on a rerun | What protects it |
|---|---|---|
| `flights/` (`fly.py`) | nothing | each flight's `sim/`, event log and landed state are removed before it flies (`hs_sil.py`), seed folders of another run are removed, `rec/` is emptied, and `fly.json` lists this run's flights only |
| `drift-twins/drift/` (the drift campaign) | the flights already in its `results.jsonl`, and the reference flights in its `reference.jsonl` | a record of either log is reused only if its digest (the campaign, its inputs and the executables) is this run's; a log from another build is refused (`use --restart or another --out`). A tool failure, a host stall included, is flown again, up to 3 times |
| `drift-twins/twins/` (`drift_twins.py`) | nothing | `hs_sil.py` flies every twin again, each `sim/` removed first |
| `drift-twins/results.json` | nothing | `make_all.sh` removes it before `drift-twins.sh`; `drift_twins.py` writes it last, only once every twin has a touchdown |
| `capture/<view>/` | nothing | the old JPEGs are removed before the replay |
| `render-*.log`, `<name>.json` | nothing | written again |

So nothing in them is reused without a check; the one folder that is reused, the drift campaign's,
is checked by its digest. `media/out` itself is written again in full by every `make_all.sh` run,
but not file by file atomically: a run killed part-way leaves it mixed. Run `make_all.sh` to its
end before `overview_3d.sh`, which copies it as it is.

## The overview with the 3D shots

`overview_3d.sh` runs `media/video.py` twice over one copy of `media/out`: `--flight-shots 2d`
(the 2D renders) and `--flight-shots 3d` (the three 2x clips). Every scene, caption and timing is
the same in both, so it requires:

- the two VTTs equal byte for byte;
- every frame outside the three flight scenes equal (`overview_guard.py`, over all of them, about
  3,210 of the 4,500), exactly: as `video.py` composed it (a sha256 per frame, `--frame-hashes`),
  and after encoding, decoded pixel for pixel. `video.py` encodes each scene as its own MP4, with
  the same settings, and joins them with ffmpeg's concat demuxer without re-encoding, so a scene's
  encoded frames depend only on its own composed frames. With one encode over the whole video,
  x264's rate-control look-ahead (50 frames at `-preset slow`) coded the frames just before a
  flight scene differently in the two cuts; a tolerance fitted to one render's difference failed
  on the next render. No tolerance is left to fit.
- each file's own length: both cuts decode, each on its own and with ffmpeg's exit code checked, to
  exactly 4,500 frames (150 s at 30 fps), and the scene list adds up to the same; each is
  1920x1080, 30 fps, yuv420p and 150 s long, and its packets, read without decoding, each last
  exactly 1/30 s and are evenly spaced (512 ticks of 1/15360 s). That catches a 30.001 fps tag or
  uneven frame times, which `ffmpeg -i` still prints as 30 fps and 150.00 s. It also needs every
  scene to last a whole number of milliseconds (a multiple of 3 frames, as every scene does): the
  concat demuxer starts each segment at the previous one's MP4 duration, stored in milliseconds.
  `guard.json` records the ffmpeg version and the streams; the line the script prints names the
  first differing frames and their times.

What the guard does not cover is `media/out` itself. Its charts, stills and captions come from
`data.json` and are rebuilt the same on every run; its ground-station clips are not: `make_all.sh`
records them again from the real dashboard (`hs-ground replay` of a new real-time flight of the
same case and seed) on every run, so the station's clock, datagram counts and loop timings differ
from one run's cut to the next, while the flight they show is the same; the published overview's
are those of the run at `5358e0f`. The before/after sheet shows one frame of each ground-station
scene beside the `--published` one.

## The fault strip (s7, x1)

The s7 and x1 clips keep the 3D picture to the truth and add a 180 px strip between it and the
HUD. `story.py` builds it from the logs; every word and number on it comes from one, except the
S7 error column, which is the fault table's formula (below):

| On the strip | From |
|---|---|
| Fault injected (orange): when, which unit, what | the runner's own record of the injection: S7, the catalogue's fault table (`sim/scenarios/faults/s07_receiver_ramp_20s.toml`, onset = DIVERT + 1 s from `summary.json`); X1, the `--inject B:crash:16000` in `report.json`, confirmed by `voter.json` |
| Detected and isolated (blue): when, by whom, why | S7, fsw's `SENSOR_ISOLATED` event in `events.csv` (value 121: reason CROSS_COMPARE, kind GNSS, unit B), checked equal to the nav replay's isolations; X1, `voter.json`'s `isolated_tick` and fault (EXITED) |
| Touchdown (aqua): pad, miss, speed | `summary.json` and the landing class |
| Each unit's state (OK / SUSPECT / ISOLATED) | the ground station's `sensor_health.csv` (S7) or `voter.csv` (X1) of the real-time twin, recorded by `hs-ground` and exported with `export-csv` |
| S7: each receiver's statistic over its threshold, and "error (fault table)" for B | `sensor_health.csv` (a receiver's statistic is the largest of the pairs it belongs to, docs/messages.md, so B's drift lifts A's and C's too). The error column is not logged: it is the fault table's linear ramp to (15, 0, 8) m over 20 s at that time (`story.ramp_offset_m`), and the column's header says "(fault table)". The plot clips at 2.4x the threshold and says so only when a value is clipped (on this flight none is: the maxima are 1.23, 1.19 and 1.19); a receiver's line ends when it is isolated |
| X1: the vote (UNANIMOUS, then DUPLEX_AGREE) and "truth.csv vs the simplex flight: identical, bit for bit" | `voter.csv`'s `last_vote`; the sha256 of X1's and simplex seed 1's `truth.csv` |

The banner names the latest event and stays filled for 3 s, then outlined; events at the same
instant (X1's crash and isolation are in the same voter frame) share the banner side by side.
Before the first event it says "No fault yet". The timeline marks the events with dotted lines
in a colour no series or state uses, and the cursor is solid with a cap. The ground station
samples its downlink, so the state rows (headed "(ground station)") lag fsw's events by up to a
tenth of a second (S7: fsw isolates B at T+21.95 s, the station shows ISOLATED from
T+22.03 s). The banner's times are fsw's and the voter's.

Nothing in the 3D picture changes for a fault beyond what the logs show: GNSS receiver B's drift
is a measurement error, not a motion, and a crashed replica is a process, so the vehicle, plume
and legs follow the truth as in any other flight. The s7 and x1 pictures are 680 px high (the
crosswind's 860) to make room for the strip; `cut.camera_setup` widens the wide shot (24 mm lens,
shift +0.035) so the vehicle at its highest and both pads stay in frame, and gives the pad
camera half that shift.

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
at every Blender frame the scene keys (crosswind: 1,107, the clip's 1,077 flight frames and 30
pre-roll frames). Each row
says whether it is independent of the code that wrote the keys, or self-consistency only
(it proves the keys, parenting and constraints were applied, not that the convention is right).

| Check | Limit | Kind | What it proves |
|---|---|---|---|
| Pose at every frame on a truth row (every third Blender frame; crosswind: 369) against the raw CSV row: position, the three body axes through a Hamilton matrix written in `check.py`, the nozzle axis against `render.csv`'s `thrust_dir` | 1 mm, 0.01° | independent (no `flight.py`, no interpolation) | the drawn pose and thrust line are the simulator's, quaternion convention included |
| Pose at all frames against `flight.sample` (lerp, slerp) | 1 mm, 0.01° | self-consistency | the in-between frames hold the resampled values |
| Nozzle axis at all frames: Rust's `thrust_dir` rotated by the truth attitude | 0.01° | independent of the keys (gimbal angles are keyed, `thrust_dir` is Rust's own) | the gimbal hierarchy reproduces the ICD thrust line |
| Properness: vehicle matrix determinant +1 at every frame; every camera's determinant +1; pad labels determinant +1, faces +Z, text +X along LP-1 to TP-1; TP-1's bearing from LP-1 in the Blender pads, in the raw truth (first to last row) and in the rendered vehicle path, against the scenario's target pad in `config/site.toml` (53.13°); TP-1 on the side of LP-1 in CAM_wide that a right-handed camera at its position must see | 1e-4, 0.5° | independent | the world is not mirrored or axis-swapped: any mirror flips a determinant, a bearing or the pads' left-right order. Its own controls mirror the built world in x and in y; each must fail at least one assertion (they fail 8 and 9 of 12) |
| Footpad lowest point vs the simulator's leg tip height, at first contact and at rest on LP-1 and TP-1; never more than 1 cm below the pad | 1 cm | independent (tip from the exported contact points and truth attitude, footpad from the evaluated mesh) | the legs touch where the simulator's contact model touches |
| Dynamics: m·a of the rendered path vs thrust along the rendered nozzle + gravity + logged aero and contact forces | log floor + 0.005 m/s² RMS | independent (physics) | the drawn motion is explained by the drawn thrust |
| Dynamics controls, each one-sided: path mirrored in x, path with x and y swapped, nozzle mirrored in x, attitude conjugated | over 5x the rendered RMS | | the dynamics check detects a path/nozzle inconsistency |
| Joint mirror controls (path and nozzle mirrored together in x, in y, swapped): reported only | none | | not relied on: with path and nozzle mirrored together only the logged drag stays unmirrored, so how far these rise above the floor depends on the flight (east-west, about 0.0045 m/s² on the crosswind flight, below the 0.005 limit). Handedness is the properness row's job |
| Windsock heading vs logged wind | 0.5° | self-consistency (same `atan2` as the keys) | the socks were keyed |
| Dust puff centroid drift vs the logged wind integral | 2° | self-consistency (same `wind_integral` as the keys) | the puffs were keyed |
| Length (base plane to nose tip) and tank shell radius vs `config/vehicle.toml` | 1 mm | independent (measured on the evaluated mesh) | the model is at the simulator's scale |

Why these limits: a pixel is 8 mm at the pad camera (50 mm lens, 22.6 m) and about 1 mm in the
engine and leg stills (2 m away); 1 mm at the nose, 3 m from the CoM, is 0.02°; the leg spring
compresses about 1 cm at rest. The dynamics floor is the same 1/30 s kernel run on the logs
themselves (100 Hz samples of a 1 kHz integration).

## Last local check

`check.py` on the scenes `build.py` made from each flight's runner output (crosswind:
precision_crosswind seed 1, truth.csv sha256 da52e718…; s7: S7 seed 1, b94b0897…; x1: X1 seed 1,
763986a5…, the simplex flight's own), run locally with Blender 5.2.2 by
`media/blender/make_3d.sh --flight <flight>` (`--skip-render` stops after it; it writes
`out/<flight>/check.json`). s7 has more frames: it lands at T+36.3 s, the others at T+34.3 s.

| Check | crosswind | s7 | x1 | Limit |
|---|---|---|---|---|
| Blender frames checked | 1,107 | 1,165 | 1,105 |  |
| Independent pose, frames on truth rows: count; position / body axes / nozzle axis | 369; 2.0e-06 m / 3.9e-06° / 4.7e-06° | 389; 2.1e-06 m / 3.8e-06° / 4.4e-06° | 369; 2.0e-06 m / 3.5e-06° / 3.2e-06° | 1 mm / 0.01° / 0.01° |
| Properness: 12 assertions on the built scene | all pass | all pass | all pass | all |
| Properness controls: world mirrored in x / in y | 8 / 9 of 12 fail | 8 / 9 of 12 fail | 8 / 9 of 12 fail | at least 1 each |
| Bearing of TP-1 from LP-1: pads / raw truth / rendered path (scenario: 53.13°) | 53.13° / 53.09° / 53.09° | 53.13° / 53.08° / 53.08° | 53.13° / 53.06° / 53.06° | ±0.5° |
| Pose at all frames vs flight.sample (self-consistency): position / attitude | 2.1e-06 m / 5.0e-06° | 2.1e-06 m / 5.1e-06° | 2.1e-06 m / 5.1e-06° | 1 mm / 0.01° |
| Nozzle axis at all frames vs render.csv thrust_dir | 1.7e-05° | 1.7e-05° | 1.8e-05° | 0.01° |
| Footpad vs leg tip: first contact / rest LP-1 / rest TP-1 / lowest below pad | 1.3e-07 / 3.4e-07 / 3.5e-07 / 3.5e-07 m | 1.5e-07 / 3.0e-07 / 3.8e-06 / 3.9e-07 m | 2.2e-07 / 3.0e-07 / 2.6e-07 / 4.3e-07 m | 1 cm |
| Dynamics RMS: rendered / floor from the logs | 0.042367 / 0.042367 m/s² | 0.028896 / 0.028896 m/s² | 0.029617 / 0.029618 m/s² | floor + 0.005 |
| One-sided controls: path x-mirror / x-y swap / nozzle x-mirror / attitude conjugated | 1.664 / 0.328 / 1.665 / 1.896 m/s² | 1.657 / 0.356 / 1.657 / 1.867 m/s² | 1.666 / 0.329 / 1.666 / 1.895 m/s² | over 5x rendered |
| Joint controls (reported only), excess over floor: mirror x / mirror y / swap | 0.0045 / 0.0188 / 0.0153 m/s² | 0.0017 / 0.0009 / 0.0001 m/s² | 0.0017 / 0.0007 / 0.0002 m/s² | none |
| Windsock / dust drift (self-consistency) | 4.5e-06° / 0.006° | 4.9e-06° / 0.039° | 4.7e-06° / 0.027° | 0.5° / 2° |
| Length / tank radius | 6.0000 m / 0.6000 m | 6.0000 m / 0.6000 m | 6.0000 m / 0.6000 m | 6.0 / 0.6 m ± 1 mm |
