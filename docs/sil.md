# SIL campaigns and integration tests

Software-in-the-loop (SIL) campaigns fly the real flight software (`hs-fsw`) against the
real simulator (`hs-sim`) in lockstep, one process pair per run, as fast as the host
allows (afap pacing). This page covers the campaign runner, the CI jobs built on it, the
stage-2 precision-landing bounds and how they were set, and the tools that turn campaigns
into results tables, plots and the dashboard demo GIF.

## Runner

`scripts/sil.sh` builds `hs-fsw` (RelWithDebInfo) and `hs-sim` (release) and runs
[`tools/sil/hs_sil.py`](../tools/sil/hs_sil.py) (Python standard library; `--bounds`
needs Python 3.11 for `tomllib`). Each run gets its own UDP port slot, so `--jobs N` runs
N pairs at once. Per campaign it writes `report.json`, `report.md` and one directory per
seed (`seed-NNNN/`: `commands.txt`, `fsw.log`, `sim.log`, `sim/summary.json`,
`sim/truth.csv`, and with `--record-sensors` the sensor replay log `sim/sensors.hssens`).
`report.json` records the command that ran the campaign (`config.command`), which the
results table quotes.

A run passes when both processes exit 0 and the simulator's verdict passes (`summary.json`
`pass`: vehicle intact, touchdown within the `vehicle.toml` limits, landing within the
target pad's zone, the hover check, and the `[pass.landing]` precision score when the
scenario has one). `--bounds FILE` adds per-scenario regression bounds (below).
`--max-overruns N` can gate fsw overruns, but CI does not use it: in afap SIL an overrun
measures the host (a 10 ms cycle budget against a loaded runner), not fsw. Overruns are
always reported.

**Determinism.** On one host a seed gives the same flight for the same code: the simulator
is deterministic per seed and the lockstep makes fsw see the same frames whatever the host
load does. Two campaigns of `precision_landing` seeds 1-20 on a host under a load average
of about 22, one with 109 overruns and one with 21, gave bit-identical misses, touchdown
speeds and propellant. **Across hosts it is not bit-identical**: the CI runner and the
development host (both Ubuntu 24.04, different x86 CPUs) differ in the last bits of most
seeds, presumably from the math library's CPU-dependent code paths, and the closed loop
can amplify that. In the first CI run, 10 of the 14 calm and headwind runs compared were
not bit-identical to the development host; 9 of them differed by less than 1 mm and
1 mm/s, but `precision_landing` seed 6 landed visibly differently: truth miss 0.816 m against 0.838 m, guidance-relative
0.199 m against 0.253 m, touchdown 0.24 s earlier. So the bounds must keep a margin over
the spread of a large campaign, not over one host's value for the CI seeds; the margins
below do (the worst cases come from 50-100 seeds, and the seed-6 shift is well inside
them). A given CI runner type still gives repeatable numbers for given code, so the bounds
catch regressions, not noise.

For each precision run the runner also reports, beyond `summary.json`:

| Metric | Source |
|---|---|
| Truth miss | `landing.miss_distance_m`: base centre at touchdown to the target-pad centre |
| Guidance-relative miss | \|touchdown + GNSS horizontal bias − pad\|, with the bias from `summary.json` `dispersions`: where guidance put the *estimate*, the part guidance controls ([docs/fsw/guidance.md](fsw/guidance.md), "GNSS position bias") |
| Propellant, LAND_AT to touchdown | `truth.csv`: mass at the last sample before the commanded mode becomes DIVERT, minus the mass at the touchdown tick |
| Landed on target, fsw final mode | the verdict flags; the `hs-fsw: exit ..., final mode ...` line |

## CI jobs

| Job | Flies | Gates | Artifacts |
|---|---|---|---|
| `sil-hover` | `hover.toml` + `hover_demo` sequence, seeds 1-10 | the simulator's verdict; nav flight check ([nav.md](nav.md) 11.2) | `sil-hover-report`, `sensor-logs-hover` |
| `sil-precision` | `precision_landing.toml` + `precision_landing` sequence, seeds 1-10; `precision_headwind.toml` and `precision_crosswind.toml`, seeds 1-3 and 6 | the simulator's verdict (TP-1 `landing_position_ok` and `precision_landing_ok` included) and the bounds of [`tools/sil/precision_bounds.toml`](../tools/sil/precision_bounds.toml) | `sil-precision-report` (results table, track plot, reports, summaries, logs), `sensor-logs-precision` |
| `nav-crosscheck` | every `sensor-logs-*` artifact, replayed by the Python reference and the Rust filter, in the repository's configuration and in the variant configuration | frame-by-frame agreement ([nav.md](nav.md) 8.3) | `nav-crosscheck-report` |

`sil-precision` runs the three campaigns as separate steps that each run even if an
earlier one failed, then writes the stage-2 results table and the track plot into the job
summary and the artifact. Its sensor logs go to the cross-check: the divert's attitude and
rate excursions excite the lever-arm terms that the variant pass exists for, which a hover
barely reaches. On the development host the three campaigns take about 6 s of wall time
after the build; the two cross-check passes over the 18 precision logs about 2.5 min with
8 jobs.

## Precision-landing bounds

Every `sil-precision` run must, on top of the simulator's verdict:

* be scored against TP-1 (`target_pad_id = 2`);
* end with fsw in LANDED. HARD_IMPACT leaves fsw in ABORT and never LANDED
  ([icd.md](icd.md) section 7), so this rules it out;
* stay within the four numeric bounds below.

Each bound comes from a local campaign of the same scenario, sequence and code (this
branch on 2d43dc9): **precision_landing seeds 1-100, each wind variant seeds 1-50, all
200 runs landed on TP-1 within the 1.0 m score**. Margins over the worst run of that
campaign: the guidance-relative miss and the touchdown speeds get worst × 1.2, rounded up
to the next 0.05; the truth miss gets worst + 0.10 m, rounded up to the next 0.05 m and
capped at the scenario's 1.0 m limit. A relative margin would pass the limit there: the
truth miss is dominated by each seed's GNSS bias draw (σ 0.3 m per axis), which
navigation does not estimate yet, so it is as large as the bias wherever guidance is good.

| Scenario (campaign) | Quantity | Worst in the campaign | Bound | CI seeds: worst |
|---|---|---|---|---|
| `precision_landing` (seeds 1-100) | truth miss | 0.838 m (seeds 6, 36) | 0.95 m | 0.838 m (seed 6; 0.816 m on CI) |
| | guidance-relative miss | 0.271 m (seed 88) | 0.35 m | 0.253 m (seed 6; 0.240 m on CI) |
| | touchdown down | 0.539 m/s (seed 58) | 0.65 m/s | 0.529 m/s |
| | touchdown lateral | 0.213 m/s (seed 5) | 0.30 m/s | 0.213 m/s (seed 5) |
| `precision_headwind` (seeds 1-50) | truth miss | 0.879 m (seed 6) | 1.0 m | 0.879 m (seed 6) |
| | guidance-relative miss | 0.302 m (seed 6) | 0.40 m | 0.302 m (seed 6) |
| | touchdown down | 0.531 m/s (seed 21) | 0.65 m/s | 0.529 m/s |
| | touchdown lateral | 0.220 m/s (seed 15) | 0.30 m/s | 0.13 m/s |
| `precision_crosswind` (seeds 1-50) | truth miss | 0.852 m (seed 20) | 1.0 m | 0.81 m (seed 6) |
| | guidance-relative miss | 0.223 m (seed 6) | 0.30 m | 0.223 m (seed 6) |
| | touchdown down | 0.532 m/s (seed 21) | 0.65 m/s | 0.529 m/s |
| | touchdown lateral | 0.190 m/s (seed 30) | 0.25 m/s | 0.10 m/s |

"CI seeds: worst" is from the development host; the CI runner's values are in the
`sil-precision` job summary (see Determinism above for why they can differ). Seed 6 is in the wind CI sets because it is the worst guidance-relative miss of both wind
campaigns. The campaigns, as the results table prints them:

| Campaign | Seeds | Landed on target | Truth miss min / med / max | Guidance-relative miss min / med / max | Touchdown down med / max | Touchdown lateral med / max | Propellant LAND_AT → touchdown min / med / max |
|---|---|---|---|---|---|---|---|
| precision_landing | 1-100 | 100/100 on TP-1 | 0.04 / 0.38 / 0.84 m | 0.01 / 0.11 / 0.27 m | 0.52 / 0.54 m/s | 0.08 / 0.21 m/s | 90.2 / 91.7 / 98.2 kg |
| precision_headwind | 1-50 | 50/50 on TP-1 | 0.04 / 0.38 / 0.88 m | 0.00 / 0.10 / 0.30 m | 0.52 / 0.53 m/s | 0.09 / 0.22 m/s | 90.4 / 91.4 / 100.4 kg |
| precision_crosswind | 1-50 | 50/50 on TP-1 | 0.03 / 0.37 / 0.85 m | 0.01 / 0.11 / 0.22 m | 0.52 / 0.53 m/s | 0.08 / 0.19 m/s | 90.2 / 91.7 / 98.2 kg |

Overruns in those campaigns (293 over 78 of the 100 calm runs, on a host under a load
average of about 22 from other work) are host load and are not part of the bounds.

**Re-deriving.** After a change that moves the numbers on purpose (the navigation bias
states will take the truth miss down; trimming out the lateral CoM offset will move both
misses), fly the campaigns again, read the worst cases from the table, apply the same
margins and update `precision_bounds.toml`, this table and the `derivation` strings:

```sh
seq=config/sequences/precision_landing.toml
scripts/sil.sh --scenario sim/scenarios/precision_landing.toml --sequence $seq --seeds 1-100 --jobs 8 --out out/bounds/precision_landing
scripts/sil.sh --no-build --scenario sim/scenarios/precision_headwind.toml --sequence $seq --seeds 1-50 --jobs 8 --out out/bounds/precision_headwind
scripts/sil.sh --no-build --scenario sim/scenarios/precision_crosswind.toml --sequence $seq --seeds 1-50 --jobs 8 --out out/bounds/precision_crosswind
tools/sil/stage2_table.py out/bounds/precision_landing out/bounds/precision_headwind out/bounds/precision_crosswind --per-seed
```

## Wind scenarios

[`precision_headwind.toml`](../sim/scenarios/precision_headwind.toml) and
[`precision_crosswind.toml`](../sim/scenarios/precision_crosswind.toml) are
`precision_landing.toml` with only `[scenario]` and `[wind]` changed: a steady 6 m/s wind
against the divert (from TP-1 towards LP-1, (−4.8, −3.6) m/s) or across it (to its right,
(3.6, −4.8) m/s). Turbulence is Dryden only (`gust_sigma_mps = 0`), with W20 set to the
mean wind, 6 m/s: MIL-F-8785C defines W20 as the mean wind speed 20 ft above ground, and
the simulator's steady wind does not vary with height, so the mean wind at 20 ft is the
steady wind. That gives σ_w = 0.6 m/s and σ_u ≈ 1.1 m/s at 20 m. (`precision_landing.toml`
itself keeps its deliberately harsh light-turbulence W20 of 7.7 m/s on a 2.24 m/s wind,
[sim/models.md](sim/models.md).) Keep the two files in step with `precision_landing.toml`;
`test_stage2_tools.py` checks the sweep's generated scenarios the same way.

## Tools

All in [`tools/sil/`](../tools/sil), Python standard library only (3.11 or newer for
`tomllib`), tested by `python3 -m unittest discover -s tools/sil`.

### Results table (`stage2_table.py`)

```sh
tools/sil/stage2_table.py out/sil-precision/precision_landing out/sil-precision/precision_headwind \
  out/sil-precision/precision_crosswind [--per-seed] [--out table.md]
tools/sil/stage2_table.py "Calm=out/a" "Headwind 6 m/s=out/b"    # labels
```

One markdown row per campaign (`report.json`): runs landed on the target pad, runs
passed, truth miss and guidance-relative miss (min / median / max), touchdown vertical and
lateral speed (median / max), propellant from LAND_AT to touchdown (min / median / max)
and overruns (total, and runs with any). Failed runs are listed with their reasons;
`--per-seed` adds a table per campaign with every seed and its GNSS bias. It ends with the
command that flew each campaign and the command that generated the table.

### Wind-envelope sweep (`wind_sweep.py`)

```sh
scripts/sil.sh --seeds 1                     # builds hs-fsw and hs-sim once
tools/sil/wind_sweep.py --speeds 0,3,6,9,12 --seeds 1-10 --jobs 8 --out out/wind-sweep
```

For each mean wind speed and direction (`--directions head,cross`) it generates a scenario
from `precision_landing.toml` with only the wind changed (steady wind, no Gauss-Markov
gusts, Dryden W20 equal to the mean wind) into `out/wind-sweep/scenarios/`, flies the
seeds (0 m/s once, shared by both directions) and writes `sweep.md`, `sweep.json` and
`sweep.svg`: landed fraction, truth miss and guidance-relative miss against wind speed, and
for every point the touchdown speeds, the largest tilt, the propellant and **why runs
failed**. A failed run is classified from its summary and truth log: LAND_AT refused (no
divert, with the distance to the pad and the drift off LP-1 at the LAND_AT time), missed
the pad centre by more than 1 m, touchdown too fast, tipped over, fsw ABORT.
`--report-only` re-renders from existing campaigns.

**First results** (this branch on 2d43dc9, seeds 1-10 per point, 170 runs):

| Mean wind (= W20) | Headwind: landed | truth / guidance-relative miss, median (max) | touchdown lateral max | Crosswind: landed | truth / guidance-relative miss, median (max) | touchdown lateral max |
|---|---|---|---|---|---|---|
| 0 m/s | 10/10 | 0.35 (0.82) / 0.14 (0.24) m | 0.17 m/s | 10/10 | (the same runs) | |
| 5 m/s | 10/10 | 0.39 (0.87) / 0.13 (0.28) m | 0.17 m/s | 10/10 | 0.38 (0.81) / 0.14 (0.21) m | 0.16 m/s |
| 10 m/s | 10/10 | 0.38 (0.74) / 0.14 (0.22) m | 0.19 m/s | 10/10 | 0.39 (0.80) / 0.16 (0.24) m | 0.17 m/s |
| 15 m/s | 10/10 | 0.38 (0.83) / 0.20 (0.30) m | 0.19 m/s | 10/10 | 0.37 (0.78) / 0.20 (0.31) m | 0.21 m/s |
| 20 m/s | 10/10 | 0.39 (0.82) / 0.28 (0.34) m | 0.32 m/s | 10/10 | 0.38 (0.81) / 0.30 (0.42) m | 0.28 m/s |
| 25 m/s | 10/10 | 0.44 (0.98) / 0.41 (0.58) m | 0.47 m/s | 10/10 | 0.39 (0.81) / 0.41 (0.73) m | 0.38 m/s |
| 30 m/s | 10/10 | 0.36 (0.55) / 0.39 (0.79) m | 0.50 m/s | 9/10 | 0.49 (1.10) / 0.47 (0.99) m | 0.38 m/s |
| 35 m/s | 7/10 | 0.56 (1.69) / 0.45 (1.61) m | 0.58 m/s | 7/10 | 0.87 (1.22) / 0.76 (1.26) m | 0.49 m/s |
| 40 m/s | 2/10 | 1.17 (56.9) / 1.13 (56.5) m | 0.67 m/s | 7/10 | 0.61 (1.31) / 0.64 (1.19) m | 0.73 m/s |

Where and why it stops landing:

* **Up to 15 m/s nothing changes** that the seeds can tell apart: the truth miss stays
  at the GNSS bias (median 0.38 m) and the guidance-relative miss at 0.13-0.20 m.
* **From 20 m/s the tracking error grows**: the guidance-relative miss doubles by 25 m/s
  (median 0.41 m, max 0.58 / 0.73 m) and the touchdown lateral speed approaches the
  0.5 m/s limit (0.47 m/s at 25 m/s headwind, 0.50 m/s at 30). The truth miss does not
  grow as fast because the guidance error is independent of the GNSS bias and sometimes
  cancels it. Propellant from LAND_AT to touchdown rises from 91 kg to 112 kg (headwind,
  30 m/s).
* **The edge is 30-35 m/s.** The first failures are misses just over the 1.0 m score
  (crosswind 30 m/s seed 7, 1.10 m; 35 m/s: 1.06-1.69 m), then touchdowns over the
  0.5 m/s lateral limit; the largest airborne tilt reaches 16-17°, the tracker's 16° limit
  in DIVERT and TERMINAL_DESCENT, so the vehicle runs out of lateral authority against the
  wind and the turbulence (σ_u ≈ 6.3 m/s at 20 m height in a 35 m/s wind). Two of those runs end with fsw in
  ABORT (its own HARD_IMPACT check on the last metre).
* **At 40 m/s headwind the divert often never starts**: during the climb and the hover
  the stage-1 position hold is blown 19-28 m downwind of LP-1, which puts TP-1 69-78 m
  away, outside the glide-slope cone over the gate (about 68 m from a 20 m hover), so fsw
  refuses LAND_AT (seeds 2, 3, 6) and the vehicle lands where it is, 54-57 m from TP-1.
  The crosswind does not push the vehicle away from TP-1, so it keeps diverting at 40 m/s
  (7/10).

The full table, the failed runs one by one and the plot are in `out/wind-sweep/` after
`tools/sil/wind_sweep.py --speeds 0,5,10,15,20,25,30,35,40 --seeds 1-10 --jobs 10`.

### Trajectory plot (`plot_tracks.py`)

```sh
tools/sil/plot_tracks.py out/sil-precision/precision_landing --max-runs 20 --out tracks.svg
```

An SVG with two panels: the truth tracks of every run from above with LP-1, TP-1 and
their 3 m landing zones (and the steady-wind arrow), and a close-up of TP-1 with the
touchdown scatter (truth, and truth + GNSS bias, joined by a line), the scenario's 1.0 m
precision circle and the median truth miss. CI writes it for the calm campaign into the
`sil-precision-report` artifact.

### Demo GIF (`tools/demo-gif/`)

```sh
tools/demo-gif/make_demo_gif.sh --seed 7 --out out/demo-gif/precision_landing.gif
```

A GIF of the ground-station dashboard during a real SIL precision landing; never the
fake vehicle:

1. **Record**: `hs-ground live` records while `hs-fsw --sequence
   config/sequences/precision_landing.toml` flies against `hs-sim --scenario
   sim/scenarios/precision_landing.toml --seed N --pacing realtime` (about 45 s).
2. **Replay** the recording faster than real time: `hs-ground replay --speed 4x
   --exit-at-end`, on its own ports.
3. **Capture** headlessly: [`capture.mjs`](../tools/demo-gif/capture.mjs) (Node ≥ 22, no
   npm packages) starts a Chromium-based browser headless, opens the dashboard as soon as
   the replay serves it, overlays the caption (scenario, seed, `LAND_AT TP-1`, replay
   speed) and saves a screenshot every 1/fps s of wall time. The viewport (1280 × 2000)
   holds every panel, the divert map and the navigation-error charts included.
4. **Assemble** with ffmpeg (palette generation, 128 colours, the last frame held 2 s),
   shrinking the width until the file is under `--max-mb` (5).

Options: `--speed`, `--fps`, `--width`, `--max-mb`, `--port-base`, and `--node`,
`--chrome`, `--ffmpeg` (or `HS_NODE`, `HS_CHROME`, `HS_FFMPEG`). On WSL it finds and uses
the Windows `node.exe`, `chrome.exe` (or Edge) and `ffmpeg.exe`, converting their paths
with `wslpath`; the dashboard is reached through WSL's localhost forwarding. Seed 7 at 4x
and 5 fps gives 45 frames and a 2.7 MB GIF, 960 px wide. The dashboard must be built first
(`cd ground/web && npm ci && npm run build`).

The stage-2 images (results table, sweep, track plot, GIF) are regenerated on the final
main for the README; drafts stay out of the repository.
