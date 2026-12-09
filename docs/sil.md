# SIL campaigns and integration tests

Software-in-the-loop (SIL) campaigns fly the real flight software (`hs-fsw`) against the
real simulator (`hs-sim`) in lockstep, one process pair per run, as fast as the host
allows (afap pacing). This page covers the campaign runner, the CI jobs built on it, the
stage-2 precision-landing bounds and how they were set, the Monte Carlo campaigns of
stage 3, and the tools that turn campaigns into results tables, plots and the dashboard
demo GIF.

## Runner

`scripts/sil.sh` builds `hs-fsw` (RelWithDebInfo) and `hs-sim` (release) and runs
[`tools/sil/hs_sil.py`](../tools/sil/hs_sil.py) (Python standard library; `--bounds`
needs Python 3.11 for `tomllib`). Each run gets its own UDP port slot, so `--jobs N` runs
N pairs at once. Per campaign it writes `report.json`, `report.md` and one directory per
seed (`seed-NNNN/`: `commands.txt`, `fsw.log`, `sim.log`, `events.csv`,
`sim/summary.json`, `sim/truth.csv`, and with `--record-sensors` the sensor replay log
`sim/sensors.hssens`). The runner deletes a seed's `sim/` before flying it, so a crashed
run cannot leave an earlier campaign's outputs to be scored or cross-checked. It also binds
the run's ground port (port base + 100, which no ground station uses in SIL) and decodes
fsw's `TelemetryEvent` packets into `events.csv` (mode changes, faults, command acks);
the telemetry state on the same port is discarded.
**Port bases.** The runner's default port base is 41000. Every other process defaults to
47100 (icd.md section 2), the base an interactive session (the demo, a ground station)
uses. A campaign flown at `--port-base 47000`, as fdir.md section 7.4 has the weekly
campaigns do, puts slot 0 at 47000-47199 (47000-47399 with the 400-port fault slots), which
covers 47100. That does no harm in CI, but locally a campaign at that base must not run
beside an interactive session on the default ports.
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
speeds and propellant. After the gimbal trim (3aefc69), seven seeds that overran 8-18
times at `--jobs 8` (calm 23, 73, 88; headwind 8, 46; crosswind 22, 34) flew a
byte-identical `truth.csv` at `--jobs 1` with no overrun; their `summary.json` differed
only in wall-clock fields (fsw's cycle-time maximum and overrun count, the link's round
trip and retransmissions, the speed factor and the wall time). On that idle host the
longest fsw cycle is the first full divert plan, 2.2-3.3 ms of the 10 ms budget; re-plans
take at most 2.5 ms.

**Across hosts it is bit-identical.** CI and the development host fly every SIL
campaign CI runs to the same bytes (code of #22, 2026-12-09):

| Campaign | `truth.csv` | Sensor log (`.hssens`) | `summary.json`, `report.json` | Other |
|---|---|---|---|---|
| `sil-hover` | 10/10 | 10/10 | 10/10 and 1/1 | `nav_check.json` 1/1 |
| `sil-dispersed` (hover, hold30) | 13/13 | 13/13 | 13/13 and 2/2 | `nav_check.json`, `nav_drift.json` 1/1 |
| `sil-precision` | 18/18 | 18/18 | 18/18 and 3/3 | `events.csv` 18/18 |
| `sil-faults` | 21/21 | 21/21 (frames fsw received) | 21/21 | see below |

The JSON files are compared outside the fields that measure the host, not the flight:
fsw's cycle times and overruns, the link's round trips, retransmissions and hello count,
the speed factor and the wall time, the host's CPU count, and the output paths and
ports. In `sil-faults`, the fault relay's `relay.json` (and the `nav_invalid_*_met_s` that `sil_faults.py`
reads from it) can differ by one frame (0.01 s): the relay stamps each fsw event with
the MET of the last sensor frame it relayed, and telemetry is not part of the lockstep,
so which frame it has relayed when the event arrives is a race. The events themselves,
the fault window and the flight are identical.

The hosts compared:

| | CI | Development host |
|---|---|---|
| OS | `ubuntu-26.04` runner image, pinned for every job in `ci.yml` | Ubuntu 24.04 (WSL 2) |
| glibc | 2.43 | 2.39 |
| C++ compiler (hs-fsw) | GCC 15.2 | GCC 13.3 |
| Rust (hs-sim, nav) | rustc 1.100.1 | rustc 1.100.1 |
| CPU | AMD EPYC 7763 in this run (the runner's CPU varies; earlier runs had an EPYC 9V74) | AMD Ryzen 7 7800X3D |

**Why it was not bit-identical before.** The last bit of `hypot` changed between glibc
2.39 and 2.43; every other libm function the simulator and fsw call (sin, cos, sin_cos,
tan, acos, atan2, ln, log1p, exp, pow/powf and sqrt; 2²¹ inputs per domain, through
Rust std and C++ `<cmath>`) fingerprints bit-identically on both. The first difference
was 1 ULP in the IMU specific force at liftoff, from the simulator's leg-friction cap,
and a discrete re-plan amplified it: calm seed 6 adopted 41 plans locally against 40 on
CI before the gimbal trim, 0.838 m truth miss against 0.816 m. The simulator and fsw now
compute `sqrt(x * x + y * y [+ z * z])` (`hypot2`/`hypot3` in
[`sim/src/math.rs`](../sim/src/math.rs) and
[`fsw/include/hoverslam/linalg.hpp`](../fsw/include/hoverslam/linalg.hpp)): `sqrt`, `+`
and `*` are correctly rounded under IEEE 754, so the result does not depend on libm. What is
given up is `hypot`'s protection against overflow and underflow (above about 1e154 and
below about 1e-154), which no distance, speed or force in a flight comes near. The gate
in `tools/sil/hs_sil.py` uses the same expression, since CPython's `math.hypot` has its
own algorithm per Python version. The navigation filters (C++, Rust and the Python
reference) never called `hypot`.

**What can still break the identity:**

* **The compiler and its version.** GCC 13.3 and 15.2 give the same hs-fsw results today,
  but another compiler may evaluate floating-point expressions differently. Rust is not
  pinned (`rust-toolchain.toml` follows `stable`, and so does CI), so the two hosts can
  run different rustc versions after a release; compare `rustc --version` first.
* **The flags.** fsw builds with `-ffp-contract=off`, so no `a * b + c` becomes an FMA,
  and Rust never contracts. `-ffast-math`, `-ffp-contract=fast`, `-march=native` or a
  different optimisation level for either language can change results.
* **The CPU features and libm.** sin, cos, exp, pow and the others are not correctly
  rounded; glibc picks an implementation per CPU at load time (ifunc: both hosts take
  the FMA variants) and may change one in a new version, as it did `hypot`. A CPU
  without FMA, or a glibc that changes one of those functions, can differ. The host
  fingerprint below shows it.
* **The Python version** for the tools' own numbers (`tools/sil`, `tools/nav`): not the
  flight, but reported values computed with library functions other than sqrt.

So the bounds keep a margin over the spread of a large campaign, not over one host's
value for the CI seeds (the worst cases come from 50-100 seeds). Perturbing a seed, for
example by 1-100 ULP in `L_uv`, redraws its guidance error but not its GNSS bias draw;
450 such perturbations of the 18 CI runs all stayed inside the bounds. A runner image
gives repeatable numbers for given code, so the bounds catch regressions, not noise;
bump the image only in a PR that compares its flights with the development host's (or
re-flies the bounds campaigns).

**Host fingerprint.** [`scripts/host-fingerprint.sh`](../scripts/host-fingerprint.sh)
prints the CPU (`lscpu`), the glibc version and the CPU features its dispatch enabled
(`ld.so --list-diagnostics`), the toolchains, and the libm fingerprint of
[`sim/examples/libm_fingerprint.rs`](../sim/examples/libm_fingerprint.rs): hashes of the
bit patterns of `d.powf(1.2)`, `d.powf(0.4)`, `exp(-dt v / L)` and
`dryden_low_altitude` over heights 3.000-30.000 m in 1 mm steps, through the simulator's
own code, plus dense sweeps of `powf` and `exp` over the same ranges. `sil-precision`
runs it and uploads the full listing (`libm-fingerprint.txt`); run it locally and compare
the hashes. Equal hashes are necessary, not sufficient: the fingerprint covers the
functions on the wind model's path, not every libm call. To check a host, fly the CI
campaigns and compare `truth.csv` and the sensor logs with CI's (every SIL job uploads
them as `truth-*` and `sensor-logs-*` artifacts).

For each precision run the runner also reports, beyond `summary.json`:

| Metric | Source |
|---|---|
| Truth miss | `landing.miss_distance_m`: base centre at touchdown to the target-pad centre |
| Guidance-relative miss | \|touchdown + GNSS horizontal bias − pad\|, with the bias from `summary.json` `dispersions`: where guidance put the *estimate*, the part guidance controls ([docs/fsw/guidance.md](fsw/guidance.md), "GNSS position bias") |
| Propellant, LAND_AT to touchdown | `truth.csv`: mass at the last sample before the commanded mode becomes DIVERT, minus the mass at the touchdown tick |
| Landed on target, fsw final mode | the verdict flags; the `hs-fsw: exit ..., final mode ...` line |
| Mode sequence | `truth.csv`: the commanded mode of every row, repeats collapsed (BOOT > IDLE > ... > LANDED) |
| fsw events, faults raised | `events.csv`, fsw's `TelemetryEvent` stream; complete when as many arrive as fsw reports sending (`events N`) and fsw dropped none |

## CI jobs

| Job | Flies | Gates | Artifacts |
|---|---|---|---|
| `sil-hover` | `hover.toml` + `hover_demo` sequence, seeds 1-10 | the simulator's verdict; nav flight check ([nav.md](nav.md) 11.2) | `sil-hover-report`, `sensor-logs-hover` |
| `sil-precision` | `precision_landing.toml` + `precision_landing` sequence, seeds 1-10; `precision_headwind.toml` and `precision_crosswind.toml`, seeds 1-3 and 6 | the simulator's verdict (TP-1 `landing_position_ok` and `precision_landing_ok` included), the mode and fault gate and the bounds of [`tools/sil/precision_bounds.toml`](../tools/sil/precision_bounds.toml); also prints the host fingerprint | `sil-precision-report` (results table, track plot, reports, summaries, logs, `events.csv`, `libm-fingerprint.txt`), `sensor-logs-precision` |
| `sil-dispersed` | `hover_dispersed.toml` + `hover_demo` sequence, seeds 1-10, and seeds 1-3 with the `hover_hold30` sequence (30 s on the pad before LAUNCH) | the simulator's verdict; nav flight check, dispersed campaign, and the drift test ([nav.md](nav.md) 11.2) | `sil-dispersed-report`, `sensor-logs-dispersed` |
| `sil-faults` | `hover.toml` + `hover_demo` sequence with `hs-fsw-fault-relay` between hs-sim and hs-fsw corrupting what fsw receives: seven sensor-fault cases, and the stalled-descent case on `precision_landing`, seeds 1-3 ([fsw/README.md](fsw/README.md), "Sensor faults"); in a step of its own, issue #18's altimeter under-read near the ground (`--cases altimeter-under-read`, seeds 1-3; not in the cross-check's logs) | every flight touches down inside the simulator's limits without HARD_IMPACT | `sil-faults-report`, `sensor-logs-faults` (the frames fsw received) |
| `sil-fdir` | the stage-3 per-push sample of [fdir.md](fdir.md) section 7.1 (`scripts/sil-fdir.sh`, `tools/sil/sil_fdir.py`, cases in [`tools/sil/fdir_cases.toml`](../tools/sil/fdir_cases.toml)): the catalogue cases S1-S14, S9c, L1-L5 and C1 of `sim/scenarios/faults/cases.toml` on seed 1 (hs-sim's per-unit and leg-switch faults, simplex, measurement management on; S3 with a ground ABORT 4 s into DIVERT, C1 a 60 s hover), the three abort cases of section 4.5 on seeds 1-3 (relay faults, the stage-2 precision mission, management off), and the long-mission height cases H1-H4 of section 4.3 on seeds 1-2 (hover to 50 m, 60 s of hover, a height fault 0.3 s after `DESCENT`; management off on unit A and on with every unit) | every flight safe (its class of section 7.2); each case's required and forbidden modes and faults; the isolation it names (unit, reason) within its latency bound, from a management replay of the frames fsw received; C1's monitor flag; the height cases land with at least the 40 kg propellant reserve; the 9-state NEES under the chi-square 99 % bound for 2 s after an IMU isolation | `sil-fdir-report` (report, `results.json`, summaries, events, replays), `sensor-logs-fdir` (the frames fsw received) |
| `sil-triplex` | `precision_landing.toml` + `precision_landing` sequence, seeds 1-3 in simplex and in triplex (hs-voter running three `hs-fsw --replica k`), the channel-fault cases X1-X5 and X7 of [fdir.md](fdir.md) section 6.3 and RT, a fault-free triplex flight in real time, on seed 1 (the real-time flights last, alongside each other only) (`scripts/sil-triplex.sh`, `tools/sil/sil_triplex.py`; each flight on its own 200-port slot above `--port-base`, default 26000, below the ephemeral port range) | the triplex `truth.csv` byte-identical to the simplex flight of its seed (X7, real time, excepted); fault-free: every vote UNANIMOUS and the replicas' downlinks byte-identical; the faulted channel isolated as the case says and every other channel LIVE, with no omission, answer time under 100 ms and planner wait under 1 s; no NO_MAJORITY; every deadline miss a host overrun (X7: at least one host overrun, no isolation); RT: the landing, no channel isolated and the downlinks byte-identical, its answer times, deadline misses and host overruns reported; each X3 flip, into a word the cycle carries forward, isolated; X4c answered once on the ground; the simulator's verdict | `sil-triplex-report` (report, voter summaries, logs) |
| `nav-crosscheck` | ten cells, {default, variant} configuration × {hover, dispersed, precision, faults, fdir} logs: each `sensor-logs-*` artifact replayed by the Python reference, the Rust filter and fsw's C++ filter (`hs-fsw-nav-replay`); the reference vector in the hover cells, the section 10.1 conformance logs and the end-to-end tests in the default hover cell, the synthetic log of `tools/nav/testdata/synthetic` in the faults cells | frame-by-frame agreement ([nav.md](nav.md) 8.3); exactly 10 hover, 13 dispersed, 18 precision, 25 faults-cell logs (24 flights and the synthetic log) and 29 fdir logs (the `sil-fdir` flights but S2 and the height cases, [nav.md](nav.md) 10.3; `--expect-logs`) | `nav-crosscheck-report-<pass>-<logs>` |
| `nav-crosscheck-summary` | | every cross-check cell passed; merges their summaries into one job summary | |

All jobs run on the `ubuntu-26.04` runner image, pinned in `ci.yml` (see Determinism); a
new job must use it too. The five sensor-log artifacts fail their upload when they hold no
log, and the cross-check fails unless each cell finds the expected number of logs, so a
SIL job that stops recording cannot shrink the cross-check unnoticed.

`sil-precision` runs the three campaigns as separate steps that each run even if an
earlier one failed, then writes the stage-2 results table and the track plot into the job
summary and the artifact. Its sensor logs go to the cross-check: the divert's attitude and
rate excursions excite the lever-arm terms that the variant pass exists for, which a hover
barely reaches. On the development host the three campaigns take about 6 s of wall time
after the build. The Python reference takes about 13 s per precision log locally and about
twice that on CI, so one pass over all 28 logs took about 4 min on CI with 4 jobs (8 min
for both passes in one job); split into four parallel cells,
each takes 1.3-2.1 min (2.2 min with the summary job, against 8.3 min for the single
job), and the whole CI run went from 11.0 to 4.5 min. Since #13 every cell also builds and
runs fsw's C++ replay tool, and the two faults cells replay the fault flights (21 then,
30 since the three DIVERT and TERMINAL_DESCENT cases) and the synthetic log. With #16's two dispersed cells and #19's faster reference, the eight cells
take 1.6-2.5 min each (run 48058533840), and `sil-faults` takes 0.8 min with its build.

## Precision-landing bounds

Every `sil-precision` run must, on top of the simulator's verdict:

* be scored against TP-1 (`target_pad_id = 2`);
* end with fsw in LANDED, or in IDLE right after LANDED (`truth.csv`'s mode sequence ends
  LANDED > IDLE): fsw returns to IDLE 5 s after touchdown on a timer
  (`landed_settle_s`), so a run the simulator ends later than that, because the vehicle
  has not settled on its legs in a strong wind, ends in IDLE. HARD_IMPACT leaves fsw in
  ABORT and never LANDED ([icd.md](icd.md) section 7), so this rules it out; an IDLE
  without LANDED before it fails;
* never enter ABORT (`forbidden_modes`): not in `truth.csv`'s commanded mode and not as a
  `MODE_CHANGE` event. Every other ABORT (commanded, fault-triggered, a future fsw
  self-abort) descends and still ends in LANDED, so the final mode alone would pass it;
* fly exactly HOVER > DIVERT > TERMINAL_DESCENT > LANDED from LAND_AT on, optionally
  followed by IDLE (`land_at_modes`, from `truth.csv`). A DIVERT_ABANDONED that lands where the vehicle is
  shows DESCENT after DIVERT and fails;
* raise no fault (`forbid_faults`, from fsw's event stream, which must arrive complete)
  except LOOP_OVERRUN (`allowed_faults`). LOOP_OVERRUN is raised by any cycle over the
  10 ms wall-clock budget: in afap SIL it measures the host, and flights with and without
  overruns are bit-identical (Determinism above). In two passes of the 200 campaign runs
  at `--jobs 8` on the development host, 143 and 129 runs raised it (calm 59 and 46 of 100,
  headwind 47 and 37 of 50, crosswind 37 and 46 of 50; it depends on the host's load) and
  no run raised any other fault or entered ABORT. At `--jobs 1` no run overruns. The results
  table reports overruns and the longest cycle;
* stay within the four numeric bounds below: the truth miss, the **fsw-estimated miss** and
  the two touchdown speeds. The touchdown speeds (and the tilt the reports show) are the
  largest over every touchdown of the run, so a hop cannot hide a harder first contact
  behind a softer last one: `summary.json` lists each contact in `touchdowns` (time, down
  speed, lateral speed, tilt, position) and their per-field maxima in `touchdown_envelope`.
  The maxima may come from different contacts; each bound limits one quantity, so the
  envelope within the bounds means every contact within every bound. The miss is the latest
  touchdown's, where the vehicle came to rest. A summary without `touchdowns` and
  `touchdown_envelope` (an older hs-sim) fails the run rather than fall back to the latest
  touchdown. `fsw/tests/sil_faults.py`, `tools/sil/wind_sweep.py` and
  `tools/sim/standalone_table.py` judge every contact the same way. Until #20 the gate read the latest touchdown only (the wind
  sweep's two hops, Wind-envelope sweep below, reported a touchdown at 0.001 and 0.018 m/s
  down after a first contact at 0.53 and 0.52 m/s).

and every campaign of at least 4 runs must keep the **median** truth miss and the median
fsw-estimated miss of its runs within the table's two median bounds (Median bounds, below).

The fsw-estimated miss is the miss as fsw believes it: the distance from fsw's own estimate
of the base centre in its first LANDED telemetry packet (`TelemetryState`, APID 0x100: the
CoM estimate minus the body axis times `geometry.com_height_above_base_m`) to the target
pad. The runner keeps that packet from fsw's telemetry stream and writes it to
`fsw_landed.json` in the run directory; a run without one fails the bound. It replaces the
guidance-relative miss of the first bounds (|touchdown + GNSS bias − pad|), which assumed
that the estimate carries the whole GNSS bias and stopped meaning anything once the
19-state filter estimated the bias on the pad (#16). The truth miss bounds what the
vehicle did; the fsw-estimated miss bounds what guidance and the touchdown logic did with
fsw's own picture, so a regression in either shows up in its own number.

Every table must set every key; a missing or unknown key, mode or fault name stops the
campaign (exit 2). A non-finite value fails its bound.

**How the bounds are set.** `tools/sil/derive_bounds.py` (Tools, below) derives each bound
from a local campaign of the same scenario, sequence and code: **precision_landing seeds
1-100, each wind variant seeds 1-50**, flown without bounds; every run must land on TP-1
within the 1.0 m score or the derivation stops. The margin rule is the first bounds' (#15)
over the worst run of the campaign:

* fsw-estimated miss and touchdown speeds: worst × 1.2, rounded up to the next 0.05;
* truth miss: worst + 0.10 m, rounded up to the next 0.05 m and capped at the scenario's
  1.0 m limit.

CI and the development host fly every seed byte-identically (Determinism, above), so the
margins do not have to cover host noise, only real changes: a change that moves a worst
case by more than its margin is a finding. The same 200 runs are then flown again under
the bounds file and must all pass (`scripts/stage2-results.sh`, step `precision`).

The bounds, derived by `scripts/stage2-results.sh --write-bounds --jobs 4` on commit 3c1bb7a
(main at 13bbe59, #21, with this PR's tools; the flights are bit-identical to those of its
first run on d5005f2, so the numbers did not change). "Before" is the file on 13bbe59, whose
fsw-estimated miss did not exist and whose guidance-relative miss was ungated. The same 200
runs flown again under them: 200 of 200 pass, and none raises any fault, LOOP_OVERRUN
included.

| Scenario (seeds) | Quantity | Worst in the campaign | Bound | Before |
|---|---|---|---|---|
| `precision_landing` (1-100) | truth miss | 0.283 m (seed 36) | 0.4 m | 0.95 m |
|  | fsw-estimated miss | 0.134 m (seed 12) | 0.2 m | ungated |
|  | touchdown down | 0.528 m/s (seed 48) | 0.65 m/s | 0.65 m/s |
|  | touchdown lateral | 0.082 m/s (seed 3) | 0.1 m/s | 0.25 m/s |
| `precision_headwind` (1-50) | truth miss | 0.300 m (seed 36) | 0.45 m | 0.95 m |
|  | fsw-estimated miss | 0.107 m (seed 28) | 0.15 m | ungated |
|  | touchdown down | 0.527 m/s (seed 48) | 0.65 m/s | 0.65 m/s |
|  | touchdown lateral | 0.074 m/s (seed 36) | 0.1 m/s | 0.25 m/s |
| `precision_crosswind` (1-50) | truth miss | 0.285 m (seed 36) | 0.4 m | 1 m |
|  | fsw-estimated miss | 0.143 m (seed 12) | 0.2 m | ungated |
|  | touchdown down | 0.527 m/s (seed 48) | 0.65 m/s | 0.65 m/s |
|  | touchdown lateral | 0.077 m/s (seed 3) | 0.1 m/s | 0.25 m/s |

### Median bounds

The per-run bounds come from the worst run of 50 or 100 seeds, but CI flies 10 and 4 of
them, whose worst runs are about half as far out. A systematic error moves every run
without making any one of them an outlier: with fsw aiming 0.10 m east of TP-1, all 18 CI
runs passed the per-run bounds while their median fsw-estimated miss went from 0.047 m to
0.129 m (#23's review). The median moves with such an error and barely depends on which
seeds fly, so each scenario's table also bounds two medians over a campaign:
`max_median_truth_miss_m` and `max_median_fsw_miss_m`. `hs_sil.py` checks them after the
last run of a campaign of at least 4 runs (`MEDIAN_MIN_RUNS`; CI's smallest campaign has
4, and the median of fewer is one or two worst cases, which the per-run bounds cover). A
median over its bound fails the campaign (exit 1) and the report says why; runs without the
value fail on their own and are left out of the median.

**How they are set.** `derive_bounds.py --medians`, over CI's own seeds of each scenario
(`precision_landing` 1-10, the wind variants 1-3 and 6) flown 16 times by
`scripts/stage2-results.sh` with the sensor noise re-seeded (`hs-sim --sensor-noise-salt`
0-15, docs/sim/models.md; salt 0 is the noise CI flies, and the dispersions and wind are the
seed's own). The bound is the largest of the 16 campaign medians × 1.2, rounded up to the
next 0.01 m. The re-seeds stand in for what a benign change does to these seeds: CI's
numbers are repeatable, but any change to the flight redraws the noise each run sees.

The median bounds, derived by `scripts/stage2-results.sh --write-bounds --jobs 4` on commit
3c1bb7a (the medians are new; the per-run bounds above did not change):

| Scenario (CI seeds) | Median of | Campaign medians over salts 0-15 | Salt 0 (CI) | Bound |
|---|---|---|---|---|
| `precision_landing` (1-10) | truth miss | 0.087-0.139 m | 0.097 m | 0.17 m |
|  | fsw-estimated miss | 0.039-0.060 m | 0.047 m | 0.08 m |
| `precision_headwind` (1-3, 6) | truth miss | 0.076-0.204 m | 0.126 m | 0.25 m |
|  | fsw-estimated miss | 0.032-0.067 m | 0.042 m | 0.09 m |
| `precision_crosswind` (1-3, 6) | truth miss | 0.062-0.206 m | 0.115 m | 0.25 m |
|  | fsw-estimated miss | 0.019-0.069 m | 0.056 m | 0.09 m |

The truth-miss medians are wide (the navigation error at touchdown dominates them), so
they guard against a large error such as a navigation regression; the fsw-estimated medians
are the tight ones.

Per scenario rather than pooled over the 18 runs: the 10-seed nominal campaign separates
best (benign medians 0.039-0.062 m over 20 noise re-seeds; with a 0.05 m aim error
0.074-0.095 m over six), while the 4-seed wind campaigns spread more (0.019-0.069 m), and
pooling mixes that spread into the nominal campaign's median.

**What they catch.** fsw built with LAND_AT aiming east of TP-1 by the given offset
(`pad->position_m + Vec3{d, 0, 0}` in `FlightComputer`, never committed), and benign
changes, each flying CI's 18 runs under the committed bounds (benign ones also the 200 bounds
runs):

| Change | Flights | Campaigns passing | Median fsw-estimated miss: nominal / headwind / crosswind | Gate |
|---|---|---|---|---|
| None (this commit, the noise CI flies) | 18 | 3 of 3 | 0.047 / 0.042 / 0.056 m | pass |
| Sensor noise re-seeded, salts 16-19 (not used for the bounds) | 4 × 18 | 12 of 12 | 0.043-0.062 / 0.040-0.054 / 0.034-0.053 m | pass |
| The same, salts 16-18, on the 200 bounds runs | 3 × 200 | 9 of 9 | 0.051-0.056 / 0.049-0.050 / 0.052-0.056 m | pass |
| fsw built at `-O3` (Release) instead of `-O2` | 18 + 200 | 6 of 6 | bit-identical to the first row | pass |
| Turbulence scale length `L_uv` + 1 ULP in the simulator (#15's perturbation) | 18 + 200 | 6 of 6 | 0.047 / 0.042 / 0.056 m | pass |
| Aim 0.03 m east | 18 | 3 of 3 | 0.069 / 0.063 / 0.079 m | pass |
| Aim 0.04 m east | 18 | 3 of 3 | 0.078 / 0.073 / 0.087 m | pass |
| Aim 0.05 m east | 18 | 1 of 3 | **0.086** / 0.082 / **0.096** m | **fail** (nominal, crosswind) |
| Aim 0.07 m east | 18 | 0 of 3 | **0.104 / 0.102 / 0.113** m | **fail** |
| Aim 0.10 m east (all 18 runs pass the per-run bounds) | 18 | 0 of 3 | **0.129 / 0.131 / 0.141** m | **fail** |
| Aim 0.20 m east (15 runs also fail the per-run bounds) | 18 | 0 of 3 | **0.226 / 0.230 / 0.239** m | **fail** |
| Aim 0.05 m east, noise re-seeded, salts 1-5 | 5 × 18 | | | **fails under 4 of 5** (salt 1 passes: 0.074 / 0.033 / 0.057 m) |
| Aim 0.10 m east, noise re-seeded, salts 1-5 | 5 × 18 | | | **fails under 5 of 5** |

Bold: over the median bound (0.08 / 0.09 / 0.09 m). Every benign change passes: 1,126
flights in 36 campaigns, the per-run bounds included.

On the noise CI flies, the smallest aim error caught is **0.05 m** (the nominal and
crosswind medians fire; 0.04 m passes everything). 0.10 m is caught under every noise
tried, 0.05 m under five of six. Smaller systematic errors stay inside the medians'
noise; the per-run bounds still catch a large error in any one run. Only an eastward offset
was tried: TP-1 lies north-east of LP-1 and each seed has its own miss, so an offset in
another direction adds to the median differently and may be caught a little earlier or
later.

**Re-deriving.** After a change that moves the numbers on purpose, run
`scripts/stage2-results.sh --write-bounds --only precision`: it flies the campaigns without
bounds and CI's seeds under the 16 noise salts, rewrites the numbers and the `derivation`
and `median_derivation` strings of `precision_bounds.toml`, flies the 200 runs again under
the new file, and writes both tables above to `out/stage2/bounds.md` with the previous
bounds as a column. A run that fails the mode or fault gate is a finding, not a bound to
widen. By hand:

```sh
seq=config/sequences/precision_landing.toml
for s in precision_landing:1-100 precision_headwind:1-50 precision_crosswind:1-50; do
  scripts/sil.sh --scenario sim/scenarios/${s%%:*}.toml --sequence $seq --seeds ${s#*:} --jobs 4 --out out/bounds/${s%%:*}
done
for salt in $(seq 0 15); do
  for s in precision_landing:1-10 precision_headwind:1-3,6 precision_crosswind:1-3,6; do
    scripts/sil.sh --no-build --scenario sim/scenarios/${s%%:*}.toml --sequence $seq --seeds ${s#*:} --jobs 4       --out out/medians/salt-$salt/${s%%:*} --sim-arg=--sensor-noise-salt=$salt
  done
done
tools/sil/derive_bounds.py out/bounds/precision_* --medians out/medians/salt-*/precision_*   --write tools/sil/precision_bounds.toml
```

## Wind scenarios

[`precision_headwind.toml`](../sim/scenarios/precision_headwind.toml) and
[`precision_crosswind.toml`](../sim/scenarios/precision_crosswind.toml) are
`precision_landing.toml` with only `[scenario]` and `[wind]` changed: a steady 6 m/s wind
against the divert (from TP-1 towards LP-1, (−4.8, −3.6) m/s) or across it (to its right,
(3.6, −4.8) m/s). Turbulence is Dryden only (`gust_sigma_mps = 0`), with W20 set to the
mean wind, 6 m/s: MIL-F-8785C defines W20 as the mean wind speed 20 ft above ground, and
the simulator's steady wind does not vary with height, so the mean wind at 20 ft is the
steady wind. That uniform profile is a simplification: MIL-F-8785C's logarithmic mean-wind
profile would give about 1.24 × W20 at the 20 m hover height (z0 = 0.15 ft) for the same
W20. That gives σ_w = 0.6 m/s and σ_u ≈ 1.1 m/s at 20 m. (`precision_landing.toml`
itself keeps its deliberately harsh light-turbulence W20 of 7.7 m/s on a 2.24 m/s wind,
[sim/models.md](sim/models.md).) Keep the two files in step with `precision_landing.toml`;
`test_stage2_tools.py` checks the sweep's generated scenarios the same way.

## Monte Carlo

[`tools/sil/montecarlo.py`](../tools/sil/montecarlo.py) flies a seeded campaign of SIL
flights, each with its own dispersions and, optionally, one injected fault, and reports the
success fraction with a confidence bound. [`scripts/montecarlo.sh`](../scripts/montecarlo.sh)
builds hs-fsw, the fault relay and hs-sim (release, the build tree of `sil-faults`) and
runs it:

```sh
scripts/montecarlo.sh --campaign tools/sil/campaigns/precision_nominal.toml --jobs 4
scripts/montecarlo.sh --campaign tools/sil/campaigns/precision_relay_faults.toml --jobs 4 --flights 1-500
scripts/montecarlo.sh --campaign tools/sil/campaigns/precision_relay_faults.toml --flights 17 \
  --out out/montecarlo/refly-17                                    # re-fly flight 17 alone
```

### Campaign file

| Table | Key | Meaning |
|---|---|---|
| `[campaign]` | `name`, `scenario`, `sequence` | the default output directory (`out/montecarlo/<name>`), the hs-sim scenario and the fsw sequence |
| | `bounds` | optional bounds file (`precision_bounds.toml`): its per-run bounds and mode and fault gates decide "on target" |
| | `flights`, `seed` | number of flights and the campaign seed |
| | `timeout_s` | wall-clock limit per flight (default 120 s) |
| `[dispersions]` | `mode` | `"scenario"` (default): each flight draws its own hs-sim seed, from which hs-sim draws the scenario's dispersions, wind, turbulence and sensor noise; `"fixed"` with `sim_seed`: every flight flies that seed, so only the fault varies |
| `[faults]` | `model` | `"none"`, or `"one_per_flight"`: one fault per flight, its kind drawn from `[[faults.kinds]]` by `weight` |
| `[[faults.kinds]]` | `kind`, `weight`, ranges | a registered fault kind (below) and its ranges, each `[lo, hi]` drawn uniformly; `onset_s` is counted from fsw's entry into HOVER |
| `[outcome]` | `success` | the outcome classes that count as success (default `["on_target"]`) |
| `[gate]` | `min_success_lower_bound`, `max_tool_failures`, `baseline` | the campaign fails when the success lower bound is below the first, the tool failures exceed the second (default 0), or a flight's class differs from the committed `baseline` (Gate, below) |

Every draw of flight *k* comes from one generator seeded with (campaign seed, *k*):
Python's `random.Random` seeded with a string, which hashes it with SHA-512, and only its
`random()` and `getrandbits()`, which are fixed across Python 3 versions. The hs-sim seed
is drawn first and always, then the fault kind, then the kind's parameters in a fixed order;
drawn values are rounded to 1e-6 before use. So flight *k* does not depend on the number of
flights, the subset flown, the job count or the order: `--flights 1-500` flies the first
half of a 1000-flight campaign exactly, and `--flights k` re-flies flight *k* by itself
(the reports print that command). With the flights' determinism (Determinism, above), a
flight re-flown on another host or by CI gives the same bytes. `--plan-only` prints the
draws without flying. `test_montecarlo.py` pins the first flight of a test campaign, the
first flight of each fault kind of `precision_relay_faults` with the relay arguments it
becomes, and a SHA-256 of `--plan-only --flights 1-1000` of both campaigns, so a change to
the generator, the draw order or the arguments shows up as a test failure, not as silently
different flights. Drawn values reach the relay at their full precision (six decimals, as
drawn), and the report prints them the same way.

### Running and resuming

Flights run through `hs_sil.run_campaign`: `--jobs N` flies N at once, each in its own port
slot of 400 ports from `--port-base`: hs-sim uses the slot's base and, with a relay, hs-fsw
the base + 200. Two campaigns at once on one machine need slots that do not overlap. The
default, 30000, keeps the slots below the ephemeral port ranges, from which the system
hands ports to any socket that sends without binding: 32768-60999 on Linux and 49152-65535
on Windows, which WSL shares. On the development host, shared with other work, a campaign at
port base 52000 once lost 996 of 1000 flights to "address already in use" and one at 44000
lost 3 of 500; later runs at 52000, the base other work on that host leaves free, lost up
to 7 of 1000 on the first attempt, all flown again (below).

A flight that ends in a tool failure is flown again at once, up to `--tool-retries` times
(default 3): the flight is deterministic, so the retry is the same flight, and the report
says how many were retried. Only the last attempt counts, so a host stall (Host stalls,
below) is a tool failure only when it persists.

**Host stalls.** Campaigns fly in afap pacing, and lockstep has wall-clock timeouts: hs-sim
retransmits an unanswered `SensorFrame` every 20 ms, 99 times as fast as possible (about 2 s,
since #29 lets fsw hold a cycle for the divert planner; 5 in real time), and fsw gives up after 2 s
without a frame (`docs/icd.md` section 6.3). A late answer never changes the flight (fsw
re-sends its cached command and never re-runs GNC, and its LOOP_OVERRUN warning drives no
command), but giving up did: on a loaded host, flights ended as `fsw_timeout`, or fsw's
LOCKSTEP_LOST exit failed a finished flight. In afap pacing hs-sim now ends such a run as
`host_stall` (exit 1, `SimShutdown(SIM_ERROR)`; real-time pacing keeps `FSW_TIMEOUT` and
exit 4), and `hs_sil` names it, and an fsw exit 4, "host stall", a tool failure. So a stall
can only cost a retry, never change a flight's class.

**Limit: a hung planner is labelled a host stall.** Once fsw holds a cycle for the divert
planner (#29), fsw does not bound that wait. A planner that never finishes leaves the frame
unanswered, hs-sim gives up after about 2 s, and the run ends as `host_stall`, a tool
failure that is flown again and, if it persists, fails the gate (`max_tool_failures`). So it
cannot pass as a flight outcome, but the label blames the host. A deterministic hang stalls
every attempt at the same tick (the `SensorFrame(N)` of the failure text); a real host stall
moves. Read the same tick on every attempt as fsw, not the host.

Each finished flight is appended to `<out>/results.jsonl` at once (and synced). Ctrl-C stops
the campaign cleanly (exit 130) and the rerun of the same command flies only the flights
not in the file; a line cut by a kill is flown again. Each line carries a digest of the
campaign (without its flight count and gate), the scenario, sequence, bounds, vehicle and fsw
configuration and the three executables, and a rerun refuses a file of another digest
(`--restart` starts over). So a campaign can be extended (raise `flights` or `--flights`)
but never mixed with flights of other code. `--retry-tool-failures` flies tool failures
again; `--report-only` rewrites the report from the file.

Per flight it keeps `flights/flight-NNNNN/` (commands, logs, `events.csv`, `relay.json`,
`sim/summary.json`), and `sim/truth.csv.gz` only for flights that did not succeed
(`--keep-truth failed|all|none`). The report is `results.md`, `results.json` (every
flight's draws, outcome, reasons, metrics, the touchdown count with the first and the worst
touchdown, injection and detection) and `summary.md`, the one-row table for the README.
LOOP_OVERRUN and fsw's overrun count are left out of the records: they measure the host,
and a flight with overruns is bit-identical to one without.

### Outcomes

Each flight gets one class, from hs-sim's `summary.json` (the truth) and fsw's events:

| Class | When |
|---|---|
| `on_target` | touched down inside the vehicle limits and passed every check: the simulator's verdict (TP-1's landing zone and the 1.0 m precision score) and, with `bounds`, the per-run bounds, no ABORT, the mode sequence from LAND_AT and no fault raised but LOOP_OVERRUN (Precision-landing bounds, above) |
| `degraded` | touched down intact inside the vehicle limits but not on target: an abort into the fallback descent, a landing off the pad, a bound missed, a fault raised, or fsw's own HARD_IMPACT on a touchdown the truth calls in limits |
| `crash` | the vehicle was lost (hard touchdown, tip-over, gear failure, body strike, out of bounds), or touched down outside the vehicle limits |
| `timeout` | no touchdown: the scenario's duration ran out |
| `tool_failure` | the tools or the host, not the vehicle: no `summary.json`, a runner error, the relay failed, a host stall (`host_stall`, fsw's LOCKSTEP_LOST, or hs-sim hitting the wall-clock limit), or fsw's event stream arrived incomplete on a flight that landed intact (the gate cannot be judged). Flown again; kept out of the statistics |

A crash or a timeout stays one even when the telemetry was incomplete. The median bounds of
`precision_bounds.toml` are campaign-level regression bounds for CI's fixed seeds and are
not applied.

### Statistics

Overall, per fault kind and per phase at onset: the counts per class, the success fraction
*k*/*n* over the vehicle outcomes (tool failures excluded), and its one-sided 95 % Clopper-Pearson lower
bound: the *p* with P(X ≥ *k* | *n*, *p*) = 0.05 for X ~ Binomial(*n*, *p*), that is
I_p(*k*, *n* − *k* + 1) = 0.05 with the regularized incomplete beta function (0 for *k* =
0, 0.05^(1/*n*) for *k* = *n*). The same bound is given for safe landings (on target or
degraded). With *n* = 1000 and no failure the bound is 99.70 %; each failure lowers it by
about 0.15 points (999: 99.53 %, 995: 98.95 %).

A fault is *applied* when it touched at least one measurement before the first touchdown
(the truth's, the first entry of `touchdowns` in `summary.json`). The per-kind and per-phase rows count
only applied faults; a flight whose onset came at or after touchdown is still a flight of
the campaign and stays in the overall row, and the report lists those flights as *not
applied*. The phase is fsw's flight mode at the onset, its last MODE_CHANGE event at or
before it: HOVER, DIVERT or TERMINAL_DESCENT on the precision landing.

Detection latency, for kinds that name the fsw faults that detect them: from the injected
onset (the relay's `fault_start_met_s`, the MET of fsw's HOVER entry plus the drawn onset)
to fsw's first FAULT_RAISED of one of those faults at or after it. A GNSS fix reaches fsw
the receiver latency (0.05 s) after it is measured, so a GNSS fault cannot be detected in
less. Flights whose fault was not applied are left out; a detecting fault raised before the
onset is counted as a false alarm.

### Fault kinds

The relay faults of `fsw/tests/sil_faults.py`, with drawn parameters (`hs-fsw-fault-relay`,
[`fsw/tests/fault_relay.cpp`](../fsw/tests/fault_relay.cpp), between hs-sim and hs-fsw; it
passes fsw's telemetry on to the runner with `--telemetry-forward`):

| Kind | Ranges | Draws | Detected by |
|---|---|---|---|
| `receiver_jump` | `onset_s`, `magnitude_m`, `duration_s`; option `permanent_fraction` | the offset's direction uniform on the sphere; permanent (the rest of the flight) with that probability | NAV_INVALID, GNSS_LOST |
| `receiver_ramp` | `onset_s`, `magnitude_m`, `ramp_s` | the direction; the offset grows from zero over `ramp_s`, then stays | NAV_INVALID, GNSS_LOST |
| `altimeter_offset` | `onset_s`, `magnitude_m`, `duration_s`; options `permanent_fraction`, `negative_fraction` (default 0.5) | the sign; permanent with that probability | NAV_INVALID, ALTIMETER_INVALID |
| `gnss_outage` | `onset_s`, `duration_s`; option `permanent_fraction` | permanent with that probability | GNSS_LOST, NAV_INVALID |

**Registering a new kind.** A kind is a `FaultKind` passed to `register()` in
`montecarlo.py` (or in a module that imports it before loading a campaign): its name, the
ranges a campaign entry must give (`params`) and its optional keys (`options`), a `draw`
function that turns the entry's ranges into the flight's parameters using only the flight's
generator, an `inject` function that turns them into an `Injection`, and the fsw faults
that detect it (`detects`; empty when it is not meant to be detectable). An `Injection` says
how the fault reaches the flight, in any combination:

* `relay_args`: options of the fault relay, which then sits between hs-sim and hs-fsw;
* `sim_args`, `fsw_args`: extra arguments of hs-sim and hs-fsw;
* `scenario_toml`: TOML appended to a copy of the scenario for this flight, written to
  `flights/flight-NNNNN/scenario.toml` and flown instead of the campaign's scenario;
* `onset_after_hover_s` (relay faults; the onset MET comes from `relay.json`) or
  `onset_met_s` (the onset of a fault that is not tied to HOVER entry, for the latency).

The stage-3 faults plug in there. An hs-sim sensor fault defined in the scenario TOML (a
failed or biased redundant receiver or IMU) returns its table as `scenario_toml`, with
`onset_met_s` from its drawn onset. A channel fault of the triplex fsw returns `fsw_args`
for the launcher or the voter (for example which channel fails, how and when), or, for a
fault on the link, runs its own process in the relay's place: `hs_sil.RunSpec.relay` takes
any executable that accepts the relay's port options (`--sim-port-base`, `--fsw-port-base`,
`--out`, `--telemetry-forward`), so a new one needs its path as an option of
`montecarlo.py` next to `--relay`. A campaign file then names the kind in
`[[faults.kinds]]`; a new kind changes no existing campaign's flights, since only the
campaign's own entries are drawn from.

### Weekly CI

[`.github/workflows/montecarlo.yml`](../.github/workflows/montecarlo.yml) runs every Monday
and on demand (`workflow_dispatch`, optionally with a `flights` subset and a `campaigns`
list), not per push: two jobs, one per stage-2 campaign of
[`tools/sil/campaigns/`](../tools/sil/campaigns), 1000 flights each (the stage-3 campaigns
are below, "Stage-3 campaigns"), 4 at a time on the pinned `ubuntu-26.04` image (a 4-core runner). Each job writes
`results.md` into the job summary, uploads the campaign directory as
`montecarlo-<campaign>` and fails on its gate.

**The gate.** The headline is the success lower bound against the campaign's threshold. A
bound of *b* needs at least ln 0.05 / ln *b* flights even when every one succeeds (299 for
0.99, 14 for 0.80), so it is judged on the full campaign only, and skipped with a note when
the campaign is smaller than that. A subset (a dispatch of 1-100, or `--flights 17`) is gated
by the per-flight baseline comparison alone, and its report says so: before #29, relay
flights 1-100 gave 83 safe of 100, a 75.6 % bound, below 0.80, though no flight changed class. Next to it, every flight is compared
with the campaign's committed baseline ([`tools/sil/campaigns/baselines/`](../tools/sil/campaigns/baselines)):
the outcome class of flights 1-1000 as the last full local run gave them. Any flight flown
whose class differs fails the job, a success lost as much as a crash that became a degraded
landing, so a change cannot trade one flight for another under an unchanged bound. Tool
failures are not compared (`max_tool_failures` counts them). After a change that moves
flights on purpose, fly the full campaign and rewrite the baseline in the same PR:

```sh
scripts/montecarlo.sh --campaign tools/sil/campaigns/precision_relay_faults.toml --jobs 4 \
  --write-baseline tools/sil/campaigns/baselines/precision_relay_faults.json
```

**The gate thresholds, from the first run** (below; the flights CI flies are the same
flights, bit-identical; the headline next to the baseline comparison): `precision_nominal` 0.99, so the job fails from the fifth flight
of 1000 that is not on target (996 of 1000: 99.09 %; 995: 98.95 %); `precision_relay_faults`
0.98, so it fails below 988 safe landings of 1000 (988: 98.06 %; 987: 97.94 %). The first
threshold, 0.80, was set from the first run's 869; since #29 the campaign landed 896, and
since the safe abort of #30 every one of the 1000 (99.70 %), so the threshold was raised to
0.98: 13 flights that do not land safely fail the job. A change that redraws every flight's noise, as any
change to the flight does, then passes the bound unless it moves the success fraction; the
baseline comparison catches the flights it moves.
Re-derive both after a change that moves the numbers on purpose, from a local run of the
full campaign.

### First campaign

On the code of this PR rebased on main at 5bae1ba (#29: the divert planner in its own
thread with a fixed-cycle handoff), on the development host at 4 jobs and port base 52000;
flights 1-500 of each campaign are the first campaign, and flights 1-1000 are what the
weekly job flies and what the baselines hold. The 1000 flights took 10.9 min (nominal) and
10.6 min (relay) of wall time, with the host shared with other work; two nominal flights
(476 and 479) were flown again after "address already in use" on the shared host, and
landed on target. Against the run on f488bf7 (#27), nominal kept every flight on target,
and the planner handoff of #29 moved 63 relay flights to another class (18 successes lost,
45 gained: 869 safe landings became 896), so the relay baseline was rewritten from this
run; #30 (safe abort) rewrote it again (below, "With the safe abort"). An earlier CI run of the workflow (run
48193410711, on the code before #27) matched its local run flight by flight in 4.5 and
5.7 min of campaign wall time (5.4 and 6.7 min per job with the builds), well inside the
jobs' 60-minute limit.

| Campaign | Flights | On target | Degraded | Crash | Timeout | Tool failures | Success | 95 % lower bound |
|---|---|---:|---:|---:|---:|---:|---|---:|
| `precision_nominal` (success: on target) | 1-500 | 500 | 0 | 0 | 0 | 0 | 100.00 % | 99.40 % |
| | 1-1000 | 1000 | 0 | 0 | 0 | 0 | 100.00 % | 99.70 % |
| `precision_relay_faults` (success: on target or degraded) | 1-500 | 68 | 385 | 47 | 0 | 0 | 90.60 % | 88.17 % |
| | 1-1000 | 136 | 760 | 104 | 0 | 0 | 89.60 % | 87.87 % |

Per fault kind, flights 1-1000:

| Fault kind | Flights (applied) | On target | Degraded | Crash | Safe landing | 95 % lower bound | Detected | Detection latency min / median / p95 / max |
|---|---:|---:|---:|---:|---|---:|---:|---|
| `altimeter_offset` | 233 | 36 | 186 | 11 | 95.28 % | 92.31 % | 197 | 0.26 / 0.27 / 0.27 / 0.27 s |
| `gnss_outage` | 260 | 0 | 259 | 1 | 99.62 % | 98.19 % | 260 | 0.96 / 1.01 / 1.05 / 1.06 s |
| `receiver_jump` | 250 | 5 | 186 | 59 | 76.40 % | 71.56 % | 244 | 0.47 / 0.52 / 0.57 / 2.11 s |
| `receiver_ramp` | 241 | 91 | 117 | 33 | 86.31 % | 82.12 % | 111 | 1.30 / 5.69 / 13.85 / 18.57 s |
| *not applied* | 16 | 4 | 12 | 0 | 100.00 % | 82.93 % | | |

By phase at onset (fsw's mode when the applied fault began):

| Phase | Flights | On target | Degraded | Crash | Safe landing | 95 % lower bound |
|---|---:|---:|---:|---:|---|---:|
| HOVER | 45 | 2 | 36 | 7 | 84.44 % | 72.76 % |
| DIVERT | 576 | 30 | 474 | 72 | 87.50 % | 85.00 % |
| TERMINAL_DESCENT | 363 | 100 | 238 | 25 | 93.11 % | 90.51 % |

16 faults began at or after touchdown and were not applied: flights 32, 83, 112, 132, 225,
303, 306, 373, 415, 452, 496, 535, 592, 623, 636 and 826 (8 receiver jumps, 4 altimeter
offsets, 3 GNSS outages, 1 receiver ramp; 4 on target, 12 degraded). No detecting fault was
raised before an onset. The undetected altimeter offsets (36, all on target) and receiver
ramps (130: 91 on target, 30 degraded, 9 crashed) are the small and slow ones that the
filter absorbs.

**The crashes** (flights 1-1000; no fsw change was made for them). All 104 are hard
touchdowns (`vehicle_lost`, `hard_touchdown`) with fsw in ABORT at the end; four of them
(550, 585, 637, 876) bounced, with 2 or 3 touchdowns:

* **Faults during the divert.** In 97 the fault began after LAND_AT (fsw in DIVERT in 72,
  in TERMINAL_DESCENT in 25), against 7 of the 45 whose fault began in HOVER. The
  `sil-faults` cases inject only in HOVER, so the divert had not flown under a sensor fault
  before.
* **Lateral, 27 flights**: every crash of `altimeter_offset` (11) and `gnss_outage` (1),
  and 11 receiver jumps and 4 ramps, all with the fault beginning in DIVERT: fsw raises
  NAV_INVALID or GNSS_LOST, aborts, and the descent touches down at 0.50-1.99 m/s lateral
  (limit 0.5), the vertical speed under 2 m/s. The four that bounced touched down first
  inside the limits and then over the lateral one.
* **Vertical, 77 flights**, all receiver jumps (48) and ramps (29), offsets with a vertical
  component: touchdown at 2.2-16.7 m/s vertical (limit 2.0). 10 of them (9 ramps, 1 jump)
  raised no detecting fault: fsw went to ABORT only at touchdown, on its own HARD_IMPACT and
  IMPACT_TIP_OVER.

| Fault began in | Touchdown over the limit | Flights 1-500 | Flights 501-1000 |
|---|---|---|---|
| DIVERT | lateral | 8 134 170 188 245 394 399 404 433 | 509 511 537 550 552 564 568 585 637 700 772 808 834 848 866 876 901 950 |
| DIVERT | vertical | 9 16 33 47 60 71 85 89 116 147 152 165 220 221 230 254 277 294 312 408 410 414 420 425 438 442 448 | 512 542 543 546 582 671 685 710 734 790 800 823 863 911 921 940 988 991 |
| TERMINAL_DESCENT | vertical | 3 38 50 99 140 166 215 279 455 | 530 555 565 590 619 696 702 718 737 774 779 791 836 872 903 967 |
| HOVER | vertical | 366 449 | 563 648 654 703 946 |

Each re-flies alone with `scripts/montecarlo.sh --campaign
tools/sil/campaigns/precision_relay_faults.toml --flights K --port-base 52000 --out
out/montecarlo/refly-K`.

### With the safe abort (#30)

The crashes above are what #30 fixed: the arrest before the descent to land here, the
tip-over judged only on agreeing sensors, and the stalled-descent touchdown (docs/fsw/README.md,
"Abort" and "Touchdown assessment"). On #30 rebased on main at 29c2aeb (#28, protocol 4),
4 jobs, port base 49600, flights 1-1000 of each campaign. Protocol 4 changes every flight's
digest against the same code on 9986d12, but no flight's class: both runs gave these rows
and the same baseline.

| Campaign | Flights | On target | Degraded | Crash | Timeout | Tool failures | Success | 95 % lower bound |
|---|---|---:|---:|---:|---:|---:|---|---:|
| `precision_nominal` (success: on target) | 1-1000 | 1000 | 0 | 0 | 0 | 0 | 100.00 % | 99.70 % |
| `precision_relay_faults` (success: on target or degraded) | 1-1000 | 139 | 861 | 0 | 0 | 0 | 100.00 % | 99.70 % |

Nominal changed no flight's class. Of the relay flights, the 104 crashes became safe
landings (101 degraded, 3 on target) and no flight was lost, so the relay baseline was
rewritten from this run and the relay threshold raised to 0.98. Per fault kind the safe-landing
bound is 98.72 % (altimeter offset, 233), 98.85 % (GNSS outage, 260), 98.81 % (receiver
jump, 250) and 98.76 % (receiver ramp, 241); per phase at onset 93.56 % (HOVER, 45),
99.48 % (DIVERT, 576) and 99.18 % (TERMINAL_DESCENT, 363). The least propellant left at
touchdown was 242.8 kg (relay) and 251.3 kg (nominal); the worst relay touchdown, over every
contact, 0.58 m/s down, 0.39 m/s lateral and 1.9° of tilt.

## Stage-3 campaigns

The Monte Carlo campaigns of [fdir.md](fdir.md) section 7.1, flown by
[`tools/sil/fdir_campaign.py`](../tools/sil/fdir_campaign.py) (`scripts/fdir-campaign.sh`) and
[`tools/sil/triplex_campaign.py`](../tools/sil/triplex_campaign.py)
(`scripts/triplex-campaign.sh`). The campaign files are in
[`tools/sil/campaigns/stage3/`](../tools/sil/campaigns/stage3):

| Campaign | Flights | Missions | Fault per flight | fsw | Gate |
|---|---:|---|---|---|---|
| `fdir_sensor_faults` | 3000 | precision, headwind, crosswind; hover (`DESCENT`), abort (`ABORT`) | one of S1-S8, S10-S12, L1-L4, unit uniform, phase-first | simplex, management on | FDIR-23: safe bound ≥ 99 % |
| `fdir_second_fault` | 300 | as above | S13 or S14 (units drawn), or two single faults in turn | simplex, management on | FDIR-24: safe bound ≥ 97 % |
| `fdir_pad` | 100 | precision, headwind, crosswind | S9 and L5 alternately, unit drawn | simplex, management on | every flight REFUSED |
| `fdir_common_drift` | 100 | 60 s hover | C1: rate 0.02-0.1 m/s, direction and onset drawn | simplex, management on | reported (FDIR-10) |
| `fdir_relay_faults` | 1000 | precision, headwind, crosswind (stage-2 sequence) | one relay fault (R2-R6), phase-first | simplex, management off | FDIR-13: safe bound ≥ 98 % |
| `fdir_control` | 1000 | as the sensor-fault campaign | none | simplex, management on | FDIR-4: no isolation, no stage-3 fault |
| `triplex` | 500 | precision (stage-2 sequence) | X1-X4 at a drawn frame tick | triplex, management off | every flight passes; `truth.csv` identical |

**Phase-first onsets.** A flight draws its hs-sim seed, its phase (uniform over the
campaign's list: `ASCENT/HOVER`, `DIVERT`, `TERMINAL_DESCENT`, `LAST_2S`, `DESCENT`,
`ABORT`), the mission the phase needs, the case, the units and a fraction *u*. The runner
first flies the fault-free flight of that mission and seed (the reference, in
`<out>/reference.jsonl`), takes the phase's span from the first `truth.csv` row of each mode
fsw commanded and from its first touchdown, and sets the onset *u* of the way into it,
counted from the entry of the mode that opens the span: hs-sim's fault trigger `after =
MODE` (the catalogue tables of `sim/scenarios/faults/`, with the unit and onset replaced),
or the relay's `--after-mode MODE --after-s S`. `LAST_2S` is the last 2 s before the
reference's touchdown. The second of a pair begins the first's latency bound
([`tools/sil/fdir_cases.toml`](../tools/sil/fdir_cases.toml)) plus 0.5-2 s after the first.
Each record keeps the phase, mission, case, units and the onset as flown, so the report
splits the outcomes by phase, case and mission.

**Classes and the bound.** Each flight gets one class of fdir.md section 7.2
([`tools/sil/fdir_classes.py`](../tools/sil/fdir_classes.py)), judged at every contact. The
bound is the one-sided 95 % Clopper-Pearson lower bound on the safe fraction (ON_TARGET +
SAFE_ELSEWHERE; REFUSED in the pad campaign), judged on the full campaign only. An
INVALID_RUN (a host failure: a port clash, a stalled host, telemetry events fsw sent that
the runner did not receive) is flown again, up to three times, and not counted. An fsw
that crashes in flight (a signal or an error exit) is LOST (`fsw_crash`), not INVALID_RUN;
an fsw that hangs, or whose own cycle takes 2 s or more, exits 4 (`LOCKSTEP_LOST`) as a
stalled host would and is still INVALID_RUN: the gate fails it (it reproduces on every
retry, and `max_tool_failures` is 0), but the report names the host
([#43](https://github.com/SungHyunC/hoverslam/issues/43)). With
management on, hs-sim records the frames it sends and fsw's nav replay replays them with
management on: its isolations are the flight's (FDIR-2). The detection latency of a fault
is its onset (`summary.json` `faults`) to the first isolation of the faulted unit, to
`LEG_SENSOR_FAULT` or `TOUCHDOWN_DISAGREE` for the legs, to monitor bit 0 for C1, or to the
first detecting `FAULT_RAISED` for a relay fault.

**Running.** Like `montecarlo.py`: every draw of flight *k* comes from the campaign seed and
*k* alone, so `--flights K` re-flies it with its reference; results are appended to
`<out>/results.jsonl` as they finish and a rerun resumes; `--plan-only` prints the draws.

```sh
scripts/fdir-campaign.sh --campaign tools/sil/campaigns/stage3/fdir_sensor_faults.toml --jobs 4
scripts/fdir-campaign.sh --campaign tools/sil/campaigns/stage3/fdir_sensor_faults.toml --flights 17 \
  --out out/fdir-campaign/refly-17
scripts/triplex-campaign.sh --jobs 4 --out out/triplex-campaign
```

**Weekly CI.** The stage-3 jobs of [`montecarlo.yml`](../.github/workflows/montecarlo.yml)
(input `campaigns` selects any of the nine campaigns and `voter_overhead`, `flights` a subset): one job builds
hs-fsw, its nav replay, the relay, hs-sim and hs-voter; the campaigns fly in shards
([`tools/sil/fdir_shards.py`](../tools/sil/fdir_shards.py): 300 sensor-fault flights a
shard, 27 shards in all), each with those binaries, keeping the run directories of the
flights that were not safe; one job per campaign merges its shards (`--report-only --merge`)
and judges the gate. The flights are bit-identical to a local run of the same commit on the
same image (Determinism), so a failed flight re-flies locally with the command its report
gives.

**Voter overhead.** [`tools/sil/voter_overhead.py`](../tools/sil/voter_overhead.py)
(`scripts/voter-overhead.sh --seeds 1-10`) flies the precision landing in real time, simplex
then triplex, one flight at a time, and takes the voter's added wall time per cycle as the
difference of the medians and of the 99th percentiles of the round trip hs-sim measured
(`summary.json` `link`: SensorFrame sent to ActuatorCommand accepted), triplex minus simplex
of the same seed. The worst triplex round trip is given against the simplex median of the
same seed, with each channel's largest answer (`voter.json`) and each replica's own largest
cycle: all channels late while no replica's own cycle was is a host delay. The difference
of the maxima is given under that name; it understates the worst cycle when the simplex
flight had a slow cycle of its own. `--report-only --out DIR` writes the report again from
a flown directory (a workflow artifact). A third flight per seed, simplex with
measurement management on, gives fsw's worst cycle with management on (the largest cycle
time of fsw's exit statistics, next to the management-off flight's). The report gives, per
seed and over the seeds, the median, 99th percentile and largest round trip, the triplex
cycles over 2 ms (hs-sim's `round_trips_over_2ms`) and the deadline misses, against the
10 ms frame. A report's command carries no local path (`hs_sil.portable_command`). The workflow's `voter_overhead` job
runs it on a runner of its own, so no other flight shares its cores.

**FDIR-10's second clause.** [`tools/sil/drift_twins.py`](../tools/sil/drift_twins.py)
(`scripts/drift-twins.sh --jobs 4`) flies the common-drift campaign as the workflow does,
then each flight's fault-free twin: the same hs-sim seed, mission and configuration, no
fault. The clause bounds the landing error the drift causes, the distance between the two
first touchdown points, at 0.3 × the drift accumulated from onset to touchdown. The report
gives that ratio per flight and, next to it, the ratio from the pad, which also holds the
twin's own landing error. It exits 1 if any flight is above 0.3. It runs locally, not in
the weekly workflow (100 more flights).

## Tools

All in [`tools/sil/`](../tools/sil), Python standard library only (3.11 or newer for
`tomllib`), tested by `python3 -m unittest discover -s tools/sil`.

### Results table (`stage2_table.py`)

```sh
tools/sil/stage2_table.py out/sil-precision/precision_landing out/sil-precision/precision_headwind \
  out/sil-precision/precision_crosswind [--per-seed] [--out table.md]
tools/sil/stage2_table.py "Calm=out/a" "Headwind 6 m/s=out/b"    # labels
```

One markdown row per campaign (`report.json`): runs landed on the target pad (intact,
within the touchdown limits and inside its 3 m zone), runs within the 1.0 m precision
score, runs passed (every check, bounds and mode gate included), truth miss and fsw-estimated miss (min / median / max), touchdown vertical and
lateral speed (median / max), propellant from LAND_AT to touchdown (min / median / max)
and overruns (total, and runs with any) with the longest fsw cycle. Failed runs are listed with their reasons;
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
seeds (0 m/s once, shared by both directions) and writes `sweep.md`, `sweep.json` and two
charts: `sweep-landed.svg`, the runs that pass the landing gate per wind speed stacked with
the failure categories of the others (one panel per direction), and `sweep-miss.svg`, the
truth miss per wind speed, median and max over the landed runs. The table adds, for every
point, the fsw-estimated miss, the touchdown speeds, the largest tilt, the propellant and
**why runs failed**. A failed run is classified from its summary and truth log: LAND_AT refused (no
divert, with the distance to the pad and the drift off LP-1 at the LAND_AT time), missed
the pad centre by more than 1 m, touchdown too fast, tipped over, fsw ABORT.
`--report-only` re-renders from existing campaigns.

**Results** on the stage-2 filter (fsw flies the 19-state EKF since #13), fsw judging the
touchdown at contact with a 5-cycle look-back and the gate failing any HARD_IMPACT or
IMPACT_* event and accepting LANDED > IDLE; seeds 1-10 per point, 170 runs; "landed" is
the CI gate's criteria above, without its regression bounds (the stage-2 results run on
3c1bb7a, main at 13bbe59; `scripts/stage2-results.sh` regenerates it in `out/stage2/wind/`):

| Mean wind (= W20) | Headwind: landed | truth / fsw-estimated miss, median (max) | touchdown lateral max | Crosswind: landed | truth / fsw-estimated miss, median (max) | touchdown lateral max |
|---|---|---|---|---|---|---|
| 0 m/s | 10/10 | 0.09 (0.16) / 0.04 (0.06) m | 0.08 m/s | (the same runs) | | |
| 5 m/s | 10/10 | 0.08 (0.15) / 0.04 (0.07) m | 0.07 m/s | 10/10 | 0.08 (0.17) / 0.05 (0.07) m | 0.08 m/s |
| 10 m/s | 10/10 | 0.10 (0.17) / 0.05 (0.09) m | 0.07 m/s | 10/10 | 0.10 (0.21) / 0.07 (0.12) m | 0.07 m/s |
| 15 m/s | 10/10 | 0.14 (0.23) / 0.11 (0.15) m | 0.11 m/s | 10/10 | 0.17 (0.28) / 0.15 (0.22) m | 0.09 m/s |
| 20 m/s | 10/10 | 0.21 (0.32) / 0.18 (0.29) m | 0.18 m/s | 10/10 | 0.25 (0.39) / 0.23 (0.37) m | 0.14 m/s |
| 25 m/s | 10/10 | 0.31 (0.48) / 0.26 (0.46) m | 0.25 m/s | 10/10 | 0.38 (0.56) / 0.33 (0.55) m | 0.19 m/s |
| 30 m/s | 10/10 | 0.46 (0.75) / 0.42 (0.71) m | 0.29 m/s | 10/10 | 0.61 (0.79) / 0.50 (0.78) m | 0.28 m/s |
| 35 m/s | 7/10 | 0.69 (1.05) / 0.61 (1.02) m | 0.47 m/s | 7/10 | 0.61 (1.07) / 0.51 (1.04) m | 0.55 m/s |
| 40 m/s | 2/10 | 0.75 (1.39) / 1.01 (1.33) m | 0.90 m/s | 4/10 | 0.62 (1.39) / 0.83 (1.34) m | 0.84 m/s |

Misses are over every run with a touchdown, landed or not; the fsw-estimated miss is fsw's
base-centre estimate in its first LANDED packet to the pad, so it exists only for runs fsw
confirmed. It stays below the truth miss up to 35 m/s: the vehicle lands about where fsw
believes, and the difference is the navigation error. No run sends HARD_IMPACT or an
IMPACT_* event, and no run enters ABORT. Every failure is the simulator's verdict:

* **a miss over 1 m** (1.02-1.39 m): headwind 35 m/s seeds 1, 5, 7 and 40 m/s seeds 1, 7,
  8; crosswind 35 m/s seeds 7, 8 and 40 m/s seeds 7, 8;
* **a touchdown over the 0.5 m/s lateral limit** (0.50-0.90 m/s at first contact):
  headwind 40 m/s seeds 4, 5, 6, 9, 10; crosswind 35 m/s seed 5 and 40 m/s seeds 4, 5, 6,
  10. That ends the run before fsw confirms the touchdown, so fsw is still in
  TERMINAL_DESCENT.

On the stage-1 estimator (before #13) the same sweep landed headwind 10/10 up to 30 m/s,
8/10 at 35 and 4/10 at 40, and crosswind 10/10 up to 25 m/s, 8/10 at 30, 6/10 at 35 and
5/10 at 40. The filter's GNSS-bias estimate brings the truth miss down (median 0.09 m
calm, against 0.32 m); at 40 m/s headwind no LAND_AT is refused any more (three were
before). The largest airborne tilt reaches 16.3°, the tracker's 16° limit in DIVERT and
TERMINAL_DESCENT, so at 35-40 m/s the vehicle runs out of lateral authority against the
wind and the turbulence (σ_u ≈ 6.3 m/s at 20 m height in a 35 m/s wind).

**Touchdown assessment, measured on the filter** (a trace build of the same code: the 170
truth logs are byte-identical to the sweep's; the first foot contact is the first truth-log
row with `legs_in_contact` > 0 after liftoff). The descent is arrested, and fsw latches
contact, 1-4 cycles after the first foot touches in all 160 runs that reach contact (1: 1
run, 2: 29, 3: 63, 4: 67), so the 5-cycle window reaches back to the first foot fall. The
lowest foot fsw estimates at the latch (four legs, issue #20) is at most 0.023 m up, far
under `touchdown.height_m` (0.15 m): every latch waits for |vz| to fall under 0.25 m/s, not
for the feet. No contact was released before touchdown, and no run changed estimate source
in the zone. The estimated horizontal speed at contact is 0.02-0.46 m/s; the largest among
the runs the simulator passed is headwind 35 m/s seed 10 at 0.461 m/s, 0.039 below the
limit, and none is over 0.5 m/s. The sink rate peaks at 0.50-0.58 m/s.

* **The two class B runs (landing tilted on the downwind leg, see History) hop.**
  Headwind 40 and crosswind 40 m/s seed 1 touch down tilted 8.2° and 6.8° on one leg,
  which lifts again for about 0.1 s before the vehicle settles: the simulator counts two
  touchdowns (`touchdown_count` 2). fsw latches contact 4 cycles after the first one, like
  every other run, at |vz| 0.19 m/s, and its speed at contact, 0.225 and 0.399 m/s, is the
  truth at the first contact (0.224 and 0.406 m/s). Until #20 this page said these two
  latch 0.2 s *before* the first foot: that compared the latch with the second touchdown,
  which was the only one `summary.json` reported, and read the second touchdown's speeds
  (0.193 and 0.453 m/s) as the first's. `summary.json` now reports every touchdown
  (`touchdowns`) and their per-field maxima (`touchdown_envelope`), and the gate judges
  every contact (Precision-landing bounds, above). The footprint circle fsw used
  until #20 put the lowest foot up to r sin θ (1 − cos 45°) below the four legs (about 6 cm
  here), but it moved no latch: re-flown with the four legs, the 170 truth logs and event
  logs are byte-identical and every latch falls on the same cycle with the same speed.
* **The class B |vz| margin.** On the stage-1 estimator the two class B runs latched with |vz|
  0.011 and 0.025 m/s under `touchdown.speed_mps`. On the filter they latch with 0.059
  and 0.061 m/s to spare, but other one-leg landings (base over 0.12 m at the latch) latch
  with as little as 0.002 m/s (headwind 40 m/s seed 7), 0.003 (crosswind 40 m/s seed 8)
  and 0.007 (headwind 35 m/s seed 5). That margin is not the pivot's: |vz| falls through
  0.25 m/s as the descent is arrested, and any landing latches on the first cycle under it
  (the smallest margins overall are 0.000 m/s, on upright landings). With |vz| held a
  little over 0.25 m/s during a pivot, contact comes when the base settles and the swing
  is judged: `ImpactMonitor.OneLegPivotJustOverTheArrestSpeedLatchesLate` pins that case.
* **The former false alarms.** The nine runs that sent HARD_IMPACT before the touchdown
  was judged at contact (on the stage-1 estimator, see below) fly differently on the
  filter. Seven reach contact, with fsw's speed at contact 0.07-0.41 m/s: crosswind 25 m/s
  seed 4 0.084, crosswind 35 m/s seed 6 0.285, crosswind 40 m/s seed 1 0.399, headwind
  35 m/s seeds 5, 7, 9 0.237, 0.072, 0.410, headwind 40 m/s seed 1 0.225. Crosswind 35 m/s
  seed 5 and 40 m/s seed 10 now touch down over the simulator's lateral limit (0.55 and
  0.52 m/s) before the descent is arrested. On the stage-1 estimator the nine read
  0.15-0.47 m/s at contact.

History: the sweep before the touchdown was judged at contact (stage-1 estimator, 3aefc69)
had headwind 35/40 m/s at 3/10 and 1/10 and crosswind 25-40 m/s at 9, 8, 3 and 2 of 10,
because 15 runs the simulator passed failed the gate: 9 on fsw's own HARD_IMPACT and 6
ending in IDLE. The 9 HARD_IMPACTs all came from fsw's lateral criterion, which then
judged the largest estimated horizontal speed over the whole last metre: in 7 runs a gust
pushed the vehicle over 0.5 m/s higher in the last metre and guidance braked it before
the feet touched; in 2 (class B) the vehicle touched down tilted on its downwind leg and
pivoted about it, and the CoM's swing was counted as approach speed. In the 6 others fsw
left LANDED for IDLE on its 5 s timer (`landed_settle_s`) before the simulator, which ends
a run when the vehicle has settled, had ended them; the gate now accepts IDLE after
LANDED (above).

The full table, the failed runs one by one and the plot are in `out/wind-sweep/` after
`tools/sil/wind_sweep.py --speeds 0,5,10,15,20,25,30,35,40 --seeds 1-10 --jobs 8`.

### Trajectory plot (`plot_tracks.py`)

```sh
tools/sil/plot_tracks.py out/sil-precision/precision_landing --max-runs 20 --out tracks.svg
```

An SVG with two panels: the truth tracks of every run from above with LP-1, TP-1 and
their 3 m landing zones (and the steady-wind arrow), and a close-up of TP-1 with the
touchdown scatter (truth, and fsw's own estimate of the base centre in its first LANDED
packet, `fsw_landed.json`, joined by a line), the scenario's 1.0 m precision circle and the
median truth miss. The wind arrow (1.2 m per m/s) points where the wind blows to. A run
without `fsw_landed.json` (fsw never reported LANDED) stops the plot (exit 2). CI writes it
for the calm campaign into the `sil-precision-report` artifact.

### One flight's divert, nav error and GNSS bias (`plot_flight.py`)

```sh
scripts/sil.sh --scenario sim/scenarios/precision_landing.toml --sequence config/sequences/precision_landing.toml \
  --seeds 7 --record-sensors --out out/flight
"$HS_BUILD_ROOT/fsw-sil/hs-fsw-nav-replay" out/flight/seed-0007/sim/sensors.hssens out/flight/seed-0007.hsnav
tools/sil/plot_flight.py out/flight/seed-0007 --hsnav out/flight/seed-0007.hsnav --out-dir out/flight
```

Three SVGs of one SIL flight, from its truth log and fsw's own C++ filter replayed over the
sensors it recorded (bit-identical to the estimate fsw flew on, docs/nav.md 8.3):

* `divert.svg`: the divert from above (truth and estimated base track, LP-1, TP-1, the
  touchdown) and the altitude against time, shaded by flight mode;
* `nav-error.svg`: truth minus estimate of the position, east, north and up, with the
  filter's ±3σ band, from alignment to touchdown, and the share of frames inside the band;
* `gnss-bias.svg`: the receiver-bias estimate `b_p` with its ±3σ band against the bias the
  simulator drew for the seed, the LAUNCH time marked; the horizontal error of the estimate
  at LAUNCH and at touchdown.

### Regression bounds (`derive_bounds.py`)

```sh
tools/sil/derive_bounds.py out/stage2/precision/precision_landing out/stage2/precision/precision_headwind \
  out/stage2/precision/precision_crosswind [--medians out/stage2/medians/salt-*/precision_*] \
  [--write tools/sil/precision_bounds.toml] [--before OLD.toml] [--out bounds.md]
```

Reads campaigns flown without bounds, refuses any run that did not land on target within
the precision score, applies the margin rule to the worst run of each quantity (see
"Precision-landing bounds") and prints the table; `--write` rewrites the four numbers and
the `derivation` string of each scenario's table in place, and `--before` adds the previous
bounds as a column. `--medians` takes CI's seed set of each scenario flown once per
sensor-noise salt (it reads the salt from each run's `summary.json` and refuses two
campaigns of one salt or with different seeds) and derives the two median bounds ("Median
bounds"), with their `median_derivation` strings. Either kind can be derived alone.

### Stage-2 results (`scripts/stage2-results.sh`, `stage2_results.py`)

```sh
scripts/stage2-results.sh --write-bounds          # all steps; --only precision,nav,... for a subset
```

Every number and figure of the README's stage-2 section comes from this one command, run
on one host and one commit, except two the README labels with their source: the 15- vs
19-state sensor-bias comparison (from #16, whose campaigns the old filter flew) and the
Windows CPU load during the timing runs (an observation, sampled by hand from Windows'
processor load counter; the command records only the WSL load average). It builds the release binaries and then:

| Step | Flies or runs | Writes under `out/stage2/` |
|---|---|---|
| `precision` | the bounds campaigns (`precision_landing` seeds 1-100, `precision_headwind` and `precision_crosswind` seeds 1-50) without bounds, and CI's 18 seeds under sensor-noise salts 0-15 (288 runs); derives the per-run and median bounds (`--write-bounds` writes them into `precision_bounds.toml`); flies the 200 runs again under the bounds file, which must all pass, medians included | `precision/`, `medians/`, `bounds.md`, `precision-gated/`, `table.md` |
| `nav` | the reference filter against truth on the 200 flights (`tools/nav/check_flight.py --campaign dispersed`) | `nav_check.json` |
| `ci` | the CI SIL campaigns (hover, dispersed, the 18 precision runs under the bounds, the 21 sensor-fault flights) and the navigation cross-check of their 62 logs, the synthetic log and the reference vector in both configurations, with fsw's C++ filter | `ci/`, `crosscheck-default/`, `crosscheck-variant/` |
| `timing` | the 18 precision runs one at a time (`--jobs 1`) for the cycle times; fsw's allocation and stack tests (`hs_fsw_alloc_test`, release) | `timing/` |
| `wind` | the wind sweep, 0-40 m/s in 5 m/s steps, head- and crosswind, seeds 1-10 | `wind/` |
| `figures` | the track plot, `plot_flight.py` on `precision_landing` seed 7, the two sweep charts and the demo GIF (seed 7) | `figures/` |
| `summary` | `tools/sil/stage2_results.py`: every number the README quotes, with the commit, host and toolchains | `results.md`, `results.json` |

Exit 0 means every step ran and every gate passed. It took 21 min with `--jobs 4` on the
development host; most of it is the Python reference filter in `nav` and `ci`. `results.md`
records the options it ran with. `--port-base` must be at most 48975 (the fault flights of
`ci` use up to 16380 ports above it), and `--publish` needs `--out` inside the repository,
so that the published files quote no local paths.

### Demo GIF (`tools/demo-gif/`)

```sh
tools/demo-gif/make_demo_gif.sh --seed 7 --out out/demo-gif/precision_landing.gif
```

A GIF of the ground-station dashboard during a real SIL precision landing; never the
fake vehicle:

1. **Record**: `hs-ground live` records while `hs-fsw --sequence
   config/sequences/precision_landing.toml` flies against `hs-sim --scenario
   sim/scenarios/precision_landing.toml --seed N --pacing realtime` (about 45 s). The
   flight must pass: the script stops unless `summary.json` `pass.pass` is true and fsw
   ends in LANDED, so a failed or aborted flight never gets a `LAND_AT TP-1` caption.
2. **Replay** the recording faster than real time: `hs-ground replay --speed 4x
   --exit-at-end --start-delay 4`, on its own ports; the dashboard is served 4 s before
   the first record plays.
3. **Capture** headlessly: [`capture.mjs`](../tools/demo-gif/capture.mjs) (Node ≥ 22, no
   npm packages) starts a Chromium-based browser headless (DevTools on a port the browser
   picks, so captures can run side by side), opens the dashboard, waits for its first
   render, puts the caption bar (scenario, seed, `LAND_AT TP-1`, replay speed) at the top
   of the page and checks it is there before every frame. Frame 0 is taken when the first
   MET appears (T+0), then one screenshot every 1/fps s of wall time in a 1280 × 4000
   viewport.
4. **Assemble** with ffmpeg: every frame is cropped to the page's height at the end of the
   replay (about 2500 px: every panel, from the charts, mode timeline, divert map and
   navigation filter to the navigation-error charts, events, link and commands), then
   palette generation (128 colours), the last frame held 2 s, shrinking the width until
   the file is under `--max-mb` (5).

Options: `--speed`, `--fps`, `--width`, `--max-mb`, `--port-base`, and `--node`,
`--chrome`, `--ffmpeg` (or `HS_NODE`, `HS_CHROME`, `HS_FFMPEG`). On WSL it finds and uses
the Windows `node.exe`, `chrome.exe` (or Edge) and `ffmpeg.exe`, converting their paths
with `wslpath`; the dashboard is reached through WSL's localhost forwarding. On `main`
before #13, seed 7 at 4x and 5 fps gave 45 frames from MET 0 to touchdown and a 2.8 MB
GIF, 960 × 1872 px. Its navigation-filter panel showed "σ not provided" and no accepted or
rejected updates, because fsw flew its stage-1 estimator, which reports neither. Since #13
fsw sends the navigation filter's σ and update counters ([icd.md](icd.md) section 7), and
the panel shows them. The dashboard must be built first
(`cd ground/web && npm ci && npm run build`).

The stage-2 images (the track plot, the flight plots, the two sweep charts and the GIF) in
`docs/img/stage2/` come from `scripts/stage2-results.sh --publish`, with every number of the
README's stage-2 section (`docs/stage2-results.md`).
