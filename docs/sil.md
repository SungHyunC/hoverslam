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
seed (`seed-NNNN/`: `commands.txt`, `fsw.log`, `sim.log`, `events.csv`,
`sim/summary.json`, `sim/truth.csv`, and with `--record-sensors` the sensor replay log
`sim/sensors.hssens`). The runner deletes a seed's `sim/` before flying it, so a crashed
run cannot leave an earlier campaign's outputs to be scored or cross-checked. It also binds
the run's ground port (port base + 100, which no ground station uses in SIL) and decodes
fsw's `TelemetryEvent` packets into `events.csv` (mode changes, faults, command acks);
the telemetry state on the same port is discarded.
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

**Across hosts it is not bit-identical.** CI runs on the `ubuntu-26.04` image (glibc 2.43,
GCC 15.2), pinned for every job in `ci.yml`; the development host is Ubuntu 24.04
(glibc 2.39, GCC 13.3) on an AMD Ryzen 7 7800X3D. In the first CI run, 10 of the 14 calm
and headwind runs compared were not bit-identical to the development host; 9 of them
differed by less than 1 mm and 1 mm/s, but `precision_landing` seed 6 (before the gimbal
trim) landed visibly differently: truth miss 0.816 m against 0.838 m, guidance-relative
0.199 m against 0.253 m, touchdown 0.24 s earlier. Where that comes from:

* **The difference is the glibc version, and `hypot` is the only libm function that
  differs.** A fingerprint of every libm function the
  simulator and fsw call (sin, cos, sin_cos, tan, acos, atan2, ln, log1p, exp,
  pow/powf, hypot and sqrt; 2²¹ inputs per domain, through Rust std and C++ `<cmath>`)
  is bit-identical between CI and the development host for every function but `hypot`,
  in both languages. On CI's own runner (AMD EPYC 9V74), `hypot` under an
  `ubuntu:24.04` container (glibc 2.39) gives the development host's hash, and under the
  runner's glibc 2.43 it does not.
* **The proof:** the 18 `sil-precision` CI runs (calm seeds 1-10, headwind and crosswind
  seeds 1-3 and 6), flown on that runner inside `ubuntu:24.04` (glibc 2.39), are
  byte-identical to the development host's: every `truth.csv` and every truth miss
  (code of e3d2225, 2026-12-08). The same seeds on the same runner with glibc 2.43
  (`main`'s CI) land differently in 16 of 18 runs, 15 of them by less than 0.22 mm and
  calm seed 2 by 59 mm (0.097 m against 0.156 m). The CPU, the toolchain (rustc 1.100.1
  on both; hs-fsw built by GCC 15.2 or 13.3) and libm's ifunc dispatch (both hosts take
  the FMA variants) are not the cause.
* `hypot` enters the flight in the simulator's leg-friction cap
  ([`sim/src/dynamics.rs`](../sim/src/dynamics.rs), at liftoff and touchdown) and
  `Vec3::horizontal_norm` ([`sim/src/math.rs`](../sim/src/math.rs)), and in fsw's
  horizontal position controller, divert planner, tracker and touchdown assessment. The
  first difference is 1 ULP in the IMU specific force at pos_z ≈ 3.0 m, the CoM height
  on the pad: liftoff, where the leg-friction `hypot` acts (frames 249-282 of seeds 2,
  6, 7 are identical before it). A discrete re-plan amplifies it: fsw adopted 41 plans
  locally against 40 on CI for calm seed 6 before the gimbal trim, which turned the ULP
  into 22 mm and 0.24 s (0.816 m truth miss on CI, 0.838 m locally).
* The #15 review's earlier conclusions are wrong for `hypot`: its "glibc version ruled
  out" (a development-host run against the 26.04 libm reproduced the local numbers) and
  its "not libm" (its fingerprint covered only `powf` and `exp`, which do agree). Making
  the simulator and fsw independent of the glibc version (a correctly rounded
  `sqrt(x * x + y * y)` instead of `hypot`) is a separate change (integration part B);
  once `hypot` is replaced, CI and the development host should fly bit-identically, which
  closes the argument.

So the bounds keep a margin over the spread of a large campaign, not over one host's
value for the CI seeds (the worst cases come from 50-100 seeds). Perturbing a seed, for
example by 1-100 ULP in `L_uv`, redraws its guidance error but not its GNSS bias draw;
450 such perturbations of the 18 CI runs all stayed inside the bounds. A given runner
image still gives repeatable numbers for given code, so the bounds catch regressions, not
noise; bump the image only in a PR that re-flies the bounds campaigns.

**Host fingerprint.** [`scripts/host-fingerprint.sh`](../scripts/host-fingerprint.sh)
prints the CPU (`lscpu`), the glibc version and the CPU features its dispatch enabled
(`ld.so --list-diagnostics`), the toolchains, and the libm fingerprint of
[`sim/examples/libm_fingerprint.rs`](../sim/examples/libm_fingerprint.rs): hashes of the
bit patterns of `d.powf(1.2)`, `d.powf(0.4)`, `exp(-dt v / L)` and
`dryden_low_altitude` over heights 3.000-30.000 m in 1 mm steps, through the simulator's
own code, plus dense sweeps of `powf` and `exp` over the same ranges. `sil-precision`
runs it and uploads the full listing (`libm-fingerprint.txt`); run it locally and compare
the hashes. It does not cover `hypot`, the one function that differs (see above): equal hashes
there do not mean equal flights across glibc versions.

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
| `sil-faults` | `hover.toml` + `hover_demo` sequence with `hs-fsw-fault-relay` between hs-sim and hs-fsw corrupting what fsw receives: seven sensor-fault cases, seeds 1-3 ([fsw/README.md](fsw/README.md), "Sensor faults in hover") | every flight touches down inside the simulator's limits without HARD_IMPACT | `sil-faults-report`, `sensor-logs-faults` (the frames fsw received) |
| `nav-crosscheck` | eight cells, {default, variant} configuration × {hover, dispersed, precision, faults} logs: each `sensor-logs-*` artifact replayed by the Python reference, the Rust filter and fsw's C++ filter (`hs-fsw-nav-replay`); the reference vector in the hover cells, the section 10.1 conformance logs and the end-to-end tests in the default hover cell, the synthetic log of `tools/nav/testdata/synthetic` in the faults cells | frame-by-frame agreement ([nav.md](nav.md) 8.3); exactly 10 hover, 13 dispersed, 18 precision and 22 faults-cell logs (21 flights and the synthetic log; `--expect-logs`) | `nav-crosscheck-report-<pass>-<logs>` |
| `nav-crosscheck-summary` | | every cross-check cell passed; merges their summaries into one job summary | |

All jobs run on the `ubuntu-26.04` runner image, pinned in `ci.yml` (see Determinism); a
new job must use it too. The four sensor-log artifacts fail their upload when they hold no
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
runs fsw's C++ replay tool, and the two faults cells replay the 21 fault flights and the
synthetic log. With #16's two dispersed cells and #19's faster reference, the eight cells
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
* stay within the numeric bounds below: the truth miss and the two touchdown speeds, and
  the guidance-relative miss until #13 (ungated since: see "On the navigation filter").

Every table must set every key, or name it in an `ungated` list with a comment saying why;
a missing or unknown key, mode or fault name stops the campaign (exit 2). A non-finite
value fails its bound, and so does a guidance-relative miss whose run has no GNSS bias in
`summary.json` (`"dispersions": null` means dispersions are off: zero bias; a missing key
is missing data).

Each bound comes from a local campaign of the same scenario, sequence and code (this
branch on 3aefc69, the gimbal trim): **precision_landing seeds 1-100, each wind variant
seeds 1-50, all 200 runs landed on TP-1 within the 1.0 m score, every one through
HOVER > DIVERT > TERMINAL_DESCENT > LANDED**. Margins over the worst run of that
campaign: the guidance-relative miss and the touchdown speeds get worst × 1.2, rounded up
to the next 0.05; the truth miss gets worst + 0.10 m, rounded up to the next 0.05 m and
capped at the scenario's 1.0 m limit. A relative margin would pass the limit there: the
truth miss was dominated by each seed's GNSS bias draw (σ 0.3 m per axis), which
navigation did not estimate then, so it was as large as the bias wherever guidance was good.

| Scenario (campaign) | Quantity | Worst in the campaign | Bound | CI seeds: worst |
|---|---|---|---|---|
| `precision_landing` (seeds 1-100) | truth miss | 0.841 m (seed 20) | 0.95 m | 0.796 m (seed 6) |
| | guidance-relative miss | 0.231 m (seed 78) | 0.30 m, ungated since #13 | 0.207 m (seed 7) |
| | touchdown down | 0.539 m/s (seed 58) | 0.65 m/s | 0.529 m/s (seed 2) |
| | touchdown lateral | 0.178 m/s (seed 30) | 0.25 m/s | 0.171 m/s (seed 9) |
| `precision_headwind` (seeds 1-50) | truth miss | 0.839 m (seed 20) | 0.95 m | 0.776 m (seed 6) |
| | guidance-relative miss | 0.213 m (seed 7) | 0.30 m, ungated since #13 | 0.161 m (seed 6) |
| | touchdown down | 0.531 m/s (seed 48) | 0.65 m/s | 0.529 m/s (seed 2) |
| | touchdown lateral | 0.169 m/s (seed 9) | 0.25 m/s | 0.078 m/s (seed 6) |
| `precision_crosswind` (seeds 1-50) | truth miss | 0.851 m (seed 20) | 1.0 m (the cap) | 0.766 m (seed 6) |
| | guidance-relative miss | 0.264 m (seed 9) | 0.35 m, ungated since #13 | 0.173 m (seed 1) |
| | touchdown down | 0.532 m/s (seed 21) | 0.65 m/s | 0.529 m/s (seed 2) |
| | touchdown lateral | 0.178 m/s (seed 30) | 0.25 m/s | 0.080 m/s (seed 6) |

"CI seeds: worst" is from the development host; the CI runner's values are in the
`sil-precision` job summary (see Determinism above for why they can differ). Seed 6 is in
the wind CI sets because it was the worst guidance-relative miss of both wind campaigns
before the gimbal trim. `precision_crosswind`'s truth-miss bound sits at the 1.0 m cap, so
it adds nothing beyond `precision_landing_ok`. Against the bounds of the first version of
this file (on 2d43dc9), the trim tightened five: calm guidance-relative 0.35 → 0.30 m and
lateral 0.30 → 0.25 m/s, headwind truth 1.0 → 0.95 m, guidance-relative 0.40 → 0.30 m and
lateral 0.30 → 0.25 m/s; the crosswind guidance-relative bound rose from 0.30 to 0.35 m
(worst 0.223 → 0.264 m, seed 9). The campaigns, as the results table prints them:

| Campaign | Seeds | Landed on target | Within 1.0 m | Passed | Truth miss min / med / max | Guidance-relative miss min / med / max | Touchdown down med / max | Touchdown lateral med / max | Propellant LAND_AT → touchdown min / med / max | Overruns (runs), longest cycle |
|---|---|---|---|---|---|---|---|---|---|---|
| Calm | 1-100 | 100/100 on TP-1 | 100/100 | 100/100 | 0.03 / 0.36 / 0.84 m | 0.00 / 0.09 / 0.23 m | 0.52 / 0.54 m/s | 0.09 / 0.18 m/s | 90.0 / 91.5 / 95.3 kg | 130 (46), 42.0 ms |
| Headwind | 1-50 | 50/50 on TP-1 | 50/50 | 50/50 | 0.06 / 0.33 / 0.84 m | 0.01 / 0.10 / 0.21 m | 0.51 / 0.53 m/s | 0.08 / 0.17 m/s | 90.3 / 91.5 / 96.0 kg | 107 (37), 40.1 ms |
| Crosswind | 1-50 | 50/50 on TP-1 | 50/50 | 50/50 | 0.04 / 0.33 / 0.85 m | 0.03 / 0.10 / 0.26 m | 0.52 / 0.53 m/s | 0.08 / 0.18 m/s | 90.3 / 91.5 / 95.6 kg | 387 (46), 63.2 ms |

Landed on target: intact, within the vehicle's touchdown limits and inside the target pad's 3 m landing zone. Within 1.0 m: also within the scenario's precision score (`[pass.landing]`, 1.0 m truth miss). Passed: every check of the campaign, regression bounds and mode gate included. Truth miss: base centre at touchdown to the target-pad centre (`summary.json` `landing.miss_distance_m`). Guidance-relative miss: |touchdown + GNSS horizontal bias − pad|, the part guidance controls (docs/fsw/guidance.md). Propellant from the last HOVER sample before DIVERT to the touchdown tick (`truth.csv`). Overruns are fsw cycles over the 10 ms budget, summed over the campaign (runs with any), and the longest cycle: in afap SIL they measure the host (a flight with overruns is bit-identical to one without), so they are reported, and the LOOP_OVERRUN fault they raise is the one fault the bounds allow.

**On the navigation filter (#13).** Since #13 fsw flies the navigation filter, not the
stage-1 estimator, so every CI seed flies a new trajectory. The bounds above come from the
stage-1 campaigns and are not re-derived for the filter (stage 2 integration, part B).
Since #16 the filter has 19 error states: it estimates each seed's GNSS bias on the launch
pad (docs/nav.md 7.5), so the truth miss no longer follows the bias draw. The
guidance-relative miss, |touchdown + GNSS bias − pad|, assumes the estimate carries the
whole bias; on the filter it carries the bias estimate as well, so the three tables of
`precision_bounds.toml` list `max_guidance_miss_m` as ungated, and part B replaces the
quantity with |fsw's estimate in the first LANDED packet − pad|. On the development host
all 18 CI runs on the 19-state filter pass the gate: HOVER > DIVERT > TERMINAL_DESCENT >
LANDED, no ABORT, no fault, every event delivered. The worst of each quantity, with the
15-state filter's and the stage-1 value ("CI seeds: worst" above) in brackets. "With `b_p`"
is |touchdown + GNSS bias − `b_p` − pad|, with the filter's `b_p` at the touchdown tick from
replaying the recorded sensors through `hs-fsw-nav-replay`: the miss guidance controls on
the 19-state filter.

| Scenario (CI seeds) | Truth miss | Guidance-relative miss (ungated) | With `b_p` | Touchdown down | Touchdown lateral |
|---|---|---|---|---|---|
| `precision_landing` (1-10) | 0.166 m, seed 3 (0.774; 0.796) | 0.762 m, seed 9 (0.186; 0.207) | 0.251 m, seed 9 | 0.521 m/s, seed 5 (0.524; 0.529) | 0.082 m/s, seed 3 (0.098; 0.171) |
| `precision_headwind` (1-3, 6) | 0.154 m, seed 6 (0.777; 0.776) | 0.646 m, seed 6 (0.137; 0.161) | 0.146 m, seed 6 | 0.525 m/s, seed 2 (0.525; 0.529) | 0.073 m/s, seed 3 (0.089; 0.078) |
| `precision_crosswind` (1-3, 6) | 0.169 m, seed 3 (0.760; 0.766) | 0.664 m, seed 6 (0.122; 0.173) | 0.131 m, seed 6 | 0.525 m/s, seed 2 (0.524; 0.529) | 0.077 m/s, seed 3 (0.051; 0.080) |

Gated as before, the guidance-relative miss would fail 10 of the 18 runs (0.49-0.76 m
against 0.30 and 0.35 m) and nothing else would: it follows each seed's bias draw
(0.07-0.74 m), while the filter's `b_p` is within 0.01-0.23 m of the draw at touchdown and
the truth miss is 0.03-0.17 m.

**Re-deriving.** After a change that moves the numbers on purpose (the 19-state filter is
one: part B re-derives the bounds for it), fly the campaigns again with the bounds, read the
worst cases from the table, apply the same margins and update `precision_bounds.toml`,
this table and the `derivation` strings. A run that fails the mode or fault gate is a
finding, not a bound to widen:

```sh
seq=config/sequences/precision_landing.toml
b=tools/sil/precision_bounds.toml
scripts/sil.sh --scenario sim/scenarios/precision_landing.toml --sequence $seq --bounds $b --seeds 1-100 --jobs 8 --out out/bounds/precision_landing
scripts/sil.sh --no-build --scenario sim/scenarios/precision_headwind.toml --sequence $seq --bounds $b --seeds 1-50 --jobs 8 --out out/bounds/precision_headwind
scripts/sil.sh --no-build --scenario sim/scenarios/precision_crosswind.toml --sequence $seq --bounds $b --seeds 1-50 --jobs 8 --out out/bounds/precision_crosswind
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
steady wind. That uniform profile is a simplification: MIL-F-8785C's logarithmic mean-wind
profile would give about 1.24 × W20 at the 20 m hover height (z0 = 0.15 ft) for the same
W20. That gives σ_w = 0.6 m/s and σ_u ≈ 1.1 m/s at 20 m. (`precision_landing.toml`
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

One markdown row per campaign (`report.json`): runs landed on the target pad (intact,
within the touchdown limits and inside its 3 m zone), runs within the 1.0 m precision
score, runs passed (every check, bounds and mode gate included), truth miss and guidance-relative miss (min / median / max), touchdown vertical and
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
seeds (0 m/s once, shared by both directions) and writes `sweep.md`, `sweep.json` and
`sweep.svg`: landed fraction, truth miss and guidance-relative miss against wind speed, and
for every point the touchdown speeds, the largest tilt, the propellant and **why runs
failed**. A failed run is classified from its summary and truth log: LAND_AT refused (no
divert, with the distance to the pad and the drift off LP-1 at the LAND_AT time), missed
the pad centre by more than 1 m, touchdown too fast, tipped over, fsw ABORT.
`--report-only` re-renders from existing campaigns.

**Results** (fsw judging the touchdown at contact with a 5-cycle look-back and the gate
accepting LANDED > IDLE; seeds 1-10 per point, 170 runs; "landed" is the CI gate's criteria
above, without its regression bounds; the first look-back, 3 cycles on e3d2225, gave the
same verdicts run by run):

| Mean wind (= W20) | Headwind: landed | truth / guidance-relative miss, median (max) | touchdown lateral max | Crosswind: landed | truth / guidance-relative miss, median (max) | touchdown lateral max |
|---|---|---|---|---|---|---|
| 0 m/s | 10/10 | 0.32 (0.78) / 0.13 (0.20) m | 0.17 m/s | 10/10 | (the same runs) | |
| 5 m/s | 10/10 | 0.32 (0.78) / 0.13 (0.21) m | 0.17 m/s | 10/10 | 0.32 (0.77) / 0.15 (0.21) m | 0.17 m/s |
| 10 m/s | 10/10 | 0.34 (0.82) / 0.11 (0.24) m | 0.19 m/s | 10/10 | 0.32 (0.75) / 0.15 (0.24) m | 0.15 m/s |
| 15 m/s | 10/10 | 0.38 (0.84) / 0.18 (0.34) m | 0.21 m/s | 10/10 | 0.35 (0.70) / 0.19 (0.36) m | 0.16 m/s |
| 20 m/s | 10/10 | 0.42 (0.88) / 0.24 (0.45) m | 0.23 m/s | 10/10 | 0.39 (0.73) / 0.26 (0.45) m | 0.22 m/s |
| 25 m/s | 10/10 | 0.26 (0.96) / 0.35 (0.57) m | 0.42 m/s | 10/10 | 0.38 (0.86) / 0.40 (0.62) m | 0.36 m/s |
| 30 m/s | 10/10 | 0.32 (0.57) / 0.38 (0.91) m | 0.46 m/s | 8/10 | 0.53 (1.11) / 0.53 (0.77) m | 0.51 m/s |
| 35 m/s | 8/10 | 0.53 (1.64) / 0.56 (1.75) m | 0.53 m/s | 6/10 | 0.88 (1.24) / 0.71 (1.17) m | 0.51 m/s |
| 40 m/s | 4/10 | 1.16 (55.7) / 1.38 (55.3) m | 0.59 m/s | 5/10 | 0.57 (1.17) / 0.66 (1.40) m | 0.79 m/s |

Misses are over every run with a touchdown, landed or not. The flights are the same as in
the sweep before the touchdown fix (on 3aefc69: the same misses and touchdown speeds); only
the verdicts changed. That sweep had headwind 35/40 m/s at 3/10 and 1/10 and crosswind
25-40 m/s at 9, 8, 3 and 2 of 10, because 15 runs the simulator passed failed the gate: 9
on fsw's own HARD_IMPACT and 6 ending in IDLE. Both were artifacts, and neither happens
now:

* **The 9 HARD_IMPACTs** (25-40 m/s) all came from fsw's **lateral** criterion, not the
  sink rate (the sink rate peaked at 0.50-0.54 m/s, a quarter of the 2.0 m/s limit). fsw
  judged the largest estimated horizontal speed over the whole last metre, and that went
  over 0.5 m/s in two ways the simulator's touchdown limits do not count:
  * 7 runs: a gust pushed the vehicle sideways above 0.5 m/s (0.53-0.68 m/s estimated)
    higher in the last metre, and guidance braked it before the feet touched;
  * 2 runs (head-40 and cross-40 seed 1): the vehicle touched down tilted 7-9° on its
    downwind leg with the base centre still 0.16-0.22 m up, then pivoted about that foot;
    the CoM's sideways swing after contact was counted as approach speed.

  fsw now judges the horizontal speed **at contact** (docs/icd.md 7.1): the largest of
  its estimate over the contact cycle and the 5 cycles before it (50 ms; the descent is
  arrested 2-5 cycles after the first foot falls in the 160 sweep runs that reach
  contact). fsw's own values at the contact cycle in these 9 runs, traced at 100 Hz:

  | Run | Base height | Tilt | vz | Horizontal at contact | Sink (zone max) |
  |---|---|---|---|---|---|
  | cross-25 s4 | 0.018 m | 1.3° | −0.246 m/s | 0.148 m/s | 0.52 m/s |
  | cross-35 s5 | 0.063 m | 1.7° | −0.237 m/s | **0.468 m/s** | 0.53 m/s |
  | cross-35 s6 | 0.027 m | 2.5° | −0.224 m/s | 0.209 m/s | 0.51 m/s |
  | cross-40 s1 (class B) | 0.211 m | 8.5° | **−0.239 m/s** | 0.235 m/s | 0.53 m/s |
  | cross-40 s10 | 0.051 m | 2.9° | −0.246 m/s | 0.248 m/s | 0.53 m/s |
  | head-35 s5 | 0.069 m | 2.7° | −0.218 m/s | 0.316 m/s | 0.52 m/s |
  | head-35 s7 | 0.064 m | 3.7° | −0.199 m/s | 0.223 m/s | 0.52 m/s |
  | head-35 s9 | 0.032 m | 0.8° | −0.211 m/s | 0.359 m/s | 0.50 m/s |
  | head-40 s1 (class B) | 0.160 m | 6.6° | **−0.225 m/s** | 0.408 m/s | 0.54 m/s |

  All 9 are in limits (0.15-0.47 m/s against 0.5), and no sweep run trips with the
  5-cycle window. The thinnest margin is cross-35 s5: 0.468 m/s, 0.032 below the limit
  (its truth at first contact is 0.432 m/s; with the 3-cycle window its 50 Hz telemetry
  showed 0.38 m/s). The truth at first contact in the 9 runs is 0.08-0.43 m/s, which the
  simulator passed.

  **The class B margin is thin.** The two pivots are caught as contact only because the
  estimated |vz| is under `touchdown.speed_mps` (0.25 m/s) on the cycle fsw latches, by
  0.011 m/s (cross-40 s1) and 0.025 m/s (head-40 s1). With |vz| a little over 0.25 m/s
  during the pivot, contact comes later, when the base settles, and the swing would be
  judged: `ImpactMonitor.OneLegPivotJustOverTheArrestSpeedLatchesLate` pins that case.
  The figures come from the current estimator; a new estimator (the EKF) must
  re-measure them.
* **The 6 LANDED → IDLE runs** (35-40 m/s): fsw leaves LANDED for IDLE on a 5 s timer
  (`landed_settle_s`), and in these winds the simulator, which ends a run when the vehicle
  has settled (under 0.05 m/s and 0.02 rad/s), had not ended them by then. The landing was
  within limits; the gate now accepts IDLE after LANDED (above).

Where and why it stops landing:

* **Up to 20 m/s nothing changes** that the seeds can tell apart: the truth miss stays
  at the GNSS bias (median 0.32-0.42 m) and the guidance-relative miss at 0.11-0.26 m.
* **From 20 m/s the tracking error grows**: the guidance-relative miss reaches a median
  0.35-0.40 m at 25 m/s (max 0.57 / 0.62 m) and the touchdown lateral speed approaches
  the 0.5 m/s limit (0.42-0.46 m/s headwind at 25-30 m/s). The truth miss does not grow as
  fast because the guidance error is independent of the GNSS bias and sometimes cancels
  it. Propellant from LAND_AT to touchdown rises from 91 kg to 115 kg (headwind, 30 m/s).
* **The edge is 30-35 m/s, the crosswind first.** Every failure is the simulator's
  verdict: a touchdown over the 0.5 m/s lateral limit (0.50-0.79 m/s at first contact;
  crosswind 30 m/s seed 5, 35 m/s seeds 4 and 10, 40 m/s seeds 4-7; headwind 35 and
  40 m/s seed 10, and headwind 40 m/s seed 2 at 0.55 m/s after a refused LAND_AT, below)
  or a miss over 1 m (1.10-2.38 m). The largest airborne tilt reaches
  16-17°, the tracker's 16° limit in DIVERT and TERMINAL_DESCENT, so the vehicle runs out
  of lateral authority against the wind and the turbulence (σ_u ≈ 6.3 m/s at 20 m height
  in a 35 m/s wind). A touchdown too fast sideways ends the run before fsw confirms the
  touchdown, so fsw is still in TERMINAL_DESCENT; no run enters ABORT.
* **At 40 m/s headwind the divert often never starts**: during the climb and the hover
  the stage-1 position hold is blown 18-26 m downwind of LP-1, which puts TP-1 68-76 m
  away, outside the glide-slope cone over the gate (about 68 m from a 20 m hover), so fsw
  refuses LAND_AT (seeds 2, 3, 6) and the vehicle lands where it is, 54-56 m from TP-1.
  The crosswind does not push the vehicle away from TP-1, so it keeps diverting at
  40 m/s, and 5 of 10 meet the gate.

The full table, the failed runs one by one and the plot are in `out/wind-sweep/` after
`tools/sil/wind_sweep.py --speeds 0,5,10,15,20,25,30,35,40 --seeds 1-10 --jobs 8`.

### Trajectory plot (`plot_tracks.py`)

```sh
tools/sil/plot_tracks.py out/sil-precision/precision_landing --max-runs 20 --out tracks.svg
```

An SVG with two panels: the truth tracks of every run from above with LP-1, TP-1 and
their 3 m landing zones (and the steady-wind arrow), and a close-up of TP-1 with the
touchdown scatter (truth, and truth + GNSS bias, joined by a line), the scenario's 1.0 m
precision circle and the median truth miss. The wind arrow (1.2 m per m/s) points where
the wind blows to. A run whose `summary.json` has no GNSS bias stops the plot (exit 2):
`"dispersions": null` is zero bias, a missing key is not. CI writes it for the calm campaign into the
`sil-precision-report` artifact.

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

The stage-2 images (results table, sweep, track plot, GIF) are regenerated on the final
main for the README; drafts stay out of the repository.
