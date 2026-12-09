# hs-fsw: flight software

The flight software of the hoverslam hopper: a C++20 100 Hz GNC loop that flies the
vehicle in lockstep with the simulator (interface: [docs/icd.md](../icd.md)). Stage 1
covers a hover demo: arm, climb to a commanded altitude, hover, descend, land, safe.
Stage 2 adds the navigation filter of [docs/nav.md](../nav.md), which is now the flight
estimator, with the stage-1 estimator kept as its backup (see Estimation); the divert
guidance (`LAND_AT`) follows.

## Measured results

All numbers come from a local run on WSL2 (Ubuntu 24.04, g++ 13.3, RelWithDebInfo) on the
development PC (AMD Ryzen 7 7800X3D). The tests that produce them are listed so you can
reproduce them.

**Against the real simulator** (`scripts/sil.sh --seeds 1-10 --jobs 1`: `hs-fsw --sequence
config/sequences/hover_demo.toml` with `hs-sim --scenario sim/scenarios/hover.toml --pacing
afap`, scored by `hs-sim`'s `summary.json`; the hover statistics come from the sim's truth
model):

| Seed | Hover altitude error, settled (max / RMS) | Whole HOVER (max) | Touchdown vertical / lateral | Off pad | Touchdown tilt | Cycle mean / p99 / max | Filter step mean / p99 / max | Verdict |
|---|---|---|---|---|---|---|---|---|
| 1 | 0.044 / 0.015 m | 0.050 m | 0.512 / 0.024 m/s | 0.06 m | 0.02° | 58.2 / 105 / 200 µs | 29.4 / 67 / 165 µs | PASS |
| 2 | 0.048 / 0.016 m | 0.052 m | 0.511 / 0.005 m/s | 0.15 m | 0.13° | 56.8 / 94 / 179 µs | 28.7 / 60 / 127 µs | PASS |
| 3 | 0.037 / 0.012 m | 0.043 m | 0.510 / 0.032 m/s | 0.06 m | 0.07° | 55.2 / 98 / 215 µs | 28.1 / 58 / 182 µs | PASS |
| 4 | 0.039 / 0.013 m | 0.046 m | 0.511 / 0.010 m/s | 0.03 m | 0.09° | 55.3 / 93 / 210 µs | 27.9 / 56 / 161 µs | PASS |
| 5 | 0.045 / 0.015 m | 0.050 m | 0.514 / 0.011 m/s | 0.17 m | 0.11° | 54.7 / 84 / 181 µs | 27.9 / 54 / 153 µs | PASS |
| 6 | 0.037 / 0.012 m | 0.043 m | 0.510 / 0.011 m/s | 0.14 m | 0.05° | 57.7 / 91 / 167 µs | 29.3 / 59 / 136 µs | PASS |
| 7 | 0.040 / 0.013 m | 0.046 m | 0.508 / 0.016 m/s | 0.07 m | 0.06° | 57.7 / 95 / 186 µs | 29.3 / 59 / 158 µs | PASS |
| 8 | 0.041 / 0.014 m | 0.046 m | 0.510 / 0.023 m/s | 0.08 m | 0.03° | 58.3 / 96 / 170 µs | 29.4 / 60 / 125 µs | PASS |
| 9 | 0.043 / 0.014 m | 0.050 m | 0.515 / 0.010 m/s | 0.16 m | 0.12° | 59.0 / 107 / 191 µs | 29.7 / 70 / 133 µs | PASS |
| 10 | 0.036 / 0.012 m | 0.042 m | 0.510 / 0.006 m/s | 0.15 m | 0.07° | 58.2 / 96 / 195 µs | 29.4 / 59 / 165 µs | PASS |

"Settled" excludes the sim's `hover_settle_s` transient. Each run reaches a 20.01 to
20.02 m apex, hovers for exactly 10.0 s, uses 155 kg of propellant, touches down 36.74 to
36.78 s after start, and has 0 clamped commands, 0 retransmissions and 0 overruns; each 39 s
flight takes 0.40 to 0.45 s of wall time. Both processes exit 0. The cycle is timed from
SensorFrame receipt to ActuatorCommand sent; percentiles are upper edges of 1 µs bins.

The table is the 19-state filter (this branch since its rebase onto #16), flown one run at a
time on an idle host (load average below 1). Its filter step costs twice the 15-state
filter's: a mean of 27.9 to 29.7 µs against 14.4 to 15.4 µs (p99 54 to 70 µs against 30 to
38 µs), as the covariance products grow with 19³ / 15³ = 2.03. The cycle costs about 14 µs
more (mean 54.7 to 59.0 µs against 42.4 to 44.2 µs, p99 84 to 107 µs against 64 to 77 µs).
On the 15-state filter the same seeds hovered within 0.035 to 0.045 m after settling (0.042
to 0.050 m over the whole HOVER) and landed 0.05 to 0.29 m off the pad.

The same seeds on the stage-1 estimator (main before the filter flew, same machine, one run
at a time): settled hover error 0.042 to 0.051 m max, whole HOVER 0.051 to 0.061 m, touchdown
0.507 to 0.517 m/s, 0.08 to 0.38 m off the pad; cycle mean 28.4 to 31.8 µs, p99 40 to 52 µs,
max 97 to 1737 µs (one WSL scheduling stall), 0 overruns. Guidance, control and the simulated
sensors are the same, so the smaller errors come from the filter's estimate; each cycle
costs about 27 µs more, almost all of it the filter step (the stage-1 estimator still runs as
the backup). With four runs in parallel (`--jobs 4`, on the 15-state filter) the cycle mean
was 44 to 53 µs and one run had a 5.1 ms maximum from WSL scheduling, still inside the 10 ms
budget.

A filter step that fuses a GNSS fix (one cycle in ten: 382 of about 3,920 per flight) costs
about twice an average step: in the table's runs 52.3 to 57.2 µs on average, p99 73 to
155 µs, at most 165 µs (on the 15-state filter, at a load average of 8 to 9: 28 to 39 µs,
p99 52 to 71 µs, at most 203 µs).

Without host preemption the costs are lower. `NavFilter::step` was run over the 10 flights
20 times, keeping the minimum time of each frame. A GNSS update then takes 49.8 µs on
average and 54.5 µs at most; the other steps take 24.4 µs and 29.0 µs (on the 15-state
filter 25.8 and 26.8 µs, and 12.3 and 13.8 µs).

**Cycle budget with the planner** (the 18 runs of the `sil-precision` CI job, one at a time,
afap, on the development host at a load average (1 min) of 3.4 to 3.8 from other work, not
idle: LAND_AT to TP-1 at 14 s; guidance.md, Planner thread and handoff). The planner runs in
its own thread, so no cycle carries planner work; a cycle that waited for its plan at the
handoff is counted without that wait, every other cycle in full.

| | Before the thread (main) | Planner thread |
|---|---|---|
| Cycle mean | 81 to 102 µs | 60 to 75 µs |
| p99 | 744 to 957 µs | 101 to 168 µs |
| p99.9 | 2.08 to 3.01 ms | 137 to 347 µs |
| Max (median of the 18) | 2.22 to 3.88 ms (2.71 ms) | 0.19 to 1.95 ms (0.27 ms) |
| Slowest cycle in | DIVERT, the first-plan cycle (12 planner units), 18 of 18 | DIVERT 7, ASCENT 5, TERMINAL_DESCENT 3, LANDED 2, HOVER 1 |
| Overruns | 0 | 0 |

On CI's shared runner (4 flights at a time) the median of the 18 runs' slowest cycles is
6.94 ms on main (run 48205507217) and 3.52 ms with the thread (run 48206744057); 2 of the
18 runs had one cycle over the budget in each (afap: reported, not scored). The budget is 10 ms. On an idle host
before the thread the filter step took 27.8 to 30.7 µs on average, p99 55 to 78 µs, at most
210 µs; with a GNSS update 52.4 to 58.3 µs on average.

**Navigation filter against the reference** (docs/nav.md section 8.3):

* The reference vector (`interface/nav/reference_vector.json`, 1049 frames):
  `NavReference.EveryFrameAgreesWithTheReference` checks every frame in the Debug,
  RelWithDebInfo and ASan + UBSan builds. Largest normalized difference: 0 for the state,
  the quaternion and the covariance (tolerance 1e-9); the records are bit-identical.
* Recorded flights (`scripts/nav-crosscheck.sh`, the eight cells of the CI job: two
  configurations times four sets of logs): the C++ (`hs-fsw-nav-replay`), Rust and Python
  implementations replayed the 10 SIL flights above (3919 to 3923 frames), the 13 SIL flights
  of the `sil-dispersed` job (10 hovers with dispersed sensor biases, 3911 to 3931 frames, and
  3 of them with a 30 s hold on the pad, 6714 to 6722), the 18 SIL precision landings of the
  `sil-precision` job (3705 to 3826), the 21 SIL fault flights below (the frames fsw
  received, 2926 to 3922), the synthetic held-epoch log (450) and the vector's sensor stream
  (1049). With the repository's configuration all 192 comparisons agree, every record
  bit-identical: the largest normalized difference is 0. The replays of the fault flights
  end with the reset counts fsw logged at exit (27, 114 to 115, 140 to 142, 17 to 27, 1 to
  2, and 0 after a GNSS outage; one altimeter flight reset once more after its last
  telemetry packet, so the table below shows 141 for it). Each implementation refuses the 5
  conformance logs that section 10.1 refuses and reads the truncated one alike (3 more
  comparisons, bit-identical).
* The same 64 logs with the committed variant configuration
  (`tools/nav/testdata/variant/`: both lever arms off the body axis, other gates and recovery
  limits): all 192 comparisons bit-identical.
* The variant pass catches what the repository's configuration cannot: with the sign of the
  mount-x term in the C++ altimeter H flipped, the repository pass still agrees on every log,
  and the variant pass fails on every log (every comparison with C++), first in `p_x` at
  frames 373 to 377 on the flights and at frame 282 on the vector. This was measured before
  #15, on 20 logs: the 10 hover flights, 9 of the fault flights and the vector.

**Sensor faults** (`scripts/sil-faults.sh`, the CI job `sil-faults`: eight cases on seeds 1
to 3, with `hs-fsw-fault-relay` between hs-sim and hs-fsw corrupting the frames fsw
receives, `fsw/tests/sil_faults.py`). Seven are in hover, on the hover demo from 2 s into
HOVER; one is on the precision-landing mission in TERMINAL_DESCENT, 14.5 s after HOVER
began. The table below also has the three abort cases of docs/fdir.md section 4.5 as they
were measured here, with the onset 9.2 s after HOVER began in DIVERT (8.2 s after `LAND_AT`,
the vehicle at divert speed) and 14.5 s in TERMINAL_DESCENT. They now fly in the CI job
`sil-fdir` (`tools/sil/sil_fdir.py`), the DIVERT outage 8.8 s after HOVER began, where fsw
without the arrest of #30 crashes (docs/fdir.md section 4.5). A jump, the altimeter offset
and the 20 s ramp make the filter `INVALID`; fsw aborts and flies the fallback descent on
the gated backup to touchdown (docs/icd.md section 9.1). The 60 s ramp is not caught while
it matters: the filter takes the drift into its receiver bias estimate `b_p` and stays
`NOMINAL`, so the vehicle lands where the filter put it, 0.79 to 1.02 m from the launch
point. The ramp may be caught only after touchdown, or not in flight at all (docs/nav.md
§7.4). On seeds 1 to 3 the filter became `INVALID` 19.8 to 21.1 s after the onset, 0.7 to
1.9 s before touchdown; those times are observations, not a bound. On seed 7 `NAV_INVALID`
came 0.16 s after `LANDED` (0.83 m from the launch point) and cleared 0.3 s later; while it
is active it refuses a `LAUNCH` with `FAULT_ACTIVE`.
A GNSS outage aborts on `GNSS_LOST` with the filter DEGRADED, so that ABORT flies the
filter. The largest `NAV_RESET` value is the largest position change a reset reported; the
reset takes `b_p` off the fix, so it includes the bias estimate (docs/icd.md section 7.1):

| Case | Touchdown vertical / lateral | From the abort start to touchdown | From the launch point to touchdown | HARD_IMPACT | Abort fault | NAV_INVALID episodes | NAV_RESET events / resets | Largest NAV_RESET |
|---|---|---|---|---|---|---|---|---|
| Receiver off by (15, 0, 8) m for 3 s | 0.52 / 0.01 to 0.03 m/s | 0.02 to 0.12 m | 0.06 to 0.15 m | none | NAV_INVALID | 1 (cleared 2.9 s later) | 3 / 27 | 15.85 to 17.70 m |
| Receiver off by (15, 0, 8) m for good | 0.52 / 0.01 to 0.03 m/s | 0.03 to 0.15 m | 0.09 to 0.19 m | none | NAV_INVALID | 1 (cleared on the ground) | 12 / 114 to 115 | 15.85 to 17.70 m |
| Altimeter reads 8 m long for good | 0.52 to 0.54 / 0.01 to 0.03 m/s | 0.02 to 0.16 m | 0.05 to 0.20 m | none | NAV_INVALID | 1 (never cleared) | 14 to 15 / 140 to 141 | 2.43 to 4.12 m |
| Receiver offset ramped to (15, 0, 8) m over 20 s | 0.52 to 0.53 / 0.01 to 0.04 m/s | 0.42 to 0.70 m | 0.41 to 0.57 m | none | NAV_INVALID | 3 | 4 to 6 / 17 to 27 | 4.47 to 5.56 m |
| The same ramped over 60 s | 0.50 / 0.05 to 0.07 m/s | 0.05 to 0.09 m | 0.79 to 1.02 m | none | NAV_INVALID, possibly only after touchdown or not in flight at all (seed 7: 0.16 s after `LANDED`); on seeds 1 to 3 0.7 to 1.9 s before touchdown, observed, not a bound | 1 | 1 / 1 to 2 | 2.42 to 3.79 m |
| No GNSS fix for 3 s | 0.51 to 0.52 / 0.00 to 0.03 m/s | 0.04 to 0.17 m | 0.10 to 0.19 m | none | GNSS_LOST | 0 | 0 / 0 | none |
| No GNSS fix for 8 s | 0.51 to 0.52 / 0.04 to 0.06 m/s | 0.03 to 0.11 m | 0.10 to 0.22 m | none | GNSS_LOST | 0 | 0 / 0 | none |
| In DIVERT: no GNSS fix for 8 s | 0.50 to 0.51 / 0.07 to 0.08 m/s | 3.58 to 3.68 m | 48.04 to 48.45 m | none | GNSS_LOST | 0 | 0 / 0 | none |
| In DIVERT: receiver off by (15, 0, −8) m for good | 0.51 to 0.52 / 0.02 to 0.07 m/s | 4.33 to 4.54 m | 46.75 to 47.26 m | none | NAV_INVALID | 1 (cleared on the ground) | 10 / 93 to 95 | 16.72 to 18.66 m |
| In TERMINAL_DESCENT: altimeter reads 8 m long for good | 0.50 to 0.53 / 0.14 to 0.18 m/s | 0.52 to 1.04 m | 48.84 to 49.50 m | none | NAV_INVALID | 1 (never cleared) | 10 / 92 to 94 | 2.30 to 2.62 m |
| In TERMINAL_DESCENT: altimeter reads 0.3 m long for good | 0.49 to 0.51 / 0.13 to 0.16 m/s | 0.62 to 1.21 m | 48.67 to 49.38 m | none | NAV_INVALID | 1 (cleared 0.33 s later) | 1 / 1 | 0.89 to 1.76 m |

The DIVERT cases abort while moving; the arrest (Flight modes) stops the vehicle 3.6 to
4.5 m on, and it lands there. Without the fixes (main at #29), the receiver 8 m low made the
antenna check read a tip-over and cut the engine of an upright vehicle in the air on every
seed (8.2 to 9.1 m/s at contact). The outage lands on main too: with the planner thread the
vehicle is slower at the onset and the hold point's loop brings it down 0.17 to 0.28 m from
where the abort began. Before the planner thread it overshot the hold point and touched
down on the swing back at 1.93 to 1.96 m/s lateral, which the arrest fixed. Both TERMINAL_DESCENT
cases abort nearly at rest over the pad (no arrest). The 8 m case is unchanged by the
safe-abort fixes: a regression guard of the fallback descent, not evidence for them. The
0.3 m case is the stalled-descent touchdown's: the fallback descent flies GNSS heights that
read high, the descent stalls on the ground with the estimate above it, and the stall rule
(Touchdown assessment) lands it. Without the rule the engine ran on the ground for about
60 s and the vehicle skidded 97 to 128 m from the launch point (0/3, the simulator's lateral
and tilt limits, fsw still in ABORT). Offsets of 0.6, 1.2 and 2.5 m land with or without the
rule.

On the 15-state filter (before #16) the jumps, the altimeter offset and the outages gave
the same rows to within 0.02 m and 0.01 m/s (140 to 142 altimeter resets). The ramps
differed: the 20 s ramp had 3 to 4 `INVALID` episodes, 7 `NAV_RESET` events and 43 to 44
resets, and landed 0.55 to 0.70 m from the abort start. The 60 s ramp was caught 10.8 to
12.7 s after its onset, early in the descent; the vehicle then followed the backup 0.92 to
1.15 m from the abort start, at 0.20 to 0.25 m/s laterally.

All 33 flights (as measured, with the three abort cases) end LANDED within the touchdown limits, and no fallback descent switches
back to the filter: after the 3 s jump the filter is valid again 2.9 s after it became
`INVALID` and is reported so, but the descent stays on the backup. Before the fallback was
held to touchdown (on the 15-state filter), the descent went back to the filter whenever it
recovered: the 3 s jump then landed 0.23 to 0.33 m from the abort start, and the 20 s ramp,
whose filter was confirmed onto the drifting receiver 3 to 4 times, switched the source 6
to 8 times in one descent (0.23 to 0.59 m). The hold costs the 20 s ramp distance: the
backup follows a slow drift until its gate catches it, and the vehicle now follows the
backup to the ground (on the 15-state filter the 60 s ramp landed 0.41 to 0.90 m from the
abort start without the hold; see Limits of the fallback). The closed-loop
harness flies the first three cases (`ClosedLoop.SensorFaultsInHoverAbortOnTheGatedBackup`,
seed 42): touchdown 0.53 to 0.54 m/s, the vehicle ends 0.01 to 0.10 m from where the abort
began, and no ABORT cycle flies the filter.

The rest of this section comes from the C++ test harness:

**Hover demo** (`config/sequences/hover_demo.toml`: ARM at T+1 s, LAUNCH 20 m with a
10 s hover at T+2 s once the filter is NOMINAL). Truth taken from the test plant at 1 kHz.

| Run | Altitude error in HOVER (max / RMS) | Lateral drift in HOVER | Touchdown vertical / lateral | Off pad | Propellant |
|---|---|---|---|---|---|
| Noise-free | 0.047 m / 0.019 m | 0.00 m | 0.51 m/s / 0.00 m/s | 0.00 m | 155 kg |
| Sensor noise per `vehicle.toml` | 0.051 m / 0.021 m | 0.12 m | 0.51 m/s / 0.01 m/s | 0.06 m | 155 kg |
| Noise + 3.6 m/s wind | 0.052 m / 0.021 m | 0.08 m | 0.51 m/s / 0.02 m/s | 0.13 m | 155 kg |
| Real `hs-fsw` process over UDP (`hs_fsw.sil_smoke`, noise) | 0.042 m / 0.018 m | n/a | 0.51 m/s / 0.01 m/s | 0.23 m | n/a |

Touchdown limits from `vehicle.toml` are 2.0 m/s vertical and 0.5 m/s lateral. The
maximum altitude error happens at hover capture (ASCENT ends within 0.3 m and 0.3 m/s
of the target); after that the vehicle holds within a few centimetres. The vehicle lands
36.8 s after the start (34.8 s after LAUNCH). Source: `ClosedLoop.*` in `fsw/tests/test_closed_loop.cpp` (each prints a
one-line summary) and `hs_fsw.sil_smoke`.

Four test bounds were loosened when the 15-state filter became the flight estimator. On the
19-state filter two are back at the bounds the stage-1 estimator flew with, the diagonal
divert is back with the guidance fix, and one stays
loosened:

* **Height-estimate error** (noisy run, the largest |estimate − truth| of the base height while
  airborne), back at < 0.03 m (`est_height_err_max_m`; < 0.05 m for the 15-state filter):
  0.021 m, against 0.023 m on the 15-state filter and 0.011 m with the stage-1 estimator. The
  largest error comes 0.2 m above the pad, just before the filter fuses its first altimeter
  sample: below `altimeter.min_range_m` (0.2 m) it has no altimeter, and its height rests on
  the pad alignment and GNSS. Once the altimeter is in range it stays under 0.01 m, and over
  the whole flight its RMS error is lower than the backup's. The bound checks this seed, not
  the filter's spread: over seeds 1 to 10 of the wind run (the noisy run on those seeds gives
  the same) the largest error is 0.008 to 0.034 m, above 0.03 m on seeds 3 and 6, against
  0.010 to 0.040 m on the 15-state filter and 0.010 to 0.016 m with stage 1.
* **Lateral drift in the wind run** (seed 7), back at < 0.3 m (`hover_lateral_max_m`; < 0.4 m
  for the 15-state filter): 0.079 m, against 0.200 m on the 15-state filter and 0.145 m with
  stage 1. Over seeds 1 to 10 the 19-state filter drifts 0.06 to 0.19 m (mean 0.10 m), the
  15-state filter 0.06 to 0.23 m (mean 0.15 m) and stage 1 0.09 to 0.35 m (mean 0.23 m):
  seed 7 was an unlucky seed for the 15-state filter rather than a trend. At that filter's
  largest drift most of it was the horizontal estimate error, which GNSS noise sets for both
  estimators (0.11 of the 0.20 m on seed 7).
* **Gimbal trim** (`ClosedLoop.OffsetTorqueIsTrimmedOut`), stays at > 0.8 m off the pad without
  the trim, against > 1.0 m with stage 1: the 19-state filter lands 0.9996 m off, 0.4 mm short
  of the stage-1 bound (0.97 m on the 15-state filter, 1.06 m with stage 1), and 0.11 m off
  with the trim (**Gimbal trim** under Control).
* **Diagonal divert** (`GuidanceTracking.DiagonalDivertWithThrustAndIspDispersion`) was
  bounded at 0.6 m/s and +20 % propellant on the filter, against 0.5 m/s and +15 % with
  stage 1: the re-plan's arrival-time search flipped to a later arrival for a few cm/s of
  start state, and on the 15-state filter it reached the gate at 0.56 m/s with +19 %. The
  search no longer flips (a solve failing next to the optimum was the cause;
  [guidance.md](guidance.md), "Re-plan sensitivity"), and the bound is 0.5 m/s and +15 %
  again: 0.24 m/s, +13 %.

**Per-cycle execution time** from the stand-in sim (`hs_fsw.sil_smoke`, 3,883 cycles,
measured from SensorFrame decode to ActuatorCommand sent, including the `sendto` call):

| mean | p50 | p99 | p99.9 | max | overruns (10 ms budget) |
|---|---|---|---|---|---|
| 59 µs | ≤ 56 µs | ≤ 101 µs | ≤ 155 µs | 227 µs | 0 |

Of that, the filter step: mean 29.7 µs, p99 ≤ 61 µs, max 177 µs; over the 378 steps that
fused a GNSS fix, mean 56.0 µs, p99 ≤ 82 µs, max 177 µs. Lockstep round trip seen by the
stand-in sim: p50 101.5 µs, p99 175 µs. This is the 19-state filter on an idle host. On the
15-state filter, before the rebase onto the gimbal trim, the same test measured a mean of
44 µs (p99 ≤ 70 µs, max 179 µs) and a filter step mean of 15.0 µs (29.3 µs with a GNSS
fix).

**No heap allocation in the cycle**: `NoAllocation.TenThousandLockstepCyclesAllocateNothing`
replaces the global `operator new` with a counting hook and flies 10,000 lockstep cycles
through the complete executive path: decode, sequence and uplink commands with acks, GNC
(the filter and the backup included), encode, and TelemetryState and TelemetryEvent
downlink. The run covers a full flight plus 60 s on the pad. Result: **0 allocations**
(3,481 engine-on cycles, 5,000 TelemetryState and 113 events sent).
`NoAllocation.OffNominalPathsAllocateNothing` counts another 10,000 cycles through the
off-nominal paths, with **0 allocations**:
- short IMU dropouts, then a permanent IMU loss in hover (IMU_INVALID and NAV_INVALID,
  degraded descent and landing)
- uplink errors: a duplicate re-ack, INVALID_IN_MODE, STALE_SEQUENCE and QUEUE_FULL
- a duplicate and a stale SensorFrame
- a second flight with an operator ABORT, and a receiver jump and an altimeter offset in its
  descent (NAV_INVALID, the gated backup, NAV_RESET)
- a third flight with an engine failure, ENGINE_PRESSURE and a hard impact
- SimShutdown and its acknowledgement

**Stack**: without a heap, the filter's 19 × 19 temporaries (2,888 bytes each) live on the
stack. `StackUse.LandAtFlightCyclesAndFilterSteps` flies a LAND_AT flight (the divert demo,
5,000 cycles) and a fault flight (the hover demo, aborted by the operator, then a receiver
jump for good: NAV_INVALID switches the ABORT onto the backup, and the filter resets 100
times) on a thread whose stack it paints first, then steps the filter alone over the LAND_AT
flight's frames, and reports the deepest use: 33.2 to 33.3 kB per cycle on both flights, in
release and in Debug, 31.3 kB of it the filter's step. The test's budget is 64 KiB; the main
thread's default stack is 8 MiB. With measurement management on,
`StackUse.ManagementOnWithIsolationsAndTheTieBreak` flies the divert demo while unit C of
every kind is isolated as implausible in HOVER and the tie-break then isolates receiver B and
altimeter B (both kinds simplex, `state_at` at every epoch), and lands on the target: 0
allocations in its 5,000 cycles and 35.4 kB of stack (Debug, GCC). The managed filter's 0.5 MB
of fixed state lives inside the heap-allocated `FlightComputer`, not on the stack.

**IMU loss in hover** (`ClosedLoop.ImuLossInHoverLandsUprightInLimits`, test plant, the IMU
lost 2 s into HOVER for good). `IMU_INVALID` and `NAV_INVALID` are raised in the same cycle,
with one abort and one `IMU_DEGRADED` event. The vehicle lands in LANDED in every case:

| Case | Max tilt | Touchdown vertical / lateral | Off pad |
|---|---|---|---|
| Seeds 3, 11, 42 | 0.6 to 0.9° | 0.51 to 0.55 m/s / 0.08 to 0.11 m/s | 0.1 to 0.3 m |
| Plant inertia +25%, or −20% with a 3× slower gimbal | 0.6 to 0.8° | 0.51 to 0.53 m/s / 0.03 to 0.12 m/s | 0.2 m |
| 3.6 m/s wind | 0.5° | 0.54 m/s / 0.06 m/s | 0.1 m |
| Unmodelled 60 N·m torque (a 5 mm CoM offset) | 0.6° | 0.53 m/s / 0.11 m/s | 0.1 m |

Before this fix the vehicle tumbled (153° at a 17 m/s impact) and fsw reported LANDED. The
table is with the held gimbal trim and the IMU-free model seeded from it (below), on the
19-state filter. The torque row was 3.8°, 0.22 m/s and 3.3 m before the seed: the trim held
the torque, but the IMU-free model did not know it (on the stage-1 estimator, `main` before
the filter, 3.8°, 0.32 m/s and 3.2 m with the trim and 3.5°, 0.36 m/s and 3.6 m without it).

**IMU loss with a lateral CoM offset.** The backup estimator's IMU-free model (Source
selection) predicts the body rate from the engine's measured thrust and gimbal angle, and
corrects a constant angular-acceleration bias (unknown torques) with a 3 s observer from the
GNSS-derived acceleration. That bias used to restart at zero at the outage, so a CoM offset
the trim had been holding looked like unbalanced torque until the observer re-learned it,
and the vehicle drifted off and landed hard. Now the flight computer passes the attitude
controller's learned angle bias β̂ = −trim to the backup every cycle
(`CascadedEstimator::set_gimbal_bias`), and at the start of an outage the bias starts from
the torque it stands for, r_z T β̂ / I, computed with the model's own torque function at the
measured gimbal angle and thrust. The study (`ClosedLoop.DISABLED_ImuLossCoMOffsetStudy` and
`LandAt.DISABLED_ImuLossCoMOffsetStudy`, test plant, 19-state filter, the offset along body
x, seeds 1–3, the IMU lost for good) before and after the seed (before: the same build with the
seed disabled); landed means LANDED without
HARD_IMPACT, the speeds are the truth at touchdown and the distance is from the pad centre:

| IMU lost | Offset | Landed before → after | Touchdown down / lateral, before | After | Off the pad, before | After |
|---|---|---|---|---|---|---|
| 2 s into HOVER | 0 mm | 3/3 → 3/3 | 0.51–0.53 / 0.05–0.14 m/s | 0.51–0.53 / 0.05–0.14 m/s | 0.17–0.22 m | 0.18–0.22 m |
| | 5 mm | 3/3 → 3/3 | 0.51–0.53 / 0.06–0.31 m/s | 0.51–0.53 / 0.03–0.13 m/s | 2.82–3.05 m | 0.09–0.41 m |
| | 10 mm | 0/3 → 3/3 | 0.52–0.54 / 3.01–3.57 m/s | 0.51–0.53 / 0.02–0.12 m/s | 17.4–20.9 m | 0.23–0.64 m |
| | 15 mm | 0/3 → 3/3 | 0.42–0.49 / 11.1–13.0 m/s | 0.51–0.53 / 0.03–0.12 m/s | 49–56 m | 0.42–0.88 m |
| | 20 mm | 0/3 → 3/3 | 1.0–2.9 / 23–27 m/s, tilted 32–57° | 0.51–0.53 / 0.03–0.11 m/s | 55–56 m | 0.60–1.13 m |
| 3 s into DESCENT | 0 mm | 3/3 → 3/3 | 0.50–0.53 / 0.06–0.15 m/s | 0.50–0.53 / 0.06–0.14 m/s | 0.06–0.12 m | 0.05–0.12 m |
| | 5 mm | 2/3 → 3/3 | 0.52–0.55 / 0.19–0.50 m/s | 0.50–0.53 / 0.12–0.19 m/s | 3.08–3.77 m | 0.06–0.17 m |
| | 10 mm | 0/3 → 3/3 | 0.50–0.54 / 3.91–4.76 m/s | 0.50–0.53 / 0.20–0.25 m/s | 15.1–15.5 m | 0.21–0.28 m |
| | 15 mm | 0/3 → 3/3 | 0.42–0.51 / 9.0–9.9 m/s | 0.50–0.53 / 0.26–0.32 m/s | 29.1–29.6 m | 0.36–0.41 m |
| | 20 mm | 0/3 → 3/3 | 0.34–0.39 / 14.5–15.0 m/s | 0.50–0.53 / 0.32–0.39 m/s | 38.0–39.6 m | 0.51–0.56 m |
| LAND_AT to TP-1, wind (2, 1) m/s, 3 s into TERMINAL_DESCENT | 0 mm | 3/3 → 3/3 | 0.52–0.53 / 0.14–0.33 m/s | 0.52–0.53 / 0.15–0.34 m/s | 0.11–0.30 m | 0.11–0.32 m |
| | 5 mm | 0/3 → 3/3 | 0.51–0.53 / 0.80–0.95 m/s | 0.52–0.53 / 0.17–0.35 m/s | 1.46–1.69 m | 0.12–0.37 m |
| | 10 mm | 0/3 → 3/3 | 0.51–0.52 / 1.52–1.69 m/s | 0.52–0.53 / 0.19–0.35 m/s | 2.92–3.17 m | 0.15–0.43 m |
| | 15 mm | 0/3 → 3/3 | 0.52–0.54 / 2.77–2.89 m/s | 0.52–0.53 / 0.22–0.37 m/s | 4.53–4.81 m | 0.20–0.49 m |
| | 20 mm | 0/3 → 3/3 | 0.55–0.58 / 4.10–4.20 m/s | 0.52–0.53 / 0.24–0.39 m/s | 6.06–6.47 m | 0.25–0.55 m |

Every flight before the seed that did not land raised HARD_IMPACT; the 5 mm flights that
landed did so 2.8–3.8 m off the pad. After it, all 45 land, at most 1.13 m off the pad, up to
20 mm (the dispersion's 2σ). While fsw judged the peak horizontal speed over the whole last
metre, rather than at contact (Touchdown assessment), 3 of the 20 mm flights, with the same
true touchdown, were judged hard: the backup's estimate read 0.51–0.60 m/s above the contact,
against at most 0.39 m/s true at touchdown.
`ClosedLoop.ImuLossWithA10mmCoMOffsetLandsOnThePad` flies the 10 mm HOVER and DESCENT rows in
CI.

**Powered-descent guidance** (stage 2, library only so far): fuel-optimal divert plans
within 0.54 % of an offline Clarabel reference, infeasible targets reported with the
constraint they break, and closed-loop diverts on the test plant arriving within 0.32 m and
0.24 m/s (guidance.md). Planning adds at most 12 solver units to a cycle while it computes the
first plan, and 4 (0.71 ms measured) during a re-plan. See
[guidance.md](guidance.md).

**Tests**: 315 CTest cases (GoogleTest, the allocation test binary, `--help` and
`--dry-run` smoke tests, and the UDP SIL smoke test); the two `GuidanceSearchSurvey` grids
and the three studies (`GuidanceTracking.DISABLED_ReplanPerturbationStudy` and the two
`DISABLED_ImuLossCoMOffsetStudy`) are disabled, and the other 310 pass in Debug, RelWithDebInfo and ASan + UBSan builds (locally with
g++ 13.3; CI uses g++ 15). clang-tidy 21.1.8 (the CI version) reports nothing with the
repository's `.clang-tidy`.

## Architecture

```
            UDP :base+0                                         UDP :base+1
 hs-sim ───SensorFrame──▶ ┌──────────────── Executive ────────────────┐ ──ActuatorCommand──▶ hs-sim
                          │ handshake · lockstep · dup/stale/gap ·     │
 hs-ground ──Command────▶ │ shutdown · timeouts · cycle timing         │ ──TelemetryState──▶ hs-ground
            UDP :base+101 │            FlightComputer::step()          │   TelemetryEvent   UDP :base+100
                          │  1 commands   CommandHandler ◀ SequenceCursor
                          │  2 estimate   NavEstimator: NavFilter (EKF, docs/nav.md)
                          │                             + CascadedEstimator (backup)
                          │  3 FDIR       FaultMonitor
                          │  4 modes      FlightModeMachine + TouchdownDetector
                          │  5 guidance   Guidance (reference trajectories)
                          │  6 control    Horizontal → Vertical → Attitude
                          └────────────────────────────────────────────┘
```

| Module | Header | Role |
|---|---|---|
| Executive | `executive.hpp` | Lockstep client of ICD §6: handshake checks, one cycle per new SensorFrame, cached re-send for duplicates, stale and gap handling, 50 Hz TelemetryState, ≤ 8 events per cycle, shutdown ack with run statistics, handshake (exit 3) and lockstep (exit 4, engine-off command and fault event) timeouts. Talks to the world only through `Transport` and `Clock`. |
| Transport | `transport.hpp`, `udp_transport.hpp` | `poll()`-based UDP on 127.0.0.1 with the ICD port offsets. Tests use an in-memory fake. |
| FlightComputer | `flight_computer.hpp` | One GNC cycle with no I/O. It owns every module below, picks the estimate the cycle flies on, and builds the telemetry snapshot. |
| Commands | `command_handler.hpp`, `command_sequence.hpp` | Bounded queue (8, `QUEUE_FULL`). Per-source sequence numbers: a duplicate gets its original ack or nack again, a lower number gets `STALE_SEQUENCE`. Arguments are validated, and every command gets exactly one ack or nack event. The sequence file (ICD §8.3) is validated at init and fed into the same handler, keyed to simulated MET; an entry with `wait_nav_nominal` also waits for the filter to be NOMINAL. |
| Events | `event_queue.hpp` | 32-entry ring that drops the oldest entry and counts the drop. `event_id` is monotonic, so the ground can see gaps. |
| Modes | `flight_mode_machine.hpp` | State machine below. It is pure logic and emits one MODE_CHANGE per transition. |
| Flight estimator | `nav_estimator.hpp` | `NavEstimator`: the navigation filter and the backup on every frame, the source selection, the filter's step timing. |
| Navigation filter | `nav/nav_filter.hpp`, `nav/matrix.hpp` | The 19-state error-state EKF of docs/nav.md (`nav::NavFilter`) and the fixed-size matrix code it is written in. |
| Measurement management | `nav/management.hpp` | `nav::ManagedFilter`: the filter behind the measurement management of the three units of each sensor (docs/nav.md section 12), the port of `tools/nav/mm_ref.py`; with `management.enabled = false`, the filter on unit A. |
| Backup estimator | `estimator.hpp` | `StateEstimator` interface plus the stage-1 `CascadedEstimator`, with innovation gates. |
| Replay | `nav/replay_files.hpp`, `nav/replay_tool.hpp` | Sensor replay log and nav output file formats (docs/nav.md §10) and `hs-fsw-nav-replay`. Not used in flight. |
| Guidance | `guidance.hpp` | Reference height, vertical speed and acceleration per mode, the hold point, and touchdown detection. |
| Powered-descent guidance | `guidance/*.hpp` | Fuel-optimal divert planning (SOCP), re-planning and plan tracking; not yet wired into the flight modes. See [guidance.md](guidance.md). |
| Control | `controllers.hpp` | Horizontal PD, vertical PID with feedforward, attitude PD to gimbal. |
| FDIR | `fault_monitor.hpp` | Persistence-filtered faults and the abort decision. |
| Config | `config.hpp` | Strict loaders for `config/vehicle.toml`, `config/site.toml`, `config/nav.toml` and `fsw/config/fsw.toml`. |

### Real-time rules

* Everything that can allocate or throw happens in `run()` before the loop: TOML parsing,
  the sequence file, sockets, and `make_unique` of the executive and flight computer. After
  that, all state lives in fixed-size members such as `std::array` rings and a 4096-bin
  timing histogram. The cycle has no `std::function`, no containers that grow, no strings,
  and no exceptions; GNC functions are `noexcept`.
* Each cycle is timed from SensorFrame receipt to ActuatorCommand sent. Last, max and
  overrun count go out in every TelemetryState, and a cycle over budget raises
  `LOOP_OVERRUN`. The mean, percentiles and max are printed at exit and reported to the
  sim in `FswShutdownAck`. The filter step is timed on its own, over every step and over
  the steps that fused a GNSS fix (the most expensive ones), and printed at exit.
* Simulated time drives all behaviour (`met_us` from the frame header). Wall time is
  used only for link timeouts and the timing statistics, so a SIL run is deterministic.

## Altitude

"Altitude" (`LAUNCH target_altitude_m`, `TelemetryState.target_altitude_m`) is the
**height of the base centre (landing-gear plane) above the pad**. It reads 0 when the
vehicle sits on the pad:

    h = p_com.z + (R_body→world · [0, 0, −com_height_above_base_m]).z

Position and velocity in telemetry stay CoM quantities (ICD). Guidance, the vertical
controller, touchdown detection and the propellant check all work on `h`
(`FlightComputer::height_m()`); the test plant and the stand-in sim score with the same
formula.

## Flight modes

```
BOOT ─init─▶ IDLE ─ARM─▶ ARMED ─LAUNCH─▶ ASCENT ─captured─▶ HOVER ─timer─▶ DESCENT ─touchdown─▶ LANDED ─5 s─▶ IDLE
              ▲    ◀DISARM─                 │  └──propellant low──────────────▶│                    ▲
              │                             └──── ABORT (command or fault) ────┴──▶ ABORT ─touchdown─┘
```

IDLE is the safe state ("SAFE"): engine off, disarmed.

| Transition | Guard |
|---|---|
| BOOT → IDLE | first cycle (initialization complete); also emits INFO `BOOT_COMPLETE` |
| IDLE → ARMED | `ARM` |
| ARMED → IDLE | `DISARM` |
| ARMED → ASCENT | `LAUNCH(target 1–50 m, hover 0–60 s)` |
| ASCENT → HOVER | \|h − target\| < 0.3 m and \|v_z\| < 0.3 m/s |
| HOVER → DESCENT | hover duration elapsed |
| ASCENT/HOVER → DESCENT | `PROPELLANT_LOW`: remaining propellant < reserve + hover flow × (h / descent speed + 6 s) |
| ASCENT/HOVER/DESCENT → ABORT | `ABORT` command, or an abort-class fault (IMU_INVALID, GNSS_LOST, ENGINE_PRESSURE, ATTITUDE_LIMIT, NAV_INVALID) |
| DESCENT/ABORT → LANDED | touchdown confirmed (see Touchdown on the legs) on one debounced closed leg switch with h < 0.15 m and \|v_z\| < 0.25 m/s for 5 cycles, or on two with a stalled descent (h < 1.5 m, \|v_z\| < 0.25 m/s, the height reference more than 0.5 m below h and the thrust below 0.94 of the weight, for 1 s; see Touchdown assessment), and the touchdown was inside the vehicle limits (see Touchdown assessment). The engine is cut in the same cycle (INFO `TOUCHDOWN`, `ENGINE_CUTOFF`) |
| DESCENT → ABORT | out-of-limits impact (INFO `HARD_IMPACT`); the engine is cut and the vehicle stays in ABORT |
| LANDED → IDLE | 5 s after touchdown with the engine off (a timer: fsw does not check that the vehicle has settled) |

Every command not listed for the current mode is nacked with `INVALID_IN_MODE` and changes
nothing (BOOT accepts only NOOP). `NOOP` is acked in every mode. Arguments are checked
before the mode: an out-of-range LAUNCH gets `BAD_ARGUMENT`. All 35 (mode, opcode) pairs
are covered by `ModeMachineTest.CommandMatrix`.

ABORT is a controlled descent: it starts bumplessly from the measured height and vertical
speed, holds the horizontal position where the vehicle is, and descends at up to 3 m/s
(DESCENT: 2 m/s). It slows to 0.5 m/s for the last metre and lands like a normal descent.
When the fallback descent of ICD §9.1 starts in an ABORT already flying the filter, the
profile restarts the same way from the backup's estimate. The fallback lasts until
touchdown, so this happens at most once per ABORT.

**The arrest (ICD §9).** DESCENT and ABORT entered from a moving state (estimated horizontal
speed over 0.5 m/s at entry or at the fallback restart: an abort in DIVERT, a divert
abandoned, PROPELLANT_LOW while moving) first stop the vehicle (`AbortArrest`): a velocity
null, −1/s × v_h limited to 2.5 m/s², flown with a 16° tilt limit instead of the hover
hold's 8.6°, while the descent is held to 1 m/s reached at 2 m/s² and the hold point follows
the vehicle. It ends below 0.2 m/s or after 10 s, and the vehicle descends at the hold point
where it ended. With the IMU lost (no measured attitude), or ENGINE_PRESSURE or
ATTITUDE_LIMIT active (an engine or an attitude that cannot be trusted with more), the
arrest is *limited* to what the stage-1 ABORT asked: the hover hold's 8.6° tilt and
g0·tan 8.6° ≈ 1.5 m/s² laterally, and the descent reference changed at 1 m/s². It stays
limited until it ends. On DESCENT → ABORT the arrest is decided again: over 0.5 m/s it
restarts; between 0.2 and 0.5 m/s a running arrest goes on with its start time kept.
Before it, ABORT held the position where the abort began: a vehicle moving at divert speed
overshot that point by up to 27 m on the slow position loop and touched down on the swing
back at up to 2.3 m/s lateral, and a DIVERT abandoned flew back to where it gave up. From
the largest divert speed, 7.6 m/s, the arrest stops the vehicle in 3.4 s, losing 3.2 m of
height, at a 14.2° peak tilt and with 58 kg of propellant used to touchdown
(`ClosedLoop.ArrestFromTheLargestDivertSpeedStaysInLimits`); sinking 5.1 m/s at entry, as
from a divert, it loses 7.6 m (`…WhileSinkingStaysInLimits`). Limited, after
ENGINE_PRESSURE or ATTITUDE_LIMIT at 7.6 m/s, it takes 4.6 to 5.1 s and 4.1 to 4.3 m at an
8.6 to 8.7° peak (`ArrestAfterEnginePressureKeepsToTheHoverLimits`,
`ArrestAfterAttitudeLimitKeepsToTheHoverLimits`). A hover that ends on its
timer is at rest and is not arrested, so nominal flights are unchanged. Parameters: the
`[abort]` table (Configuration); guidance details in
[guidance.md](guidance.md#the-arrest).

INFO event codes (`TelemetryEvent.code`) are the generated `msgs::InfoCode` enum, defined in
`interface/messages.toml` and listed with their `value` in [docs/icd.md](../icd.md) §7.1:
1 BOOT_COMPLETE, 2 LOCKSTEP_GAP, 3 TOUCHDOWN, 4 ENGINE_CUTOFF, 5 STALE_SENSOR_FRAME (reserved,
not sent), 6 HOVER_START, 7 PROPELLANT_DESCENT, 8 HARD_IMPACT (critical), 9 IMU_DEGRADED
(critical), 10 DIVERT_ABANDONED (value: reason code, ICD §7.1), 11 NAV_RESET (rate-limited, see
FDIR), and 12-15 IMPACT_SINK_RATE, IMPACT_HORIZONTAL_SPEED, IMPACT_TILT, IMPACT_TIP_OVER
(critical, after HARD_IMPACT: which check tripped).

### Stage 2: LAND_AT

Protocol 3 adds `LAND_AT`, the `DIVERT` and `TERMINAL_DESCENT` modes and the navigation and
guidance telemetry (ICD §7–§9). fsw flies `LAND_AT` with the powered-descent guidance of
[guidance.md](guidance.md) (design, verification and the measured numbers):

* **Commands** (ICD §7.1 order): after the mode check, `LAUNCH` and `LAND_AT` are refused
  `FAULT_ACTIVE` while a flight-blocking fault is active: the abort set (NAV_INVALID among
  them) and PROPELLANT_LOW (`kCommandBlockingFaultMask`; value: the whole fault mask). Warnings
  such as LOOP_OVERRUN after one slow cycle do not block. `LAUNCH` then needs
  `nav_status` NOMINAL and the position estimate within a pad's landing zone plus
  `[divert] launch_pad_margin_m` (1 m) of its centre (`NAV_NOT_READY`, value: distance to the
  nearest pad). `LAND_AT` needs a pad of `config/site.toml` (`UNKNOWN_PAD`), NOMINAL nav, and
  a target that passes guidance's acceptance checks, a start inside the glide-slope cone over
  the gate included (`TARGET_UNREACHABLE`, value: the reason bits). An accepted `LAND_AT` ends the climb or hover and its timer and enters DIVERT. A
  `Command` with an undefined opcode is nacked `UNKNOWN_OPCODE` by the executive.
* **DIVERT** holds the hover where `LAND_AT` was accepted until the first plan is ready
  (0.25 s: the planner thread's handoff, guidance.md), then flies it, re-planning every 2 s,
  to a gate 8 m above the pad.
  → TERMINAL_DESCENT when the vehicle is within 1 m of the gate and slower than 0.5 m/s.
  → DESCENT with `DIVERT_ABANDONED` when the first plan is infeasible (1) or failed (2),
  `nav_status` is DEGRADED (3), the gate is not captured within 10 s of the plan's end
  (4), or in real time the first plan is not ready at its handoff (5, with PLANNER_OVERRUN); with `PROPELLANT_DESCENT` on PROPELLANT_LOW, which in DIVERT compares the propellant
  with reserve + the active plan's propellant left + the terminal descent from the gate. → ABORT on an abort fault or
  `nav_status` INVALID. DESCENT starts from the measured state, so the vehicle stops and
  lands where it is.
  DESCENT and ABORT entered while moving arrest the horizontal velocity first (Flight modes,
  "The arrest"), so the vehicle lands where the arrest ends, not where it gave up.
* **TERMINAL_DESCENT** descends vertically onto the pad with the stage-1 descent profile
  (2 m/s, 0.5 m/s for the last metre) while the tracker, its wind integrator carried over,
  nulls the horizontal error over the pad centre. Touchdown is assessed as in DESCENT
  (HARD_IMPACT kept). PROPELLANT_LOW and nav DEGRADED change nothing there.
* **Telemetry**: `target_pad_id` (kept after landing until the next `LAUNCH`),
  `guidance_status` (NONE while the first plan is computed), `guidance_plan_id`,
  `time_to_go_s`, the predicted touchdown, and `GuidancePlan` at 2 Hz while a plan exists.
* **`nav_status`** is the navigation filter's (Estimation). `FlightComputer::inject_nav_status`
  lets the tests drive the command checks and the DIVERT and TERMINAL_DESCENT rules with any
  status; FDIR (NAV_INVALID) and the choice of estimate keep the filter's own.
* `config/sequences/divert_demo.toml`: ARM at T+1 s, LAUNCH 20 m at T+2 s, LAND_AT TP-1
  (pad 2) at T+16 s, about 3 s into the hover.

| Tests | File |
|---|---|
| `LandAt.*`, `Launch.*`: landings on the target pad (wind, noise, engine dispersions, GNSS bias), each command check and its order, the DIVERT and TERMINAL_DESCENT rules (with the filter's own INVALID in TERMINAL_DESCENT: the fallback descent to touchdown), IMU loss by phase, abandon, telemetry and `GuidancePlan` | `fsw/tests/test_land_at.cpp` |
| `GuidanceTracking.*`: the divert alone, and why each tracker workaround is needed | `fsw/tests/test_guidance_tracking.cpp` |
| `ModeMachineTest.*`: the command matrix with DIVERT and TERMINAL_DESCENT, the DIVERT transitions | `fsw/tests/test_flight_mode_machine.cpp` |
| `ExecutiveTest.UnknownOpcode...`: the UNKNOWN_OPCODE nack | `fsw/tests/test_executive.cpp` |
| `NoAllocation.LandAtFlightAllocatesNothing`: the divert-demo flight through the executive | `fsw/tests/test_no_alloc.cpp` |
| `GuidanceSearch.*`: the time-of-flight search against a brute-force scan, the below-cone refusal, the ceiling; `GuidanceDivert.*`: a re-plan from below the cone; `GuidanceSearchSurvey.*` (disabled): the larger grids behind the docs | `fsw/tests/test_pdg_search.cpp` |
| `FswConfig.DivertCrossChecks`, `FswConfig.ThePlanThrustBandMustFitTheEngine`: the `[divert]` settings against each other and the vehicle | `fsw/tests/test_config.cpp` |

**Limits of stage 2**

* **IMU loss in DIVERT ends off the pad, often in a hard landing.** Without the IMU there
  is no measured attitude: the gimbal holds the trim while samples are missing, and after
  IMU_INVALID the attitude comes only from the actuator-model dead reckoning and the slow
  GNSS-driven observer (Estimation). That is enough to keep a descent from a hover upright
  (`ClosedLoop.ImuLoss*`), not to fly the tilt that would cancel a divert's horizontal
  velocity, so the ABORT descent reaches the ground still moving sideways (the review
  measured 1.0–3.6 m/s lateral at touchdown, limit 0.5 m/s). The arrest (Flight modes) runs
  without the IMU too, but limited to the hover hold's tilt and rates, since the attitude is
  not measured: it brakes the vehicle nearer the loss point, not always below the limit.
  `LandAt.ImuLossMidDivertOutcomes` times the losses from the TERMINAL_DESCENT entry (seed
  3, wind (2, 1) m/s; TERMINAL_DESCENT begins 12.5 s after LAND_AT). Lost 9 and 6 s before
  it, in DIVERT, the vehicle lands hard 12.20 and 4.20 m from TP-1, at 1.02 and 1.10 m/s
  lateral; lost 3 s before it, it lands 0.74 m from TP-1 at 0.04 m/s. Lost 3 and 5 s after
  it, settled over the pad, it lands 0.05 and 0.11 m from the centre. Without the limited
  arrest (main at the planner thread, #29) the DIVERT losses ended 46.66 m from TP-1, hard
  at 1.42 m/s, and 16.72 and 1.87 m off, under the HARD_IMPACT limit at 0.47 and 0.33 m/s:
  the arrest brings each nearer the pad and the -3 s loss onto it, but turns the -6 s loss
  from a soft landing off the pad into a hard one. Before the planner thread (first plan
  0.53 s, re-plans 0.42 s after their state; TERMINAL_DESCENT 12.8 s after LAND_AT) all
  three DIVERT losses were hard landings without the arrest, 47.93, 17.09 and 1.65 m from
  TP-1, and the TERMINAL_DESCENT ones 0.32 and 0.10 m (on the 15-state filter 47.55, 17.29,
  1.77, 0.29 and 0.08 m). Which side of the 0.5 m/s limit a DIVERT loss lands on depends on
  the speed at the loss and on the IMU-free velocity estimate the arrest nulls. From the
  last second of DIVERT to about 2 s into TERMINAL_DESCENT the vehicle is still braking the
  divert: touchdowns there measured up to 0.66 m/s lateral on the 15-state filter, and either
  outcome occurs. A
  redundant IMU (or an attitude source independent of it) is stage-3 work; until then an
  IMU loss mid-divert lands off the pad, often hard.
* **IMU loss with a lateral CoM offset is shown up to 20 mm only.** With the IMU-free model
  seeded from the trim, a loss in HOVER, DESCENT or LAND_AT's TERMINAL_DESCENT lands in all 45
  flights up to 20 mm (seeds 1–3, see "IMU loss with a lateral CoM offset" above), but the
  margin shrinks with the offset: at 20 mm the true lateral touchdown speed reaches 0.39 m/s
  and the landing 1.13 m off the pad, and the backup's lateral speed estimate reads up to
  0.60 m/s above the contact. A thrust misalignment the trim has absorbed is handled the same way, since the seed
  is the trim's angle, not an offset.
* **The arrest nulls the estimate's velocity, not the truth's.** After a GNSS fault the
  arrest flies the gated backup, whose horizontal velocity lagged the truth by 0.3 to
  0.5 m/s while manoeuvring (report 8.2). The arrest can therefore end at an estimated
  0.2 m/s with the true speed near the 0.5 m/s touchdown limit: the backup's lag uses part
  of the lateral margin. A fault whose Doppler follows the position would be nulled into a
  drift. Which source the arrest should fly after which fault is left to #28.
* **A large thrust shortfall is not survivable, arrest or not.** ENGINE_PRESSURE trips at a
  25 % chamber-pressure error. An engine that really delivers 34 % less than commanded
  crashes from a hover at rest (4.8 m/s at contact in the test plant): the stage-1 ABORT
  cannot hold it either. The limited arrest after ENGINE_PRESSURE asks no more than that
  ABORT; it is flown in the tests with the pressure sensor reading low and the engine
  sound (`ClosedLoop.ArrestAfterEnginePressureKeepsToTheHoverLimits`).
* **The arrest is paid from the propellant reserve.** PROPELLANT_LOW in DIVERT compares the
  propellant with reserve + plan left + terminal descent; the arrest and the slower descent
  of the DESCENT that follows are not in it. At 5 m/s that DESCENT used 7.5 kg more than
  the requirement less the reserve, out of the 40 kg reserve
  (`LandAt.PropellantLowAtDivertSpeedIsCoveredByTheReserve`). PROPELLANT_LOW is not
  evaluated in DESCENT or ABORT, so it rising during an arrest changes nothing: the
  vehicle is already landing where it is.
* **The trim is not in telemetry.** The ground cannot yet see the learned β̂; a
  `TelemetryState` field or an info event at HOVER start needs a msggen change (follow-up).
* The guidance limits (latency, below-cone starts, timing measured on a development host)
  are listed in [guidance.md](guidance.md#limits).

fsw is built with `-ffp-contract=off`, which docs/nav.md §8 requires of the filter.

### Touchdown on the legs

The engine is never cut on the height estimate alone (FDIR-11, issue #18; docs/fdir.md
section 3.8). `LegSensors` (`legs.hpp`) debounces the leg switches of the SensorFrame: a
switch counts after 5 consecutive closed cycles (`[legs] debounce_cycles`), and stops counting
at its first open cycle. A **closed leg** is debounced closed, not disqualified, and has read
open since `LAUNCH`. Two kinds of leg never count:

* a switch closed from the pad on;
* a switch that became debounced closed with the estimated base at or above 1 m
  (`stuck_closed_height_m`), until it reads open again. Such a leg is also unavailable, as a
  disqualified one is.

`TouchdownJudge` gives the touchdown that cuts the engine. Every cut needs two independent
pieces of evidence, with the estimated base below 1 m:

* **the estimate route**: the stage-2 confirmation (h < 0.15 m, \|v_z\| < 0.25 m/s for 5
  cycles) and **one** closed leg;
* **the routes that do not trust the estimate**, with two closed legs (`[legs]
  legs_required`):
  * the stalled descent (Stalled-descent touchdown, below);
  * the descent stopped for 5 cycles with the estimate higher. This raises
    `TOUCHDOWN_DISAGREE`.

The estimate route needs only one leg. At first contact the throttle is 0.50-0.52, so the
engine at its 0.4 floor still carries about 77 % of the landing weight, so a vehicle rocked onto one leg by its first contact does not close
a second switch. In the Monte Carlo campaigns, waiting for a second switch made 16 of
2000 flights bounce.

When the estimate says down and no leg is closed for 0.5 s (`touchdown_disagree_s`), fsw
raises `TOUCHDOWN_DISAGREE`, a warning latched until the next `LAUNCH`, and keeps descending
at the terminal sink rate. From then on, the stalled descent may cut on its own, which is how
four switches stuck open still land (`ClosedLoop.SwitchesStuckOpenTouchDownOnTheStalledDescent`).
It also cuts on its own when fewer than two legs remain available. `LEG_CONTACT` (INFO 19)
reports the first closed leg below 1 m, once per flight.

### Touchdown assessment

An out-of-limits impact is never reported as LANDED. fsw cuts the engine, raises INFO
`HARD_IMPACT` and stays in ABORT (DESCENT goes to ABORT). The ICD has no CRASH mode;
ABORT with the engine off is the closest truthful state. `HARD_IMPACT` is followed by one
INFO event per check that tripped (`IMPACT_SINK_RATE`, `IMPACT_HORIZONTAL_SPEED`,
`IMPACT_TILT`, `IMPACT_TIP_OVER`, codes 12-15, each with its value), so the ground sees
which one, in code order. The horizontal speed is judged at **contact** (`ImpactMonitor`):
a cycle below 1 m base height in which the descent is arrested (\|v_z\| < 0.25 m/s) with
the lowest foot below 0.15 m, so a landing on one leg counts. The lowest foot is the lowest
of the four legs of `vehicle.toml` (`leg_count`, on the 1.5 m footprint circle from
`first_leg_azimuth_rad`) rotated by the estimated attitude; while the IMU is invalid the feet
are taken at the base height. Until #20 it was taken on the footprint circle (base height −
1.5 m × sin tilt), up to 7.7 cm below the lowest leg at 10° of tilt; |vz| decides the latch
in every run of the wind sweep, so that never moved it (docs/sil.md,
`ImpactMonitor.LowestFootIsTheLowestOfTheLegs`, `ImpactMonitor.TiltedBetweenTwoLegs…`).
The speed stays frozen while the vehicle is on its feet. The contact is released when the
lowest foot rises more than 0.10 m above 0.15 m or the base leaves the 1 m zone: an
estimate glitch that looked arrested and low for a cycle or two, or a bounce, then does not
hide the real contact (`ClosedLoop.GlitchAtHalfAMetre…`, `ClosedLoop.GlitchThenEngineOut…`,
`ClosedLoop.BounceLikeArrest…`). A released contact's speed is kept, and the judged speed
is the largest over every contact this descent, so a soft re-contact after a hop does not
hide a harder first one either (`ImpactMonitor.AHopDoesNotHideAHarderFirstContact`); a
glitch's brief contact is kept too, which errs toward reporting. No contact is taken
on a cycle on which the estimate source changed (filter to backup or back: NAV_INVALID, a
non-finite filter estimate, the ABORT latch), because the source step is such a glitch
(`ClosedLoop.NoContactIsLatchedOnASourceSwitch`). The closed-loop tests put errors into the
estimate with the test hook `FlightComputer::inject_estimate_error`
(`NavEstimator::inject_error`), which adds them to the selected source's output. Any of
these checks trips it:

* the peak estimated sink rate below 1 m base height this descent (never frozen) exceeds
  `max_touchdown_speed_mps`; it is also checked as soon as the base is below 0.15 m, so a
  fall is caught on impact. That path does not evaluate the other criteria and emits only
  `IMPACT_SINK_RATE`
* the estimated horizontal speed at contact (the largest over the contact cycle and the 5
  cycles before it: in the wind sweep on the filter the descent is arrested 1-4 cycles after
  the first foot touches, docs/sil.md; with several contacts, the largest of them) exceeds
  `max_touchdown_lateral_mps`. A gust that pushes the vehicle over
  the limit higher up but is braked before the feet touch passes, and so does a vehicle
  rocking or pivoting about a planted foot after contact; until this change the maximum
  over the whole last metre was judged, and the wind sweep's nine HARD_IMPACTs at
  25-40 m/s were all of those two kinds (docs/sil.md, wind sweep)
* the estimated tilt at touchdown confirmation exceeds `max_touchdown_tilt_rad` (only
  while the IMU is valid)
* tip-over, independent of the estimator: the raw GNSS antenna height is more than 2.5 m
  below its upright height on the pad for 3 consecutive fixes. That is 4 σ of the averaged
  GNSS vertical noise, and it means the vehicle lies over by more than about 60°. A fix
  counts only while the other sensors agree: the altimeter has no return (it has none beyond
  its 30° incidence limit, so a vehicle lying over has none) and the estimated tilt exceeds
  `max_touchdown_tilt_rad`, or the IMU is lost. One sensor alone never cuts the engine.
  The no-return condition rests on the simulator's 30° incidence cut-off; a real
  rangefinder lying on its side over flat ground could return at about 7 m slant range,
  and then only the tilt (or the IMU loss) would count. With the IMU lost the rule rests on
  the altimeter alone, so the IMU lost, a receiver offset downwards and an altimeter
  dropout together would cut the engine: three faults, accepted for stage 2.
  Before this rule a receiver offset downwards (a jump, a slow drift) cut the engine of an
  upright vehicle in the air: in the stage-3 relay-fault trials, 77 crashes, the engine cut
  0.4 to 14 m above the ground (`ClosedLoop.LowGnssHeightOnAnUprightVehicleIsNoTipOver`).
  With the IMU valid a real tip-over is caught at touchdown confirmation by the tilt check
  (`ClosedLoop.TipOverIsAHardImpact`; the test plant tips 85° about world x and sets the CoM
  height from its height and radius, with no horizontal CoM motion); with the IMU
  lost, by the horizontal speed at contact (`ClosedLoop.TipOverWithoutTheImuIsAHardImpact`),
  which in this plant comes only from the antenna sweeping sideways, so that path is weaker
  evidence than the other two;
  the antenna check is the backstop when every sensor shows a vehicle lying over
  (`ClosedLoop.TipOverOnTheEvidenceOfEverySensorIsAHardImpact`). Before touchdown
  confirmation it emits only `IMPACT_TIP_OVER`. While the legs are in use a fix counts
  only after a leg contact as well (`ClosedLoop.TipOverEvidenceBeforeAnyLegContactIsNoTipOver`,
  `ClosedLoop.TipOverEvidenceAfterALegContactIsAHardImpact`; docs/fdir.md section 3.8);
* after a leg contact, the estimated tilt over `max_touchdown_tilt_rad` for 0.3 s without a
  touchdown, counted while the estimated lowest foot is below 0.15 m or two leg switches are
  closed (only while the IMU is valid); it emits only `IMPACT_TILT`
  (`ClosedLoop.LeaningOnOneLegOnTheGroundIsAHardImpact`; one switch closing in an arrest
  tilted up to 16° in the air is not enough, `ClosedLoop.OneSwitchClosedWhileLeaningInTheAirIsNoCut`);
* a sink rate over `max_touchdown_speed_mps` with two leg switches closed, or one with the
  estimated lowest foot below 0.15 m, as with the base below 0.15 m (`IMPACT_SINK_RATE`
  only).

**Stalled-descent touchdown.** The 5-cycle rule needs the estimated base height below
0.15 m. An estimate biased high (an altimeter offset upwards that the filter accepts, a
receiver offset upwards on the backup) holds the vehicle's estimate above that on the
ground, and the descent never ends: the engine keeps thrusting a vehicle that is down. In
a descending mode fsw therefore also confirms touchdown when, for 1 s
(`touchdown.stall_time_s`), the estimated base height is below 1.5 m
(`stall_height_m`), \|v_z\| < 0.25 m/s, the guidance height reference is more than
0.5 m (`stall_ref_below_m`) below the estimate, and over that window the thrust measured
from the chamber pressure has fallen short of the estimated weight by 0.06 g0 × 1 s of
velocity: the integral of g0 − thrust/mass reaches 0.59 m/s (`stall_thrust_margin` 0.06;
`GroundStallDetector`). The window may run past the 1 s until it does. In TERMINAL_DESCENT the reference is the terminal profile's, which
runs on below the ground; in DESCENT and ABORT the mode's own.

The rule rests on one stated assumption: in the air, stopping a descent takes thrust that
carries the weight. The vertical loop follows the reference down at up to 0.5 m/s, so in
the air the estimate and the reference do not part by 0.5 m with the descent stopped unless
something holds the vehicle up; only the ground, or an engine that cannot throttle below
the weight. The thrust deficit rules out the second: in the air the integrated deficit is
the sink the vehicle gains, and 0.06 g0 × 1 s ≈ 0.59 m/s is more than twice the 0.25 m/s
band, however long the window (fsw refuses a configuration where margin × g0 × stall_time_s is
not over 2 × `speed_mps`). The vehicle file has such an engine: at `throttle_min` 0.4 the
floor's 8 kN exceeds the weight below about 815 kg (15 kg of propellant, past the 40 kg
reserve); without the thrust condition it would stall in the air below 1.5 m and the rule
would cut the engine there (`ClosedLoop.AnEngineThatCannotDescendIsNoTouchdown`, the plant's
throttle floor held over the weight). #30 tested the thrust cycle by cycle against 0.94 of
the weight, and below about 868 kg (68 kg of propellant), where the floor's 8 kN is over
that, the rule never confirmed on the ground: with the switches stuck open on a
PROPELLANT_LOW descent the engine burnt the propellant on the ground. Integrated, the
deficit at the floor gathers in 0.59 / (g0 − 8000/m): 1.7 s with 49 kg of propellant, 2.5 s
with the 40 kg reserve, 3.8 s with 35 kg
(`ClosedLoop.SwitchesStuckOpenOnALowPropellantDescentTouchDown`,
`ClosedLoop.LegsExcludedUnderAnEstimateHighTouchDownOnALightVehicle`). Below about 37 kg at
contact in closed loop (34 kg at the floor from the contact on) the floor's burn brings the
weight down to the floor's thrust (815.8 kg) first and the rule cannot confirm: the engine
burns on until the floor lifts the vehicle, which falls back at flameout, a `HARD_IMPACT`
(`ClosedLoop.SwitchesStuckOpenJustAboveTheF3LimitTouchDown`,
`ClosedLoop.SwitchesStuckOpenBelowTheF3LimitBurnOutAndFall`; docs/fdir.md section 3.8). The deficit trusts the chamber pressure
and the mass estimate: a pressure reading biased low weakens it in the air, the more so the
longer the window (6 % over 1 s, about 1.5 % over 3.8 s), and one biased high turns the rule
off on the ground; either needs a second fault besides the height bias.

The same limits then judge the touchdown. It confirms on the ground
(`ClosedLoop.AHeightEstimateBiasedHighLandsOnTheStalledDescent`,
`LandAt.AHeightBiasedHighInTerminalDescentLandsOnTheStalledDescent`, the sil-faults case
`terminal-altimeter-plus-30cm`, `GroundStallDetector.*`). Hover is not a descending mode, so
the rule is off there. Every `ClosedLoop` and `LandAt` flight, the arrests among them, checks
that LANDED comes only after the plant's contact, and the `ClosedLoop` flights also evaluate
the rule's height and speed conditions on every airborne cycle. In 39 of 45 the vehicle is
never below 1.5 m and slower than 0.25 m/s in the air. In 4 the estimate stays at or below
the reference (gap at most 0.00 m, against the 0.5 m needed). Two reach the gap on purpose:
a height glitch at 0.8 m holds the geometric conditions for at most 0.4 s, short of the 1 s hold
time, and gathers less than the 0.59 m/s deficit
(`ClosedLoop.AShortHeightGlitchBelowTheStallHeightIsNoTouchdown`), and the engine held over the weight reaches a 5.1 m gap and is stopped by the thrust
condition. `ClosedLoop.AbortJustAfterLiftoffLandsOnTheGround` aborts at 1 m in the climb, so
the descent turns below 1.5 m, and lands on the ground. The rule's margin is not logged in
SIL; the nominal SIL flights are byte-identical to those before the rule, and in the 11
sil-faults cases each touchdown is confirmed after the simulator's contact.

The estimates, and the tilt, are those of the source the cycle flies on, after the source
selection (Estimation).

## Estimation

`NavEstimator` (`nav_estimator.hpp`) is what guidance, control, FDIR and telemetry see. It
steps two estimators on every SensorFrame and gives the cycle one of them as its source:

* the **navigation filter** (`nav::NavFilter`), the 19-state error-state EKF of
  [docs/nav.md](../nav.md): the primary;
* the **backup**, the stage-1 `CascadedEstimator`, independent of the filter and taking
  nothing from it.

Both read one sample of each sensor kind. With `nav.toml` `management.enabled = false` (the
shipped setting) that is unit A of the SensorFrame, as in stage 2. With `true`, the
measurement management of docs/nav.md section 12 (`nav::ManagedFilter`) checks the three
units of each kind, isolates a failed one and fuses the rest into one frame, which the
filter and the backup both read (docs/fdir.md FDIR-3): an implausible or isolated unit's
sample reaches neither. The backup takes the fused altimeter sample only on the frame that
fused it, and the legs, chamber pressure and gimbal from the packet.

### Navigation filter

What it does is specified in docs/nav.md; in short:

* **Alignment** on the pad: the specific force of 100 consecutive frames with a usable IMU
  sample (`alignment.frames`, 1 s) is averaged and the attitude levelled from it, with the
  yaw from `nav.toml` and the position from the launch pad of `site.toml`. `nav_status` is
  UNINITIALIZED until the first usable IMU sample, ALIGNING during the average, then
  NOMINAL.
* **Prediction** on every IMU sample: position, velocity, attitude, both IMU bias triads,
  the receiver's position bias (east, north, up) and the altimeter's range bias, with the
  19 × 19 error covariance.
* **Fixed-lag fusion**: the last 7 epochs are buffered (`fusion.lag_frames`), so a GNSS fix
  measured up to 60 ms earlier, and each altimeter sample, is fused at the epoch it was
  measured and the state is propagated forward again. Each update passes a chi-square gate:
  GNSS position (the antenna, through its lever arm, plus the receiver's bias) and velocity,
  the altimeter's slant range plus its bias, and zero-velocity updates of the base centre on
  the ground.
* **Status and recovery** (nav.md §7): DEGRADED after 1 s without an accepted GNSS position.
  INVALID after 5 rejected GNSS positions in a row (the filter resets its position, less the
  estimated receiver bias, and its velocity to that fix), after 20 rejected altimeter samples in a row (the next fix resets),
  or after 10 frames without a usable IMU sample. A reset is confirmed by 3 accepted fixes
  and refused by a rejected fix or altimeter sample, after which the next fix resets again.
* **Sensor biases are states.** The receiver's position bias `b_p` and the altimeter's
  range bias `b_h` are estimated (nav.md §3.4). On the sim's `hover_dispersed` scenario,
  whose dispersion draw includes both biases, and on its 30 s pad hold (the CI job
  `sil-dispersed`, 13 flights), `tools/nav/check_flight.py` passes every flight, with a pooled
  mean NEES of 5.39 (bound [3.5, 9.0]); the drift test, an east drift of 0.02 m/s added to
  every fix, passes too. The 15-state filter, without those states, failed all 10 dispersed
  flights (pooled mean NEES 258): it was confidently wrong by the bias. Two limits remain.
  `b_p` is observed against the launch pad, and only there (nav.md §7.5): the filter cannot
  tell a receiver bias from an error in the pad's surveyed position, and in flight the bias
  estimate only grows uncertain. And a receiver drift that `b_p` can follow is taken into it
  instead of being detected (nav.md §7.4): the 60 s ramp of the fault campaign above.

How it is written (`fsw/src/nav/nav_filter.cpp`): it agrees with the Python reference and
the Rust filter to the bit on every log tried, so it follows nav.md §8 to the letter. All
arithmetic is binary64 with no FMA contraction (`-ffp-contract=off`). The matrix code is its
own (`nav/matrix.hpp`), fixed-size, with every sum starting at 0.0 and running in ascending
index order, divisions as written, and `sym()` building a new matrix. The products with `F`
skip its structural zeros only when the other factor is finite throughout (nav.md §8.1):
next to an infinity or a NaN the skipped term would be NaN, so the product is the full sum
either way (`NavFilter.AStructuralZeroOfFNextToAnInfinityOrANaNIsAdded`). Against the Python
reference those extreme-input runs agree bit for bit except for the sign of NaN elements,
which follows the compiled operand order of a NaN + NaN and is outside nav.md §8.3 (a NaN
never agrees there). The state dimension
and the first index of each block (position, velocity, attitude, accelerometer bias, gyro
bias, GNSS bias, and the altimeter bias, the one block of 1) are constants in one place,
`nav/nav_filter.hpp`. There is no heap after construction (the filter is 15 kB of
fixed-size state) and nothing throws. Each step returns a `nav::Record` (status, fused MET, state, covariance, the 11
counters): the telemetry's navigation fields come from it, and the replay tool writes it to
the nav output file. The step costs 27.9 to 29.7 µs on average in SIL (p99 ≤ 54 to 70 µs),
and about twice that when it fuses a GNSS fix (Measured results).

### Backup estimator

`CascadedEstimator` (stage 1, `estimator.hpp`):

* **Attitude**: gyro integration with the quaternion exponential map, plus a complementary
  correction (τ = 5 s) that rotates the measured specific force toward the expected one.
  The expected specific force is `a_ref − g`, where `a_ref` is the low-passed derivative of
  GNSS velocity. A plain gravity-vector filter assumes zero acceleration and would pull a
  tilted, sideways-accelerating rocket upright. With the reference, the tilt error during a
  1 m/s² lateral acceleration stays under 0.75°; without it, the error is more than 5×
  larger (`EstimatorTest.ConstantHorizontalAccelerationKeepsAttitude`). The correction is
  gated off while the two magnitudes disagree by more than 0.3 m/s². The first frame aligns
  tilt from the accelerometer (static alignment).
* **Without the IMU** (`NavState.imu_outage_cycles > 0`): the estimator dead-reckons on the
  actuator model. The engine is the only large torque, and both its thrust (chamber pressure)
  and its direction (gimbal resolver) are measured. Euler's equations with that torque, using
  the inertia interpolated in mass, give the body rate. The thrust over mass, along the
  gimbal direction, replaces the accelerometer in the Kalman prediction, with 10× the process
  noise. The tilt error against the GNSS-derived acceleration then drives a third-order
  observer (all poles at −1/3 s) that corrects the attitude, the body rate and a constant
  angular-acceleration bias. The bias absorbs unknown torques such as a CoM offset. After an
  outage of more than 25 samples, the IMU correction runs with τ = 0.5 s for 3 s so the
  attitude re-converges.
* **Position and velocity**: one 2-state Kalman filter per world axis, driven by the
  specific force rotated to the world frame plus gravity. GNSS position and velocity are
  applied on each new fix, corrected for the antenna lever arm (including ω × r). The
  altimeter is tilt-compensated (`range · cos θ` minus the mount lever arm) and ignored
  beyond 37° of tilt or when flagged invalid.
* **Innovation gates** (stage 2): unless `IMU_INVALID` is active, each GNSS position fix is
  tested against the backup's own variances, `d² = Σ ν² / (P + R)` over the three axes, and
  not used above `estimator.gnss_gate_chi2` = 50; each altimeter sample is not used above
  `estimator.altimeter_gate_chi2` = 100 (1 degree of freedom). GNSS velocity is not gated.
  The gates stay on through an IMU dropout shorter than the `IMU_INVALID` persistence, which
  the backup coasts through on the actuator model
  (`ClosedLoop.ABadFixInAShortImuDropoutIsGatedByTheBackup`). Once `IMU_INVALID` is active
  they are off: there is nothing to coast on, and the fallback descent without the IMU takes
  GNSS and the altimeter as stage 1 did. The thresholds are loose for nominal flight:
  over the 10 SIL seeds the gates reject nothing (GNSS d² at most 21.3 over 392 fixes per
  flight, altimeter d² at most 16.2 over about 3,920 samples), and in the fault flights the
  (15, 0, 8) m receiver jump reaches d² ≈ 1,100 and the 8 m altimeter offset d² ≈ 155,000.
  In 12 LAND_AT flights to TP-1 on the test plant (on the 15-state filter, seeds 1 to 10 with a (2, 1) m/s wind,
  and two other seeds and winds) they reject nothing either: GNSS d² at most 22.5 and
  altimeter d² at most 19.9 over the whole flight, and the backup's horizontal error during
  DIVERT and TERMINAL_DESCENT is at most 0.43 m (the filter's 0.17 m).
* Known limits: no gyro or accelerometer bias states (the configured instabilities are
  1e-5 rad/s and 1e-4 m/s²; the filter has them). Both estimators take the ground as the
  plane z = 0, and yaw is unobservable to both and uncontrolled (a single gimbal has no
  roll authority).

### Source selection

Each cycle (`FlightComputer::step`, `NavEstimator::select`):

* the filter, when its status is NOMINAL or DEGRADED;
* the backup, when it is not: on the pad before alignment, and while `INVALID` (the
  fallback descent of ICD §9.1, after the `NAV_INVALID` abort);
* the backup for the rest of an ABORT that has flown on it: the fallback descent lasts until
  touchdown even if the filter recovers. A filter that keeps recovering onto a drifting
  receiver would otherwise switch the source back and forth (Measured results);
* the backup when the IMU is lost in flight (`IMU_INVALID`): the fallback descent without
  the IMU, whatever the filter says;
* the backup in the touchdown zone of a descent that is flying on it: below 1 m base height
  fsw does not switch back to the filter. Below the altimeter's 0.2 m minimum range only
  GNSS can refuse a reset of the filter (nav.md §7.4), so a receiver that stays offset gets
  its reset confirmed there; switching to it would put the vehicle on the ground while the
  estimate is metres above it, with the engine running.

When the fallback starts in an ABORT already flying the filter, the ABORT profile restarts
from the backup's estimate (Flight modes); with the hold, at most once per ABORT.
`TelemetryState` carries the source's position, velocity, attitude and rate, and the filter's
status, sigmas, biases and counters (ICD §7, §9.1).

### Limits of the fallback

* A receiver that stays offset: the backup rejects its positions for the rest of the
  flight and holds the horizontal position by dead reckoning on the IMU and GNSS velocity
  (a position offset does not affect velocity). In SIL the vehicle lands 0.03 to 0.15 m from
  where the abort began. The filter keeps resetting to the offset receiver (114 resets in
  that flight) until a reset is confirmed on the ground.
* An altimeter that reads wrong: the backup rejects it and holds height on GNSS (1 m
  vertical σ) and the IMU; touchdown at 0.52 to 0.54 m/s in SIL. The filter stays INVALID
  to the ground, because the altimeter refuses every GNSS reset (nav.md §7.4).
* An offset small enough to pass the backup's gate pulls the backup: about 3.6 m
  horizontally or 7 m vertically with the variances of a hover.
* A receiver that drifts slowly is not caught either: the backup follows the drift while
  each fix stays inside its gate. Ramped to (15, 0, 8) m over 20 s, the offset pulls the
  backup about 1 m before the gate rejects the rest; ramped over 60 s, it is followed to the
  ground (2.8 m of backup error by touchdown in the test plant). As the fallback lasts until
  touchdown, the vehicle follows the backup: after the 20 s ramp it lands 0.42 to 0.70 m
  from where the abort began in SIL. The filter follows such a drift too, into its bias
  estimate `b_p`, until its gate trips (3 INVALID episodes with the 20 s ramp). The 60 s
  ramp may trip it only after touchdown, or not in flight at all, so that flight lands on
  the filter's estimate, 0.79 to 1.02 m from the launch point (docs/nav.md §7.4). On seeds
  1 to 3 it tripped 0.7 to 1.9 s before touchdown, on seed 7 0.16 s after `LANDED`.
* GNSS velocity is not gated, so a velocity fault pulls the backup.
* A finite but absurd IMU sample (a rate of 1e300 rad/s) passes the IMU checks of fsw, the
  filter and the backup alike. The filter's estimate turns NaN and fsw leaves it in that
  cycle (`NAV_INVALID`, docs/icd.md section 9.1), but the backup takes the sample too. Its
  attitude resets to level at yaw 0 (the rotation vector overflows, and `normalized()`
  falls back to the identity), and it passes the rate on as its body rate for that cycle.
  The attitude controller's trim observer integrates that rate, and the gimbal trim sits at
  its clamp (0.05 rad) until touchdown. In the test plant
  (`ClosedLoop.ANonFiniteFilterEstimateIsFlownAsNavInvalid`, seed 42) the vehicle then lands
  5.0 m off the pad with GNSS, and without GNSS touches down at 1.2 m/s lateral, a
  `HARD_IMPACT`. If the frame also brings a GNSS fix, the rate enters the backup's lever-arm
  correction: its velocity and position become absurd, and the vehicle hits the ground at
  19.7 m/s (the same flight, the sample moved onto such a frame). A plausibility check of
  the IMU sample, a range limit in front of all three, is planned for stage 3.
* An IMU loss together with a GNSS or altimeter fault is not covered: once `IMU_INVALID` is
  active the gates are off.

## Control

```
hold point ─▶ Horizontal PD ─▶ a_xy ─┐
                                     ├─▶ thrust direction (g + a_z, a_xy), tilt ≤ 8.6° ─▶ Attitude PD + gimbal trim ─▶ gimbal (δx, δy)
h_ref, v_ref, a_ref ─▶ Vertical PID ─▶ a_z ─▶ thrust = m̂ (g + a_z) / cos θ ─▶ throttle
```

* **Vertical**: PID on altitude. Reference acceleration is fed forward and the mass
  estimate supplies the gravity and mass feedforward. Thrust is divided by cos(tilt). The
  acceleration command is limited to ±5 m/s² and the throttle to [0.4, 1.0]. Anti-windup
  uses conditional integration: the integrator freezes while the acceleration limit or a
  throttle limit is active in the direction of the error, it is clamped to ±2 m/s², and it
  is off while the vehicle is on the pad.
* **Horizontal**: PD to the hold point (the launch point, or the abort point), limited to
  1.5 m/s². This sets the tilt of the thrust direction.
* **Attitude**: PD on the rotation vector from body +z to the desired thrust axis, with
  rate damping. The resulting angular acceleration is multiplied by the inertia
  (interpolated in mass) to get a torque, then turned into gimbal angles via the gimbal
  lever: τx = r_z T δx and τy = r_z T δy, with T estimated from chamber pressure.
  Commands are limited to the gimbal angle limit (7°) and rate limit (20°/s) from
  `vehicle.toml`. A gimbal trim cancels a constant offset torque (below).
* **Gimbal trim** (`AttitudeController`, `[attitude] trim_observer_radps`,
  `trim_limit_rad`). A lateral CoM offset c puts the thrust line beside the CoM: the
  vehicle can only hold its attitude with the gimbal turned by about c / 2.5 m, the angle
  that sends the thrust through the CoM. A PD loop holds that angle only with a steady
  attitude error e = δ / K, where K = I k_p / (|r_z| T) ≈ 0.75 at hover: the body leans
  the wrong way, and the thrust ends up about (1 + 1/K) ≈ 2.3 times the gimbal angle off
  the commanded direction. For the worst SIL seed (c_y = −23 mm) that is 0.021 rad, a
  0.21 m/s² side force, which the position PD (0.25 s⁻²) balances 0.8 m off the hold
  point; the stage-1 descent then lands there.

  The trim has two parts:
  1. **Angle-bias observer**, per gimbal axis. A CoM offset or a thrust misalignment makes
     a torque proportional to the thrust, r_z T β, for a constant equivalent gimbal-angle
     bias β (CoM offset / r_z plus the misalignment). The observer predicts the body rate
     from the gimbal angle commanded last cycle (T from chamber pressure) and corrects with
     the gyro: ω̂' = r_z T (δ + β̂) / I + l₁ (ω − ω̂), β̂' = l₂ I / (r_z T) (ω − ω̂). Its
     error poles are s² + l₁ s + l₂ with l₁ = 2ω_o, l₂ = ω_o², critically damped at
     ω_o = 1 rad/s at every thrust. It settles in about 5 s, inside the first half of the
     hover.
  2. **Trim and aim.** The trim cancels the bias, δ_t = −β̂, at any throttle. It is added
     to the PD's gimbal command. The body is also aimed δ_t away from the desired thrust
     axis (the PD works on e − δ_t). The thrust is the body axis turned by the gimbal, so
     at equilibrium it points along the desired direction, and the body leans by the trim
     angle.

  **Why an angle and not a torque.** The first version estimated a constant torque τ̂ and
  trimmed by −τ̂ / (r_z T) with the current thrust. A 10 mm offset then needed 4.0 mrad but
  swung with the throttle until the observer re-converged: 4.6 mrad in ASCENT and 6.5 mrad
  in DIVERT (review M1). Estimating the angle keeps the same poles and removes the
  throttle dependence. `LandAt.TrimStaysAtTheCoMOffsetAngleThroughTheDivert` flies that
  case: 4.00 mrad at LAND_AT, 3.52–4.15 mrad through DIVERT at 8.0–18.1 kN, and
  3.98–4.17 mrad in TERMINAL_DESCENT at 9.3–11.5 kN. `AttitudeTest.TrimIsAnAngleSteadyAcrossTheThrottleRange`
  steps the thrust from 11 to 16, 8 and 20 kN after learning: the trim stays at 4.000 mrad
  and the thrust error at 0.000 mrad. A pure constant torque, which no hopper effect
  produces, now gives a trim that scales with 1/T until the observer re-converges.

  **Why an observer and not an integrator on the attitude error.** That integrator was
  tried first. In a hover it works, but in DIVERT the attitude loop lags its moving target
  by degrees for seconds. The integrator read that lag as an offset torque, and the
  noise-free LAND_AT flight tipped past 20°. The observer sees only torque that the
  actuator model does not explain, so tracking lag does not enter it.

  **Anti-windup and gating.**
  - The observer runs on the applied (angle- and rate-limited) command, so a saturated
    gimbal does not wind it up.
  - β̂ itself is clamped to `trim_limit_rad` (0.05 rad, 0.41 of the 0.122 rad gimbal
    limit): the clamp is the anti-windup, at any thrust. The largest dispersion,
    30 mm per axis with the axial CoM at its +90 mm bound, needs 30 mm / 2.41 m + 5.2 mrad
    of misalignment ≈ 0.018 rad: 2.8× margin, and 0.072 rad left for the PD.
  - The observer runs only while the trim can be learned: guidance's off-pad test (base
    above 0.2 m, the same test in every mode), the engine on and above `min_thrust_n`, and
    the attitude observable (no IMU_INVALID). Otherwise it holds its estimate, and the trim
    is still applied.
  - The trim is cleared at ASCENT entry (each flight learns its own) and while control is
    inactive (IDLE, ARMED, LANDED, engine off).
  - `ClosedLoop.TrimLearnsOnlyAirborneAndThrusting` checks this wiring at the flight-computer
    level with a CoM offset whose torque also acts on the pad: the trim is 0 in IDLE, ARMED,
    LANDED and on ASCENT entry; it does not move during the 1.5 s on the pad with the engine
    on or the last 0.2 m above the ground; it learns the offset's angle in the hover (2.40,
    4.00 mrad against 2.40, 4.00 needed); a short IMU dropout commands the held trim and
    leaves it unchanged; after IMU_INVALID it is held to the ground.

  **Config bounds** (`load_fsw_config`, `check_fsw_against_vehicle`):
  - `trim_observer_radps` ≤ 2 rad/s and ≤ the attitude crossover / 4. The crossover of the
    normalised PD (k_p + k_d s) / s² is 4.68 rad/s with the shipped gains, so the observer
    may be at most 1.17 rad/s; the shipped 1 rad/s is 4.7× below it. The factor 4 is where
    the observer's phase cost stays at or under the 1.4° measured below; at 2 rad/s (2.3×)
    the reviewer's model loses 4.6°.
  - `trim_limit_rad` ≤ 0.1 rad in the file and ≤ half the vehicle's gimbal limit
    (0.061 rad), so the PD keeps at least half the gimbal.
  - `FswConfig.TheTrimStaysWithinTheGimbalAndBelowTheCrossover` covers both.

  **Stability.** The loop is broken at the gimbal command (the plant and the observer both
  see the broken-loop input). Discrete model: 100 Hz ZOH, one 10 ms cycle of command delay,
  first-order servo (20 ms), the observer fed the previous command
  ([`tools/fsw/attitude_margins.py`](../../tools/fsw/attitude_margins.py)). T and I cancel out of the normalised loop, so
  at a given thrust the angle and the earlier torque observer have the same margins, over the
  whole thrust and mass range.

  | Plant vs fsw's model | PD only: phase / gain margin | With the trim (ω_o = 1 rad/s) | ω_o = 2 rad/s |
  |---|---|---|---|
  | Nominal | 64.7° / 24.1 dB | 65.6° / 24.0 dB | 68.5° / 23.7 dB |
  | Gimbal authority −20 % (inertia +25 %) | 63.1° / 26.1 dB | 62.3° / 25.8 dB | 64.6° / 25.3 dB |
  | Authority +25 % (inertia −20 %) | 65.4° / 22.2 dB | 67.8° / 22.1 dB | 73.4° / 22.0 dB |
  | Inertia −20 %, gimbal 3× slower | 53.4° / 21.1 dB | 56.6° / 21.0 dB | 66.4° / 20.9 dB |
  | Same + one extra cycle of delay | 50.2° / 16.8 dB | 53.7° / 16.9 dB | 64.5° / 17.1 dB |

  The PD-only column matches the reviewer's independent model to 0.1°. With an ideal servo
  the trim changes nothing (69.9° either way); with the servo lag the observer reads the lag
  as a small bias and its correction adds a little phase lead in this model, at a cost of
  up to 0.8° of phase (authority −20 %) and 0.4 dB of gain. The reviewer's model of the
  same loop puts the cost at 0.3° nominal and 1.2–1.4° worst case at ω_o = 1 rad/s, and
  4.6° at 2 rad/s. Taking the worse of the two, the trim costs at most 1.4° of phase at the
  shipped bandwidth, with every case above 48° and 16 dB.

  **Tests** (`AttitudeTest.Trim*`, `AttitudeTest.ResetRestartsTheObserverFromTheGyro`,
  `AttitudeTest.HoldTrimSlewsToTheTrimWithinTheRateLimit`,
  `ClosedLoop.OffsetTorqueIsTrimmedOut`, `ClosedLoop.TrimLearnsOnlyAirborneAndThrusting`,
  `LandAt.TrimStaysAtTheCoMOffsetAngleThroughTheDivert`):
  - a 23 mm offset's torque leaves the thrust 0.023 rad off without the trim and 0 with it;
  - the trim settles without overshoot;
  - an uncancellable torque saturates the gimbal, but the estimate stays at the clamp and
    unwinds once the torque is gone;
  - the trim is frozen with the observer off, kept by `reset()` and cleared by
    `reset_trim()`; `reset()` also restarts the observer's rate estimate from the gyro, so
    the first sample after a dropout does not move the estimate;
  - the trim of a 10 mm offset is 4.0 mrad at 8–20 kN and through a divert;
  - with ω_o = 0 the loop is the plain PD.

  On the test plant, a hover with that torque lands 1.00 m off the pad without the trim and
  0.11 m off with it (0.97 and 0.12 m on the 15-state filter, 1.06 and 0.12 m on the
  stage-1 estimator). Against hs-sim, on the
  stage-1 estimator, `hover_dispersed` seeds 1–20 landed 0.05 / 0.14 / 0.45 m from LP-1
  (min / median / max) with the trim, against 0.11 / 0.57 / 1.12 m without it, and the
  largest airborne tilt rose from 1.61° to 2.13° because the body now leans by the trim
  angle. On the filter with the trim they land 0.01 / 0.21 / 0.80 m from LP-1 (largest
  airborne tilt 1.95°). That distance includes the seed's GNSS bias, which the stage-1
  estimator's hold point cancels and the filter's does not (README "Results"). Corrected
  for the bias, |touchdown + bias|, the filter lands 0.06 / 0.20 / 0.46 m from the pad
  with the trim (seeds 1–10: 0.11 / 0.24 / 0.46 m), against 0.25 / 0.62 / 1.33 m without it
  (seeds 1–10, this branch before the trim).
* **Guidance**: ASCENT holds the reference on the pad for a 0.8 s spool-up while ignition
  completes, then climbs on a trapezoid (2.5 m/s, 1 m/s²). The discrete braking law never
  overshoots the target. DESCENT commands v_z = −clamp(0.5·h, 0.5, 2.0) m/s, rate-limited
  to 1 m/s². Touchdown comes from the estimate (altimeter-dominated at 2 cm σ). The engine
  cuts after 50 ms of confirmed ground contact.
* **Mass**: integrated from thrust estimated from chamber pressure, ṁ = T / (Isp g0). It
  integrates only while the engine is burning: commanded on, past the ignition delay, and
  above 10% chamber pressure. Integrating rectified pressure noise with the engine off would
  drain the estimate on the pad (the review measured 4.9 kg in 10 minutes; now exactly 0,
  `ClosedLoop.TenMinutesOnThePadKeepTheMassEstimate`).
* **IMU dropouts and IMU loss**: while a sample is missing (a dropout below the
  IMU_INVALID persistence), the gimbal goes to the held trim, within the rate limit,
  because steering on a stale attitude and rate is what tumbled the vehicle. The trim is
  the gimbal angle at which the thrust passes through the (learned) CoM and makes no
  torque; with no offset learned it is the centred gimbal. Holding the last command
  instead would keep applying the torque the loop asked for: 0.1 s of a 0.2° command
  leaves 0.003 rad/s of rate. After the dropout the observer restarts its rate estimate
  from the gyro. Once IMU_INVALID is raised (10 consecutive samples), the mission aborts.
  The attitude loop then steers on the backup's IMU-free estimate (see Estimation) with
  the normal gains and limits, plus the held trim, and the vehicle flies the ABORT descent
  and lands. Centring the gimbal for the whole descent is not enough: the 0.2 to 0.3° tilt
  at the moment of loss alone gives about 0.5 m/s of drift in a 12 s descent, and the test
  plant measured up to 2.25 m/s, outside the 0.5 m/s limit.

## FDIR

| Fault | Condition | Response |
|---|---|---|
| IMU_INVALID | `imu_valid` false or non-finite for 10 consecutive samples (`imu_persist_cycles`; see below) | abort if airborne; INFO IMU_DEGRADED; the backup's IMU-free estimate, see Control |
| GNSS_LOST | no new fix for > 1 s | abort if airborne (altimeter keeps the vertical channel) |
| ALTIMETER_INVALID | invalid below 80 m while airborne for 0.5 s | warning |
| ENGINE_PRESSURE | \|p/p_max − modelled throttle\| > 0.25 for 0.5 s, after ignition delay + 5τ | abort |
| ATTITUDE_LIMIT | tilt > 20° while airborne and the IMU is valid | abort |
| LOOP_OVERRUN | previous cycle over 10 ms | warning, clears after 1 s |
| LOCKSTEP_LOST | sim silent for 2 s | engine-off command, fault event, exit 4 |
| PROPELLANT_LOW | see the mode table | early DESCENT (latched) |
| NAV_INVALID | `nav_status` INVALID, raised and cleared in the cycle the status changes (the filter's own detection is the persistence, nav.md §7.4) | abort if airborne; the fallback descent on the backup (ICD §9.1); when it clears, the descent goes on from the filter's estimate, except in the touchdown zone |
| IMU_DISAGREE | management on: two IMUs left, `set_status` DUPLEX_DISAGREE (management's persistence is the raise time); clears 0.5 s after they agree | abort (critical); the fused IMU stays their mean (docs/fdir.md §3.4) |
| GNSS_DISAGREE | management on: two receivers left and the tie-break declines (DUPLEX_DISAGREE); clears after 0.5 s | abort (critical): no GNSS is fused while it lasts |
| ALTIMETER_DISAGREE | as GNSS_DISAGREE, for two altimeters | warning: the filter flies on GNSS and the IMU, the touchdown waits for the legs |
| SENSOR_REDUNDANCY_LOW | management on: a kind down to one usable unit, or to none with one isolated (no usable unit and none isolated is a common loss of samples, which the kind's stage-2 fault covers); the altimeters only on the ground or below 80 m (`altimeter_check_below_m`); value the worst kind's `set_status`; clears 0.5 s after a unit is usable again | warning; refuses `LAUNCH` and `LAND_AT`; for the IMU or GNSS a running `DIVERT` is abandoned (`DIVERT_ABANDONED` reason 6, docs/fdir.md §3.6) |
| NAV_MONITOR | management on: `monitor_flags` not 0 (nav.md §12.8), raised and cleared with the flags | warning; refuses `LAND_AT` only, a divert already running continues |

**Measurement management on** (docs/fdir.md section 3). The flight computer's own checks
(the IMU, GNSS and altimeter conditions above and the GNSS tip-over fixes) read the sample the
backup reads: unit A with management off, as in stage 2, and the fused frame with it on, so
an isolated or implausible unit's sample never raises a fault. Management's events become
INFO events in the cycle they occur: `SENSOR_ISOLATED` (warning), `GNSS_CALIBRATED` (info)
and `NAV_MONITOR_CHANGE` (warning when a flag is set). `SensorHealth` carries the management
record of the last frame field for field. `LAUNCH` is refused `SENSORS_NOT_READY` after
`NAV_NOT_READY` unless every kind is TRIPLEX (value 1) and the GNSS calibration is complete
(value 2); a sequence entry with `wait_nav_nominal` waits for the calibration as long as it
can complete (ICD §8.3).

**NAV_RESET** (INFO, ICD §7.1): sent for the first GNSS reset of an `INVALID` episode, then
for a later reset of the same episode only if the last one was sent at least 1 s earlier.
`nav_resets` in TelemetryState counts every reset. A receiver that stays offset is reset to
on almost every fix (114 resets in the SIL case above); the rate limit keeps that to 12
events. The event's value is how far the reset moved the position estimate. The reset puts
the position at the fix minus the bias estimate `b_p` (nav.md §7.4), so the value includes
`b_p`: 15.85 to 17.70 m for the (15, 0, 8) m jump in SIL.

**IMU persistence: 10 samples (100 ms).** A single bad sample used to abort the mission.
Below the threshold, the estimator coasts and the gimbal is centred, so a short dropout costs
almost nothing. The worst case at full gimbal and hover thrust is α = 2.5 m × 11.8 kN ×
sin 7° / 3708 kg·m² ≈ 1 rad/s². A dead-reckoned attitude is then off by at most ½αt² = 0.3°
after 100 ms; with the gimbal centred, it is off by far less. That is well inside the 20°
attitude limit and the controller's margin. A longer window would leave a genuinely failed
IMU unflagged for longer. `FaultMonitorTest.ImuDropoutsShorterThanThePersistence...` and
`...RaisesAtThePersistenceThreshold...` cover both sides of the threshold.
`ClosedLoop.ShortImuDropoutsDoNotAbortTheMission` flies the whole mission with 1 to 9
sample dropouts every second. The filter's `recovery.max_imu_hold_frames` is also 10, so
`IMU_INVALID` and `NAV_INVALID` are raised in the same cycle (ICD §9.1).

## Configuration

* `config/vehicle.toml` (shared with the sim): read strictly. Every key is required, and
  unknown keys, wrong types and out-of-range values are rejected with the dotted key name.
* `config/site.toml` (shared with the sim and ground): the landing pads, read strictly with
  the checks of ICD §11.2. Its pads are the targets of `LAND_AT` and the positions `LAUNCH`
  accepts; the filter takes its alignment position from the launch pad.
* `config/nav.toml`: the filter's tuning, read strictly with the checks of docs/nav.md §9.2.
* `fsw/config/fsw.toml`: gains, guidance profile, `LAND_AT` guidance (`[divert]`), touchdown
  (with the stalled-descent rule: `stall_height_m`, `stall_ref_below_m`, `stall_time_s`,
  `stall_thrust_margin`) and
  fault thresholds, the arrest (`[abort]`: `arrest_enter_speed_mps`, `arrest_exit_speed_mps`,
  `arrest_timeout_s`, `arrest_gain_per_s`, `arrest_accel_limit_mps2`, `arrest_max_tilt_rad`,
  `arrest_descent_speed_mps`, `arrest_descent_accel_mps2`; the lower-height rule of `DESCENT`
  and `ABORT`: `height_disagree_fixes`, `height_disagree_gate_m`, and `commit_height_m`, its
  bound, docs/fdir.md §4.3-4.4), the backup's gates
  (`[estimator]`) and executive timeouts. It is strict in the same way, and cross-checked:
  the arrest's exit speed below its entry speed, its tilt limit from the hover hold's
  `attitude.max_tilt_cmd_rad` up to below the `ATTITUDE_LIMIT` threshold
  (`faults.max_tilt_rad`), its descent speed from `guidance.touchdown_speed_mps` up to the
  slower of the DESCENT and ABORT speeds, `stall_height_m` above `touchdown.height_m`, and
  `stall_thrust_margin` × g0 × `stall_time_s` over 2 × `touchdown.speed_mps`. The defaults in `config.hpp` mirror this file, and a test keeps the
  two in sync.

## Build, test, run

```sh
scripts/fsw.sh debug | release | asan     # configure, build, ctest
scripts/clang-tidy.sh                     # CI runs it (clang-tidy 21); locally: pip install "clang-tidy==21.*"

# Fly against the real simulator (from the repo root)
hs-fsw --sequence config/sequences/hover_demo.toml &
cargo run --release -p hs-sim -- --pacing afap

# Or without Rust: the stand-in simulator built with the tests
fsw/tests/sil_smoke.sh $B/hs-fsw $B/tests/hs-fsw-fake-sim . 47100 --noise

# Replay a recorded flight through the flight filter (docs/nav.md section 10)
hs-fsw --sequence config/sequences/hover_demo.toml &
cargo run --release -p hs-sim -- --pacing afap --record-sensors out/sensors.hssens
$B/hs-fsw-nav-replay [--vehicle V] [--site S] [--nav N] [--stats stats.json] \
    [--management management.jsonl] out/sensors.hssens out/nav.hsnav

# Sensor faults in hover against the real simulator (a relay between sim and fsw)
python3 fsw/tests/sil_faults.py --fsw $B/hs-fsw --sim target/release/hs-sim \
    --relay $B/tests/hs-fsw-fault-relay --seeds 1-3 --out out/sil-faults
```

`hs-fsw --help` lists the options: `--vehicle`, `--site` (default: `site.toml` next to the
vehicle file), `--nav` (default: `nav.toml` next to the vehicle file), `--config`,
`--sequence`, `--port-base`, `--handshake-timeout`, `--dry-run`, `--version`. Exit codes
follow ICD §6.6. On exit, hs-fsw prints a summary with the final mode, the cycle timing
percentiles and the link counters, then the filter and the backup:

```
  nav filter step mean 15.0 us, p99 <= 35 us, max 143 us, final status NOMINAL, resets 0
  nav filter step with a GNSS update (378 of 3883): mean 29.3 us, p99 <= 49 us, max 58 us
  backup gates rejected GNSS 0 of 388 (max d2 13.9), altimeter 0 of 3630 (max d2 10.8)
```

`hs-fsw-nav-replay` is built from the same filter code as hs-fsw and follows docs/nav.md
§10.3 like the other replay tools. It reads a `.hssens` sensor log and the three
configuration files (`--vehicle`, `--site`, `--nav`, each `config/<name>.toml` by default)
and writes a `.hsnav` nav output file (implementation 1, §10.2). `--stats PATH` also writes
its timing and final state as JSON (with management on, also every management event and the
last management record); `--management PATH` writes every frame's management record as a
JSON line, byte for byte as `replay_ref.py` and `hs-nav-replay` write it (docs/nav.md §12.9;
an empty file with management off). The output and the stats appear together, only when the
replay is complete (the output goes through `<output>.partial`). It refuses a log with a
record §10.1 refuses, and warns if the log was recorded with another `vehicle.toml` or
`site.toml`, has another schema hash, or ends in a truncated record. Exit code 0: written;
1: the log could not be read or the output not written; 2: usage or configuration error.
CI's nav cross-check job runs it next to the Rust and Python tools in both passes, and
requires its management records on the management vector's cases (`cpp+management`,
`--require-management cpp`).

`hs-fsw-fault-relay` (built with the tests) sits between hs-sim and hs-fsw on two port bases
and forwards every packet, changing the GNSS position and the altimeter range of the
SensorFrames from `--after-hover-s` seconds into HOVER for `--duration-s` seconds
(`--gnss-offset X,Y,Z`, `--altimeter-offset M`). It writes the events and the final
telemetry it saw as JSON (`--out`) and can record the frames fsw received (`--record`).
`sil_faults.py` runs the three cases of Measured results with it and writes
`<case>-seed-<n>.hssens` logs of what fsw received, for the replay tools.

### Test map

| Area | Tests |
|---|---|
| Math | `Linalg.*` |
| Config | `VehicleConfig.*`, `FswConfig.*`: shared files load; unknown, missing, mistyped and out-of-range keys are rejected; `FswConfig.AbortAndStallCrossChecks`: the `[abort]` and stall settings against each other, the attitude limits and the descent speeds |
| Commands | `EventQueue.*`, `CommandArguments.*`, `CommandHandler.*` (order, nack, duplicate re-ack, stale, separate source spaces, QUEUE_FULL and retry), `CommandSequence.*` (including `wait_nav_nominal`) |
| Modes | `ModeMachineTest.*`: every transition, abort from every airborne mode by command and by fault, the full command matrix |
| Navigation filter | `NavReference.*` (every frame of the reference vector per nav.md §8.3; two runs bit-identical), `NavAgreement.*` (the §8.3 rules), `NavFilter.*` (configuration, alignment and status, frames that are not newer, IMU hold, late and replaced measurements), `ReplayFiles.*`, `ReplayTool.*`, `hs_fsw_nav_replay.help` |
| Measurement management | `ManagementReference.*` (every case of `reference_vector_mm.json`: every management record identical, the filter's records per nav.md §8.3, FDIR-2, with GCC and with Clang (`scripts/fsw.sh clang`); an ignored frame after events, the innovation monitors' full window, the range limits, the backup's input on every frame of the main case with every receiver and altimeter isolated at its end), `StackUse.ManagementOnWithIsolationsAndTheTieBreak` (0 allocations and the cycle's stack, management on, with isolations and the tie-break), `ManagementOff.*` (management off is the stage-2 filter bit for bit, FDIR-1), `ClosedLoop.ManagementExcludesTheAbsurdGyroSample`, `ClosedLoop.TheBackupReadsTheFusedFrame` (FDIR-3), `NavConfig.AcceptsManagementEnabled` |
| Backup estimator | `AxisKalman.*`, `EstimatorTest.*`: static, gravity correction, gyro integration, constant vertical and horizontal acceleration, noisy, invalid IMU, altimeter gating, innovation gates with and without the IMU |
| Control | `VerticalTest.*` (feedforward, shaped tracking with mass error, anti-windup, limits), `AttitudeTest.*` (recovery, tracking, gimbal limits, sign, gimbal trim: offset torque, settling, windup at the gimbal limit, freeze and reset), `Horizontal.*`, `Guidance.*` (with `Guidance.ArrestHoldsTheVehicleAndSlowsTheDescent`), `AbortArrest.*`, `Touchdown.*`, `GroundStallDetector.*` against small plant models |
| FDIR | `FaultMonitorTest.*` (including NAV_INVALID and the stage-3 faults 11 to 15), `CycleStats.*` (the slowest cycle's MET, mode and planner units), `Readiness.*` (FDIR-9: `SENSORS_NOT_READY` 1 and 2, the calibration isolation, the sequenced `LAUNCH`), `SensorHealthValues.*` (FDIR-6), `Fdir.*` (FDIR-4, FDIR-7 and FDIR-8 at the flight computer: the fault-free managed `LAND_AT`, S5 then `LAND_AT`, one receiver left in `DIVERT` (reason 6), one altimeter left, `IMU_DISAGREE` and `GNSS_DISAGREE` aborts), `LandAt.RefusedOnANavMonitorFlagAndOnLowRedundancy` |
| Powered-descent guidance | `GuidanceSocp.*` (solver), `GuidancePdg.*` (against the Clarabel reference, infeasible and invalid targets, determinism, work bound, timing, 300 random states), `GuidanceSearch.*` and `GuidanceDivert.*` (search against a scan, below-cone rules, ceiling), `GuidanceTracking.*` (closed-loop diverts) |
| Executive | `ExecutiveTest.*`: handshake statuses, duplicate hello, telemetry rate, duplicate, stale and gap frames, uplink ack and nack, CRC drop, shutdown and linger, handshake and lockstep timeouts |
| End to end | `ClosedLoop.*`, listed below. Also `UdpTransport.*`, `App.*`, `hs_fsw.sil_smoke` and `NoAllocation.*` (nominal, off-nominal and guidance) |

The `ClosedLoop.*` flights cover:
- nominal, sensor noise and wind
- operator abort and GNSS loss
- low propellant
- IMU loss in hover (7 cases, including model mismatch and an unmodelled torque)
- a constant offset torque, with and without the gimbal trim
- short IMU dropouts
- sensor faults in hover: a receiver jump for 3 s and for good, an altimeter offset
  (NAV_INVALID, the fallback descent, the NAV_RESET rate limit)
- with measurement management on: a 1e300 rad/s gyro sample in one unit and in all three
  (excluded: no NAV_INVALID, a landing), and a biased gyro unit isolated while another
  unit's samples are NaN (the backup reads only the fused frame)
- an engine failure that must not be reported LANDED
- the arrest from the largest divert speed, 7.6 m/s (tilt, propellant, touchdown), from a
  hover and while sinking; limited to the hover limits after ENGINE_PRESSURE (the pressure
  sensor reading low), ATTITUDE_LIMIT and the IMU loss; restarted with the fallback descent
- tip-over: a plant that really tips 85° after contact, with and without the IMU, the
  antenna check on the evidence of every sensor, and a low GNSS height on an upright
  vehicle that must not cut the engine
- a height estimate biased high, landed by the stalled-descent rule; a short height glitch
  below the stall height and an engine held over the weight, neither of which it confirms;
  an abort just after liftoff
- the tip-over rule's sensor agreement: a low GNSS height with the IMU lost but an
  altimeter return, and with no altimeter return on an upright vehicle
- 10 minutes on the pad, and mass tracking through the burn

Their bounds are about 2× the measured values, with lower bounds on the touchdown speed, so
a regression fails them. Every flight also checks that LANDED comes only after the plant's
contact and that the stalled-descent rule's conditions never hold for its hold time in the
air (`FlightResult::air_stall_max_s`, with the loaded configuration's rule); the `LandAt.*`
flights check the first.

The closed-loop harness (`fsw/tests/support/plant.hpp`) is a 6-DOF rigid body at 1 kHz.
It models the actuators from `vehicle.toml` (ignition delay, throttle lag and clamp,
gimbal servo lag with angle and rate limits), mass depletion, drag with wind, flat-ground
contact, and ICD-conformant sensors with optional seeded noise, a receiver offset and an
altimeter offset. It is a test fixture, not the truth model; `hs-sim` is.
