# hoverslam

[![CI](https://github.com/SungHyunC/hoverslam/actions/workflows/ci.yml/badge.svg)](https://github.com/SungHyunC/hoverslam/actions/workflows/ci.yml)

Propulsive-landing rocket flight software in C++ with a Rust vehicle simulator
and a Rust ground station, tested in software-in-the-loop (SIL) simulation.

A small single-engine "hopper" (800 kg dry, 400 kg propellant, one gimbaled
20 kN engine) lifts off, hovers at a commanded altitude and lands back on the
pad. Nothing about the flight is faked: the flight software sees only sensor
packets, commands only an engine and a gimbal, and runs in lockstep with an
independent 6-DOF physics simulator, while a ground station receives telemetry
and uplinks commands, all over UDP with CCSDS framing.

## Architecture

```mermaid
flowchart LR
    SIM["<b>hs-sim</b> · Rust<br/>6-DOF @ 1 kHz, sensors, actuators<br/>clock master"]
    FSW["<b>hs-fsw</b> · C++20<br/>100 Hz GNC, modes, FDIR<br/>no heap after init"]
    GND["<b>hs-ground</b> · Rust/tokio<br/>record, replay, uplink"]
    WEB["dashboard · TypeScript"]
    SIM -- "SensorFrame 100 Hz" --> FSW
    FSW -- "ActuatorCommand 100 Hz" --> SIM
    FSW -- "TelemetryState 50 Hz + events" --> GND
    GND -- "Command (seq, ack/nack)" --> FSW
    SIM -. "TruthState" .-> GND
    GND -- "WebSocket" --> WEB
```

* **Lockstep SIL**: the simulator is the clock master; it sends a `SensorFrame`
  every 10 physics ticks and waits for fsw's `ActuatorCommand` for that tick,
  so runs are deterministic in both real-time and as-fast-as-possible pacing.
* **One interface definition**: every packet is defined once in
  [`interface/messages.toml`](interface/messages.toml); `tools/msggen`
  generates header-only C++ (no heap, fixed `std::array` buffers) and `no_std`
  Rust codecs, plus golden vectors that both languages must reproduce byte for
  byte. CI fails if generated code drifts.
* **CCSDS Space Packets** with big-endian fields, a time secondary header
  (tick + mission elapsed time) and a CRC-16/CCITT-FALSE trailer.

Details: [docs/architecture.md](docs/architecture.md),
[docs/icd.md](docs/icd.md) (interface control document),
[docs/messages.md](docs/messages.md) (generated field tables),
[docs/nav.md](docs/nav.md) (stage-2 navigation filter specification).

## Stage 1: hover

Stage 1 works end to end: the C++ flight software flies the Rust-simulated hopper to
20 m, hovers for 10 s and lands on the pad, the ground station shows it live, and CI
flies it on every push. Since stage 2 it flies on the navigation filter of
[docs/nav.md](docs/nav.md), with the stage-1 estimator kept as its backup.

**SIL hover, seeds 1 to 10** (`scripts/sil.sh --seeds 1-10 --jobs 4`: `hs-fsw --sequence
config/sequences/hover_demo.toml` against `hs-sim --pacing afap`, wind 2.2 m/s steady
with 1 m/s gusts, full sensor noise; scored from the simulator's truth):

| Metric | min | median | max | Limit |
|---|---|---|---|---|
| Runs passed | | | **10 of 10** | |
| Hover altitude error, after 2 s settling (max) | 0.036 m | 0.041 m | 0.048 m | 0.5 m |
| Hover altitude error, after 2 s settling (RMS) | 0.012 m | 0.014 m | 0.016 m | |
| Hover altitude error, whole HOVER segment (max) | 0.042 m | 0.046 m | 0.052 m | |
| Time in HOVER | 10.00 s | 10.00 s | 10.00 s | 10 s commanded |
| Touchdown vertical speed | 0.508 m/s | 0.511 m/s | 0.515 m/s | 2.0 m/s |
| Touchdown lateral speed | 0.005 m/s | 0.011 m/s | 0.032 m/s | 0.5 m/s |
| Touchdown tilt | 0.02° | 0.07° | 0.13° | 10° |
| Touchdown distance from pad center | 0.03 m | 0.11 m | 0.17 m | 2.0 m |
| Propellant used (of 400 kg) | 154.9 kg | 154.9 kg | 155.0 kg | |
| fsw cycle time, mean | 55 µs | 58 µs | 59 µs | 10 ms cycle |
| fsw cycle time, p99 / p99.9 | 84 / 125 µs | 96 / 152 µs | 107 / 185 µs | |
| fsw cycle time, max | 167 µs | 189 µs | 215 µs | |
| of which the navigation filter step, mean / p99 | 27.9 / 54 µs | 29.3 / 59 µs | 29.7 / 70 µs | |
| fsw overruns, lockstep retransmissions | 0 | 0 | 0 | |

The flight metrics are deterministic per seed: bit-identical between runs, and since #22
bit-identical between the development host and CI's runner (Determinism, below). The rows are fsw on the
19-state navigation filter, flown and timed in one campaign on WSL 2 on the development PC
(AMD Ryzen 7 7800X3D), one run at a time (`--jobs 1`) on an idle host (load average below
1). The cycle times are measured by hs-fsw from SensorFrame receipt to ActuatorCommand
sent, and the percentiles are upper edges of 1 µs histogram bins. They vary from run to
run with host load: on the 15-state filter, with four runs in parallel, the mean was 44 to
53 µs and one such run had a 5.1 ms maximum from WSL scheduling (the fsw budget is 10 ms).
Each 39 s flight takes 0.40 to 0.45 s of wall time in
lockstep, about 90x real time. The per-seed table is in the `sil-hover` job summary and the
`sil-hover-report` artifact of every CI run.

**Stage 2 against stage 1, same seeds.** With the navigation filter flying instead of the
stage-1 estimator, the hover error after settling is at most 0.048 m (stage 1: 0.051 m),
0.052 m over the whole HOVER segment (0.061 m), and the vehicle lands at most 0.17 m from
the pad center (0.38 m). Guidance, control, the simulator, the seeds and the sensor noise
are the same, so the gain comes from the estimate that guidance and control hold. The
filter estimates attitude, position, velocity, the IMU biases and the GNSS and altimeter
biases with one covariance and fuses each GNSS fix at the epoch it was measured; the
stage-1 estimator has no bias states,
corrects its attitude with a fixed gain and applies a fix when it arrives. These runs do
not separate the contributions of those differences. The touchdown speed is set by the
guidance's final 0.5 m/s descent and does not change. Each
cycle costs about 27 µs more: on this machine, one run at a time, stage 1 takes 28 to
32 µs on average (p99 40 to 52 µs), and the filter step takes about 29 µs (about 15 µs on
the 15-state filter: its covariance products grow with the cube of the state count). The
stage-1 estimator still runs every cycle as the filter's backup.

**Dispersed hover, seeds 1 to 20** (`scripts/sil.sh --seeds 1-20 --scenario
sim/scenarios/hover_dispersed.toml`: the same mission in Dryden turbulence with every
per-seed dispersion, including a lateral CoM offset of 10 mm 1σ per axis). The attitude
loop has a gimbal trim (an angle-bias observer, [docs/fsw/README.md](docs/fsw/README.md)
"Gimbal trim"). Before it, a CoM offset left a steady attitude error, so the thrust pointed
about 2.3 times the needed gimbal angle off vertical and the hover drifted off the pad. The
first two columns were flown on the stage-1 estimator (`main` before the navigation
filter), the last two on the navigation filter with the trim, before (15 error states) and
since (19) it estimates the sensor biases:

| Metric (truth) | Stage 1, without trim (`2d43dc9`) | Stage 1, with trim (`3aefc69`) | 15-state filter, with trim | 19-state filter, with trim |
|---|---|---|---|---|
| Runs passed | 20 of 20 | 20 of 20 | 20 of 20 | 20 of 20 |
| Touchdown distance from LP-1, min / median / max | 0.11 / 0.57 / 1.12 m | 0.05 / 0.14 / 0.45 m | 0.01 / 0.21 / 0.80 m | 0.04 / 0.16 / 0.27 m |
| Touchdown vertical speed, max | 0.52 m/s | 0.52 m/s | 0.52 m/s | 0.52 m/s |
| Touchdown lateral speed, max | 0.07 m/s | 0.07 m/s | 0.05 m/s | 0.04 m/s |
| Touchdown tilt, max | 0.66° | 0.54° | 0.54° | 0.55° |
| Largest tilt while airborne, median / max | 0.98 / 1.61° | 1.24 / 2.13° | 1.19 / 1.95° | 1.17 / 1.96° |

The largest airborne tilt is worse, by design: with the trim the engine points the thrust
vertically, so the body leans by the trim angle (CoM offset / 2.5 m lever arm, up to
0.7° for the 3σ 30 mm offset) on top of the gust response. The residual miss is the
thrust misalignment (0.1° 1σ, indistinguishable from a CoM offset to fsw) and wind.
On the 15-state filter the distance from LP-1 also carried the seed's GNSS position bias
(0.3 m 1σ per axis). The hover holds the position the estimate had at LAUNCH. The stage-1
estimator takes its position from the GNSS fixes from the first frame, so that hold point
is offset by the same bias as every later estimate and the bias cancels. The 15-state
filter started from the surveyed pad position and then followed the biased fixes, so it
landed about the bias away from the pad: seed 20, with a 0.79 m bias, landed 0.80 m from
LP-1; corrected for the bias (|touchdown + bias|) it landed 0.06 / 0.20 / 0.46 m from the
pad, against 0.25 / 0.62 / 1.33 m on this branch before the trim (seeds 1 to 10). The
19-state filter estimates the bias against the pad before LAUNCH (docs/nav.md section 7.5)
and takes it off every later fix, so it lands about the error of that estimate away from
the pad: seed 20 lands 0.21 m from LP-1, and at touchdown the bias estimate is off by 0.03
/ 0.09 / 0.24 m horizontally (min / median / max over the 20 seeds, for biases of 0.07 /
0.36 / 0.79 m).
The first five rows are `report.md`; the airborne tilt is the largest `tilt_rad` in each
run's `sim/truth.csv` above 0.3 m altitude. On the nominal hover (seeds 1 to 10, no CoM
offset, on the 15-state filter) the trim changes the flight metrics by at most 0.0015 in their units: at
the precision shown, only seed 6's touchdown lateral speed, from 0.009 to 0.010 m/s (on the
stage-1 estimator none changed). After an IMU loss with a lateral CoM offset, the backup
estimator's IMU-free model starts from the torque of the learned trim: on the test plant a
loss in HOVER, DESCENT or LAND_AT's TERMINAL_DESCENT lands in all 45 flights (offsets 0 to
20 mm, seeds 1-3), against 14 of 45 without the seed, which landed hard from 5 or 10 mm on
(docs/fsw/README.md, "IMU loss with a lateral CoM offset").

## Stage 2: precision landing in wind

The hopper lifts off from LP-1, hovers at 20 m, and on `LAND_AT TP-1` diverts 50 m to a
second pad and lands on it, in Dryden turbulence with every per-seed dispersion (mass,
CoM, thrust bias and misalignment, throttle lag, IMU and altimeter biases, and a GNSS
position bias of 0.3 m 1σ per axis). fsw flies on a 19-state navigation filter
([docs/nav.md](docs/nav.md)) with the stage-1 estimator as its backup, plans the divert
on board ([docs/fsw/guidance.md](docs/fsw/guidance.md)) and judges the touchdown itself.

**Every number and figure in this section comes from one command**,
`scripts/stage2-results.sh --write-bounds --publish --jobs 4` ([docs/sil.md](docs/sil.md),
"Stage-2 results"), with two exceptions labelled where they stand: the sensor-bias
comparison, from #16, the Windows CPU load in Real time, an observation, and the cycle
timing in Real time, re-measured with the planner thread (#29). It ran on
commit 3c1bb7a (main at 13bbe59 with this PR's tools; the PR's later commits change only the
bounds file it wrote and the docs) on the development host (AMD Ryzen 7 7800X3D, 8 cores and
16 threads, WSL 2 on Windows 11, Ubuntu 24.04, g++ 13.3, rustc 1.100), and its timing step
ran once more on an idle host (`--only timing,summary`). It flies 939 SIL flights and runs
the navigation cross-check, the timing runs and fsw's allocation and stack tests. Its full
output, with every command and the seeds of every campaign, is
[docs/stage2-results.md](docs/stage2-results.md).

![A SIL precision landing on the ground-station dashboard: LAND_AT TP-1, the divert and the touchdown, with the navigation panel's estimate and its 1σ](docs/img/stage2/precision_landing.gif)

*`precision_landing` seed 7, recorded live from a real SIL flight and replayed at 4×
(`tools/demo-gif/make_demo_gif.sh --seed 7`). The navigation panel shows the filter's
status and the 1σ of its position, velocity and attitude estimate.*

### Landing accuracy

The bounds campaigns: `precision_landing` seeds 1-100 and the same scenario in a steady
6 m/s headwind and crosswind (W20 6 m/s), seeds 1-50 each. Every flight flies HOVER >
DIVERT > TERMINAL_DESCENT > LANDED, never enters ABORT and raises no fault except
LOOP_OVERRUN (a wall-clock fault that measures the host in as-fast-as-possible SIL; no run
raised it here), and lands inside the regression bounds.

| Scenario | Seeds | Passed the gate | Truth miss median / max | fsw-estimated miss median / max | Touchdown down median / max | Touchdown lateral median / max | Propellant LAND_AT → touchdown, median (range) |
|---|---|---|---|---|---|---|---|
| Nominal (2.2 m/s) | 1-100 | 100/100 | 0.11 / 0.28 m | 0.05 / 0.13 m | 0.51 / 0.53 m/s | 0.03 / 0.08 m/s | 91.5 (90.1-93.2) kg |
| Headwind 6 m/s | 1-50 | 50/50 | 0.09 / 0.30 m | 0.05 / 0.11 m | 0.51 / 0.53 m/s | 0.03 / 0.07 m/s | 91.4 (90.4-93.0) kg |
| Crosswind 6 m/s | 1-50 | 50/50 | 0.10 / 0.29 m | 0.06 / 0.14 m | 0.51 / 0.53 m/s | 0.03 / 0.08 m/s | 91.4 (90.6-92.8) kg |

Truth miss: base centre at touchdown to the TP-1 centre, from the simulator's truth.
fsw-estimated miss: fsw's own estimate of the base centre in its first LANDED telemetry
packet to the TP-1 centre, the miss as fsw believes it; the two differ by the navigation
error at touchdown. Touchdown speeds at first contact (limits 2.0 m/s down, 0.5 m/s
lateral); propellant from the last HOVER sample before DIVERT to touchdown.

**Regression gate.** CI (`sil-precision`) flies 18 of these seeds on every push, and
each run must also stay within bounds on the truth miss, the fsw-estimated miss and the two
touchdown speeds ([`tools/sil/precision_bounds.toml`](tools/sil/precision_bounds.toml)).
The bounds are derived from the 200 runs above by `tools/sil/derive_bounds.py`, with the
margin rule of the first bounds: worst × 1.2 for the fsw-estimated miss and the speeds,
worst + 0.10 m for the truth miss, each rounded up to the next 0.05 and the truth miss
capped at the 1.0 m score. CI and the development host fly every seed bit-identically, so
the margins only have to cover real changes. The same 200 runs, flown again under the
bounds, pass 200 of 200, and their campaigns pass the median bounds below.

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

These bounds come from the worst of 50 or 100 seeds, far above what CI's 10 and 4 seeds
reach, so a systematic error that moves every run a little passes them: with fsw aiming
0.10 m east of TP-1, all 18 CI runs passed. Each CI campaign is therefore also held to a
**median** truth miss and fsw-estimated miss, derived from CI's own seeds flown 16 times
with the sensor noise re-seeded (`hs-sim --sensor-noise-salt` 0-15): the largest
campaign median × 1.2, rounded up to the next 0.01 m.

| Scenario (CI seeds) | Median truth miss: CI / bound | Median fsw-estimated miss: CI / bound |
|---|---|---|
| `precision_landing` (1-10) | 0.097 / 0.17 m | 0.047 / 0.08 m |
| `precision_headwind` (1-3, 6) | 0.126 / 0.25 m | 0.042 / 0.09 m |
| `precision_crosswind` (1-3, 6) | 0.115 / 0.25 m | 0.056 / 0.09 m |

On CI's noise an aim error of 0.05 m fails the median bounds (0.04 m passes), and
0.10 m fails under every noise re-seed tried; re-seeded noise, fsw built at `-O3` and a
1-ULP change to the turbulence all pass ([docs/sil.md](docs/sil.md), "Median bounds",
has the runs).

![Truth tracks of 20 precision landings from above, and the touchdowns on TP-1 with fsw's own estimate of each](docs/img/stage2/tracks.svg)

### One flight, from the inside

`precision_landing` seed 7. The truth comes from the simulator. The estimate is fsw's C++
filter replayed over the sensor stream the flight recorded (`hs-fsw-nav-replay`), which is
bit-identical to the estimate fsw flew on (`tools/sil/plot_flight.py`).

![The divert from above and the altitude against time, by flight mode](docs/img/stage2/divert.svg)

![Navigation error, truth minus estimate, east, north and up, with the filter's ±3σ band, from alignment to touchdown](docs/img/stage2/nav-error.svg)

![The GNSS receiver-bias estimate converging on the launch pad to the bias the simulator drew, with its ±3σ band](docs/img/stage2/gnss-bias.svg)

The filter estimates the receiver's position bias on the pad before LAUNCH, where the pad
prior and zero-velocity updates hold the position (docs/nav.md section 7.5). Guidance puts
the *estimate* on the pad, so the vehicle lands off it by the error of that bias estimate,
not by the bias.

### Navigation

fsw's filter, checked against the simulator's truth on all 200 precision flights by the reference filter ([`tools/nav/check_flight.py`](tools/nav/check_flight.py), docs/nav.md section 11.2, from alignment to touchdown): the horizontal navigation error at touchdown is 0.086 m median and 0.287 m max. The mean NEES over position, velocity and attitude (9 states, expected 9 if the covariance is honest) is 2.85 to 8.95 per flight and 5.70 pooled, and no frame of any flight is above the 99.9 % chi-square bound. RMS position error 0.032 to 0.201 m. All 200 flights pass the flight check's bounds.

**Sensor biases.** The filter has 19 error states: besides position, velocity,
attitude and the IMU biases it estimates the receiver's position bias and the
altimeter's range bias, which the dispersed scenarios draw per seed (1σ 0.3, 0.3,
0.5 m and 0.02 m), with a random walk sized for a receiver that drifts 0.02 m/s
(docs/nav.md sections 2 and 3.4). Against the 15-state filter before it, over 30 seeds each
(#16; these campaigns are #16's, not the command's, since the 15-state filter no longer
exists):

| | 15 states (before) | 19 states |
|---|---|---|
| `hover_dispersed`: runs passing, pooled NEES | 0 of 30, 217 | 30 of 30, 5.17 |
| `hover_dispersed`: touchdown horizontal nav error, median / max | 0.385 / 0.841 m | 0.086 / 0.155 m |
| `precision_landing`: runs passing, pooled NEES | 0 of 30, 229 | 30 of 30, 5.34 |
| `precision_landing`: touchdown horizontal nav error, median / max | 0.363 / 0.920 m | 0.084 / 0.205 m |
| 30 s pad hold: runs going `INVALID` after lift-off | 13 of 30 | 0 of 30 |

**Three implementations, bit-identical.** The filter exists three times: the Python
reference ([`tools/nav`](tools/nav)), a Rust port ([`crates/hs-nav`](crates/hs-nav)) and
fsw's C++ filter, the one that flies ([`fsw/src/nav`](fsw/src/nav)). The cross-check
replays every recorded sensor stream through all three and compares every pair frame by
frame (docs/nav.md sections 8.3 and 10.3). On the 62 SIL flights CI records (hover, dispersed, precision landings and the sensor-fault flights as fsw received them), a synthetic log, the reference vector and a truncated conformance log, 65 logs and 233,097 frames, the three agree bit for bit in all 195 pairwise comparisons (699,291 frame comparisons, largest normalized difference 0 against a limit of 1e-9), and all three refuse the 5 malformed conformance logs. A second pass replays the same logs (without the conformance log) in a
variant configuration ([`tools/nav/testdata/variant`](tools/nav/testdata/variant):
off-axis lever arms, every value distinct, gates that reject some measurements of every
kind), which exercises the terms the repository's configuration leaves at zero: 64 logs,
192 of 192 comparisons bit-identical. Deliberate bugs that the first pass cannot see fail
the second (docs/nav.md section 10.3).

### Real time

The divert planner runs in its own thread, below the 100 Hz loop, created with its stack at
initialisation ([docs/fsw/guidance.md](docs/fsw/guidance.md), "Planner thread and
handoff"). The loop posts a plan request at cycle N and takes the plan at the fixed cycle
N + K: K = 25 (0.25 s) for the first plan after LAND_AT, 10 (0.10 s) for a re-plan. As fast
as possible, the loop waits at N + K, so a flight is bit-identical on every host whatever the
solve time; the 62 CI SIL flights match the development host's byte for byte. In real time
it never waits: a plan not ready at N + K is a planner overrun, `PLANNER_OVERRUN` (fault 10,
a warning). A late first plan ends the divert and the vehicle lands vertically where it is
(`DIVERT_ABANDONED` reason 5); a late re-plan is dropped and the active plan flown on.

The 18 CI precision runs, flown one at a time (`--jobs 1`) on the development host at a WSL
load average of 3.4 to 3.8 (1 min; 16 hardware threads; other work was running, so not
idle): fsw's worst cycle is 0.19 to 1.95 ms (median 0.27 ms) against the 10 ms budget, its
p99 0.10 to 0.17 ms and its mean 60 to 75 µs, and no cycle overruns. The worst cycle is in
DIVERT in 7 of the 18 flights, where the thread's solves share the processor with the loop,
and in ASCENT, TERMINAL_DESCENT, LANDED or HOVER in the others. Flown the same way with the
planner inside the loop (main before #29), the worst cycle was the first-plan cycle after
LAND_AT in all 18, 2.22 to 3.88 ms (median 2.71 ms). On CI's shared runner the median worst
cycle is 3.52 ms, against 6.94 ms before (18 runs each). The cycle is timed from SensorFrame
receipt to ActuatorCommand sent; a cycle that waited for its plan as fast as possible is
counted without that wait. The percentiles are upper edges of 1 µs histogram bins.
fsw allocates nothing after initialisation: the allocation tests count
every `operator new` through whole flights, 0 allocations in 10,000 cycles (hover flight), 0 allocations in 5,000 cycles (LAND_AT), 0 allocations in 10,000 cycles (off-nominal), 0 allocations in 1,256 cycles (guidance). The deepest stack, measured by painting the thread stack, is 33,336 bytes on the LAND_AT flight and 33,352 bytes on the fault flight, against a 64 KiB budget. The planner thread's own stack peaks at 10,376 of its
256 KiB, and it allocates nothing after initialisation either.

### Sensor faults

`sil-faults` puts a relay between hs-sim and hs-fsw that corrupts what fsw receives
([`fsw/tests/sil_faults.py`](fsw/tests/sil_faults.py)): eleven cases, seeds 1 to 3, 33
flights. Seven start 2 s into HOVER of the hover demo; four fly the precision landing and
are named by the phase they hit: two in DIVERT, 9.2 s after HOVER began, at divert speed,
and two in TERMINAL_DESCENT, 14.5 s after. Each must touch down inside the simulator's
limits without HARD_IMPACT.

| Case | Landed (of 3) | What it ends in | Fault raised | Touchdown down / lateral, max | Touchdown from where the fault began |
|---|---|---|---|---|---|
| `receiver-jump-3s` | 3/3, LANDED | filter `INVALID`, ABORT, fallback descent on the backup | NAV_INVALID | 0.52 / 0.03 m/s | 0.06-0.15 m |
| `receiver-jump-permanent` | 3/3, LANDED | filter `INVALID`, ABORT, fallback descent on the backup | NAV_INVALID | 0.52 / 0.03 m/s | 0.09-0.19 m |
| `altimeter-plus-8m` | 3/3, LANDED | filter `INVALID`, ABORT, fallback descent on the backup | NAV_INVALID | 0.54 / 0.03 m/s | 0.05-0.20 m |
| `receiver-ramp-20s` | 3/3, LANDED | caught late: `INVALID`, ABORT, fallback descent | NAV_INVALID | 0.53 / 0.04 m/s | 0.41-0.57 m |
| `receiver-ramp-60s` | 3/3, LANDED | not caught while it matters: absorbed into `b_p`, `INVALID` only near or after touchdown | NAV_INVALID | 0.50 / 0.07 m/s | 0.79-1.02 m |
| `gnss-outage-3s` | 3/3, LANDED | `GNSS_LOST`, ABORT, descent on the filter | GNSS_LOST | 0.52 / 0.03 m/s | 0.10-0.19 m |
| `gnss-outage-8s` | 3/3, LANDED | `GNSS_LOST`, ABORT, descent on the filter | GNSS_LOST | 0.52 / 0.06 m/s | 0.10-0.22 m |
| `divert-gnss-outage-8s` | 3/3, LANDED | `GNSS_LOST` at divert speed, ABORT, the arrest, descent on the filter | GNSS_LOST | 0.51 / 0.08 m/s | 3.58-3.68 m from the abort |
| `divert-receiver-jump-down-permanent` | 3/3, LANDED | receiver (15, 0, −8) m off at divert speed: filter `INVALID`, ABORT, the arrest, fallback descent | NAV_INVALID | 0.52 / 0.07 m/s | 4.33-4.54 m from the abort |
| `terminal-altimeter-plus-8m` | 3/3, LANDED | filter `INVALID` over the pad, ABORT, fallback descent | NAV_INVALID | 0.53 / 0.18 m/s | 0.52-1.04 m from the abort |
| `terminal-altimeter-plus-30cm` | 3/3, LANDED | filter `INVALID` over the pad, ABORT, fallback descent on heights that read high, the stalled-descent touchdown | NAV_INVALID | 0.51 / 0.16 m/s | 0.62-1.21 m from the abort |

A jump or an altimeter offset makes the filter `INVALID`: fsw aborts and flies the fallback
descent on the stage-1 estimator, whose innovation gates keep the bad fixes or samples out
(docs/icd.md section 9.1). A receiver offset ramped in over 60 s is not caught while it
matters: the filter takes the drift into its receiver-bias estimate, so the vehicle lands
where the filter put it, about 1 m from the launch point (docs/nav.md section 7.4). An abort
at divert speed first stops the vehicle (the arrest, docs/icd.md section 9) and lands it
where it stopped. Without it the outage once crashed on the swing back to where the abort
began (1.9 m/s lateral; since the planner thread the vehicle is slower there and lands),
and the low receiver still crashes on main on every seed, on a false tip-over that cuts the
engine in the air. A height estimate that reads high on the ground
is ended by the stalled-descent touchdown (the descent stopped by the ground, below 1.5 m,
with the thrust under the weight): before it, `terminal-altimeter-plus-30cm` ran the engine
on the ground for about a minute and skidded 97-128 m on every seed. The 8 m case lands
with or without the safe-abort fixes; it guards the fallback descent. Details:
[docs/fsw/README.md](docs/fsw/README.md).

### Wind envelope

The same mission in a steady head- or crosswind from 0 to 40 m/s (W20 equal to the mean
wind), 10 seeds per point (`tools/sil/wind_sweep.py`). A run counts as landed if it
passes the CI gate without its regression bounds: on TP-1 within 1.0 m, inside the
touchdown limits, the full mode sequence, no ABORT and no HARD_IMPACT.

![Landings that pass the gate per wind speed, head- and crosswind, with the failure category of the others](docs/img/stage2/sweep-landed.svg)

![Truth miss per wind speed among the landed runs, median and max](docs/img/stage2/sweep-miss.svg)

Up to 30 m/s every run lands in both directions, 10 of 10; the median truth miss grows from 0.09 m calm to 0.46 m (headwind) and 0.61 m (crosswind) at 30 m/s. At 35 m/s 7 of 10 land in each direction, at 40 m/s 2 (headwind) and 4 (crosswind). Every failure is the simulator's verdict, a miss over 1 m or a touchdown over the 0.5 m/s lateral limit: no run enters ABORT, refuses LAND_AT or sends HARD_IMPACT. At 35-40 m/s the vehicle runs out of lateral authority against the wind and the turbulence (σ_u about 6.3 m/s at 20 m in a 35 m/s wind); the tracker's 16° tilt limit is reached. Per-point numbers: [docs/stage2-results.md](docs/stage2-results.md); the failed runs one by one and the touchdown analysis: [docs/sil.md](docs/sil.md), "Wind-envelope sweep".

### Determinism

Each seed is a deterministic flight: the simulator is the clock master and fsw runs in
lockstep with it, so a flight does not depend on host load or on overruns. Since #22 the
simulator and fsw compute every vector norm as the square root of a sum of squares, not
with `hypot`, whose last bit differs between C libraries. Since then CI's runner and the
development host fly every SIL campaign CI ran then (62 flights: hover, dispersed,
precision, faults) to the same bytes: truth logs, sensor logs and summaries, outside the
fields that measure the host, such as cycle times ([docs/sil.md](docs/sil.md),
"Determinism"). So a bound derived on the development host holds on CI to the last bit.

### Limits

What stage 2 does not do yet, all on the stage-3 list:

* **No IMU sample range check.** fsw does not check that an IMU sample is within the
  sensor's range before the filter and the backup estimator use it.
* **No plausibility monitor on the receiver-bias estimate `b_p`.** A receiver offset ramped
  in over 60 s is absorbed into `b_p` instead of being caught (Sensor faults, above).
  The vehicle lands about 1 m from where it should, and the filter goes `INVALID` only
  near or after touchdown.
* **Touchdown judging.** An estimate that read the vehicle stopped near the ground
  confirmed touchdown in the air, a false LANDED (#18). Stage 3 cuts the engine only with a
  closed leg switch to confirm the estimate, or two to confirm a stalled descent (docs/fdir.md
  section 3.8). A tip-over is judged from the GNSS antenna
  only when the altimeter and the IMU agree that the vehicle is lying over and, with the
  legs, after a leg contact (an upright vehicle with a low GNSS height keeps its engine).
* **IMU loss at divert speed still lands hard.** The arrest that stops an abort at divert
  speed flies at the hover hold's tilt without the IMU, so it brakes the vehicle nearer the
  loss point but not always below the lateral limit (docs/fsw/README.md, "Limits of stage
  2").
* **The arrest nulls the estimate's velocity.** After a GNSS fault it flies the backup,
  whose velocity lags the truth by up to 0.5 m/s while manoeuvring, so the arrest can end
  with the true speed near the lateral limit; its propellant comes out of the reserve, not
  the PROPELLANT_LOW requirement (7.5 kg of 40 kg at 5 m/s).
* **The planner's solver rules are tested only through flights.** The step undo, the dual
  acceptance and the failed-solve window rule have no deterministic unit tests of their own
  (#24).
* **No redundancy.** One GNSS receiver and one IMU. A lost or wrong sensor is handled by
  falling back to the stage-1 estimator or to an abort, not by voting.
* **Faults after LAND_AT.** The sensor-fault cases above begin in HOVER. With one random
  relay fault per flight and onsets in every phase, 896 of 1000 precision landings were
  safe (95 % lower bound 87.87 %, the Monte Carlo runner of #26, flown on #29): faults in DIVERT end in an abort that touches down too
  fast sideways, and receiver faults with a vertical component too fast downwards
  ([docs/fdir.md](docs/fdir.md) section 4).
* **The planner thread is not isolated from the loop.** It runs below the loop at
  niceness +1 under Linux's time-sharing scheduler, which only lowers its share of the
  processor: a solve still delays some DIVERT cycles (Real time, above). The handoff cycles
  K were measured on this host and on CI's runner, not on a flight processor, and never with
  three planner threads at once as a triplex computer would run them. In real time an
  overrun is a fault with a defined response, but a replica that overruns would take a
  different branch from its peers.

## Stage 3: fault tolerance (in progress)

The contract is [docs/fdir.md](docs/fdir.md): fail-operational after the first fault,
fail-safe where possible after a second. It covers three units of each sensor with
measurement management in front of both estimators
([docs/nav.md](docs/nav.md) section 12), touchdown switches on the legs, three fsw
replicas voted bit for bit by hs-voter, a safe abort in every phase, and a fault catalogue
flown by a weekly Monte Carlo. The interface (protocol 4) and the configuration are in
place, with the management specification's Python reference. Until the later PRs land,
fsw reads unit A of each sensor and flies the stage-2 software unchanged.

The metrics this section will carry (docs/fdir.md section 7.5):

* the sensor-fault Monte Carlo (3000 flights, one random fault each, onsets in every
  phase): the safe fraction with its Clopper-Pearson 95 % lower bound (target at least
  99 %), split by outcome and by phase;
* the relay-fault campaign against #26's relay baseline of 896 of 1000 (bound 87.87 %,
  flown on #29);
* false isolations in 1000 fault-free flights (target 0);
* the triplex campaign: channel faults isolated, with flights identical to the fault-free
  ones;
* the detection latency of each catalogue case, and the voter's overhead per cycle.

### Monte Carlo SIL

`scripts/montecarlo.sh` flies a seeded campaign of SIL precision landings, each with its
own dispersions (a drawn hs-sim seed) and, in the fault campaign, one sensor fault drawn
from the `sil-faults` relay faults with a random onset, magnitude and duration. Each flight
is classed from the simulator's truth and fsw's events, and the success fraction gets a
one-sided 95 % Clopper-Pearson lower bound ([docs/sil.md](docs/sil.md), "Monte Carlo").
A weekly workflow flies 1000 flights of each campaign and fails below the thresholds set
from the first runs (0.99, and 0.98 for the relay faults since the safe abort of #30), or when any flight's class differs from the committed
baseline. A host stall is never a flight outcome: it is flown again. Flights 1-1000,
development host:

| Campaign | Flights | On target | Degraded | Crash | Timeout | Tool failures | Success | 95 % lower bound |
|---|---:|---:|---:|---:|---:|---:|---|---:|
| `precision_nominal`: dispersions, no fault | 1000 | 1000 | 0 | 0 | 0 | 0 | 100.00 % on target | 99.70 % |
| `precision_relay_faults`: one relay fault per flight | 1000 | 139 | 861 | 0 | 0 | 0 | 100.00 % safe landings | 99.70 % |

Without a fault every flight lands on TP-1 inside the regression bounds. With one, all
1000 land safely, most of them degraded (an abort into the fallback descent, off the pad).
Before the safe abort of #30 (on #29) 896 did and 104 touched down hard, 97 of them with
the fault begun in the divert: 27 over the lateral limit after the abort, on the swing back
to where it began, and 77 over the vertical limit, a false tip-over under a GNSS offset
downwards that cut the engine in the air. #30 turned all 104 into safe landings (101
degraded, 3 on target) and lost none; the baseline holds its run. Every flight re-flies alone and bit-identically
with `--flights K`.

## Live demo and tests

**Live, from the dashboard** ([docs/demo.md](docs/demo.md)): `scripts/demo.sh`, then ARM
and LAUNCH 20 m / 10 s in the browser. Same vehicle, same verdict (PASS, hover error
0.048 m max, touchdown 0.51 m/s, 0.07 m from the pad), commands acked in 7.2 ms and
1.8 ms, 0 telemetry lost.

![Ground station dashboard after an operator-commanded SIL flight: climb to 20 m, 10 s hover, descent and landing, with the flight-mode timeline](docs/img/dashboard-sil-flight.jpg)

**Tests** (all run in CI on every push):

| Component | Tests | Command |
|---|---|---|
| Flight software (C++) | 315 CTest cases (5 disabled), in Debug, RelWithDebInfo and ASan + UBSan, plus clang-tidy | `scripts/fsw.sh debug` |
| Simulator | 116 | `cargo test -p hs-sim` |
| Ground station | 82, plus the dashboard's strict TypeScript build and 3 `npm test` cases | `cargo test -p hs-ground` |
| Message codecs and generator | 18 + 6, plus the generated-code drift check | `cargo test -p hs-msgs -p msggen` |
| SIL runner, stage-2 campaign tools and the Monte Carlo runner | 117 | `python3 -m unittest discover -s tools/sil` |
| Navigation filter (Rust) and replay tools | 36, including the reference vector at every frame | `cargo test -p hs-nav -p hs-nav-replay` |
| Navigation reference, measurement management, flight check, replay tools and cross-check (Python) | 77, including 8 that run the cross-check end to end with the release Rust tools (skipped without them), one of them with fsw's `hs-fsw-nav-replay` too (skipped without it) | `python3 -m unittest discover -s tools/nav` |
| Navigation cross-check | Python reference, Rust and fsw's C++ on the 62 SIL flights (10 hover, 13 dispersed, 18 precision landings and the 21 sensor-fault flights as fsw received them), the synthetic log and the reference vector, in the repository's and a variant configuration, plus the conformance logs | `scripts/nav-crosscheck.sh --vector --conformance --impl cpp=PATH out/sil` (PATH: `hs-fsw-nav-replay`; both passes: docs/nav.md section 10.3) |
| End to end | 10 SIL hover flights; 13 dispersed ones with the navigation flight check (10 of `hover_dispersed.toml` and 3 more with a 30 s pad hold); 18 SIL precision landings on TP-1 (10 seeds, and 4 each in a 6 m/s head- and crosswind) held to per-run and median regression bounds and to the mode sequence HOVER > DIVERT > TERMINAL_DESCENT > LANDED with no ABORT and no fault but LOOP_OVERRUN; 33 SIL sensor-fault flights (eleven cases, seeds 1-3, four of them in DIVERT and TERMINAL_DESCENT of the precision landing) that must touch down within the limits without HARD_IMPACT | `scripts/sil.sh --seeds 1-10 --jobs 4`; the `sil-dispersed` job of `.github/workflows/ci.yml`; the `sil-precision` job in [docs/sil.md](docs/sil.md); `scripts/sil-faults.sh --seeds 1-3` |

Component details and their own measured numbers: [docs/fsw/README.md](docs/fsw/README.md),
[sim/README.md](sim/README.md), [ground/README.md](ground/README.md).

## Roadmap

| Stage | Goal | Status |
|---|---|---|
| 0 | Repository, interface contract, code generator, CI | done |
| 1 | Hover demo: arm, launch to a target altitude, hover, descend, land | done |
| 2 | Precision landing on an offset pad with wind: navigation filter with sensor-bias estimation, on-board divert planning, sensor-fault campaign | done |
| 3 | Fault tolerance ([docs/fdir.md](docs/fdir.md)): an IMU sample range check, a plausibility monitor on the receiver-bias estimate, the touchdown fix of #18 (#20 is done: the lowest foot from the four legs), deterministic tests of the planner's solver rules (#24), redundant receivers and IMUs and a triple-redundant fsw with voting, the divert planner out of the 100 Hz loop; Monte Carlo SIL in CI (weekly; the first campaign is above) | contract in place; in progress |
| 4 | (optional) Sensor node on a microcontroller in `no_std` Rust | planned |

## Repository layout

| Path | Contents |
|---|---|
| [`fsw/`](fsw) | Flight software, C++20, CMake, GoogleTest |
| [`sim/`](sim) | Vehicle simulator, Rust (`hs-sim`) |
| [`ground/`](ground) | Ground station, Rust (`hs-ground`), and the web dashboard in `ground/web` |
| [`interface/`](interface) | `messages.toml`, generated golden vectors, the navigation reference vector |
| [`tools/msggen/`](tools/msggen) | C++/Rust code generator |
| [`tools/sil/`](tools/sil) | SIL campaign runner (`hs_sil.py`), Monte Carlo runner (`montecarlo.py`) and its campaigns, precision-landing bounds and their derivation, results table, wind sweep, track and flight plots, the stage-2 results summary (Python standard library); [`tools/demo-gif/`](tools/demo-gif) the dashboard demo GIF ([docs/sil.md](docs/sil.md)) |
| [`tools/nav/`](tools/nav) | Python reference of the navigation filter, its reference vector generator, the flight check and the cross-check driver |
| [`crates/hs-nav/`](crates/hs-nav), [`tools/nav-replay/`](tools/nav-replay) | Rust navigation filter; `hs-nav-replay` and `hs-nav-compare` for the cross-check |
| [`crates/hs-site/`](crates/hs-site), [`crates/hs-sensorlog/`](crates/hs-sensorlog) | Site config reader; sensor replay log and nav output formats |
| [`crates/hs-msgs/`](crates/hs-msgs) | Generated Rust packet codecs |
| [`config/`](config) | `vehicle.toml` (shared by sim and fsw), `site.toml` (landing pads, read by all three), `nav.toml` (navigation filter tuning), command sequences |
| [`scripts/`](scripts) | Build, test, SIL and demo entry points (used by CI too) |
| [`docs/`](docs) | Architecture, ICD, message reference, dev setup, demo |

## Build and test (Linux or WSL)

Prerequisites: g++ ≥ 13, CMake ≥ 3.25, Ninja, Python ≥ 3.10, Rust stable (rustup), Node
24 for the dashboard. Full instructions, including the WSL setup: [docs/dev-setup.md](docs/dev-setup.md).
On Windows, run every command below inside WSL (`wsl -d Ubuntu-24.04`), from the
repository root; Node can be the Windows install.

```sh
scripts/check-all.sh          # msggen drift check, Rust fmt/clippy/test, fsw debug + ASan/UBSan

scripts/msggen.sh             # regenerate code after editing interface/messages.toml
scripts/rust.sh               # cargo fmt --check, clippy -D warnings, cargo test
scripts/fsw.sh debug          # or: release | asan
(cd ground/web && npm ci && npm run build)
```

Build outputs go to `~/.cache/hoverslam/` (override with `HS_BUILD_ROOT`).

## Run

**SIL flights** (what CI runs): build hs-fsw and hs-sim in release, fly each seed in
lockstep as fast as possible, write `out/sil/report.md` and `report.json`, exit 1 if any
run fails.

```sh
scripts/sil.sh --seeds 1-10 --jobs 4                # --no-build to skip the builds
scripts/sil.sh --seeds 42 --out out/sil-42          # one seed; per-run logs in out/sil-42/seed-0042/
```

Two campaigns at once on one machine need different port ranges, for example
`--port-base 43000` for the second (each parallel run uses a slot of 200 ports from the
base). Ctrl-C stops a campaign: running flights are stopped, the rest are skipped, and a
partial report marks them; the exit code is then 130.

Every concurrent run gets its own UDP port slot, and `--sim-arg`/`--fsw-arg` pass options
through to each run (`python3 tools/sil/hs_sil.py --help`).

**Monte Carlo campaigns** (the weekly `montecarlo` workflow): a seeded campaign of flights
with the scenario's dispersions and, optionally, one drawn fault each; rerun the same
command to resume after Ctrl-C ([docs/sil.md](docs/sil.md), "Monte Carlo").

```sh
scripts/montecarlo.sh --campaign tools/sil/campaigns/precision_nominal.toml --jobs 4
scripts/montecarlo.sh --campaign tools/sil/campaigns/precision_relay_faults.toml --flights 17   --out out/montecarlo/refly-17             # one flight again, bit-identical
```

**Stage-2 precision landings** (the `sil-precision` CI job), the regression bounds, the
results table, the wind-envelope sweep, the track and flight plots and the dashboard demo
GIF: [docs/sil.md](docs/sil.md). Every stage-2 number in this README except the two it
labels (the #16 sensor-bias table and the Windows CPU load), from one command (about 21 min
with 4 jobs):

```sh
scripts/stage2-results.sh --write-bounds --publish    # out/stage2/results.md; figures to docs/img/stage2/
```

```sh
scripts/sil.sh --scenario sim/scenarios/precision_landing.toml \
  --sequence config/sequences/precision_landing.toml \
  --bounds tools/sil/precision_bounds.toml --seeds 1-10 --jobs 4 --out out/sil-precision
```

**Live demo** with the dashboard: [docs/demo.md](docs/demo.md).

```sh
scripts/demo.sh               # then open http://localhost:47280/, press ARM, then LAUNCH
scripts/demo.sh --auto        # fly the hover_demo sequence without the operator
```

## Notice

This is an independent project, not affiliated with any launch provider.
