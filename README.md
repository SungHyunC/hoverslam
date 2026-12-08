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

## Results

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

The flight metrics are deterministic per seed: bit-identical between runs on the same
machine and toolchain, and equal to CI's at the precision shown (across machines they
differ by floating-point rounding, about 1e-14 relative). The rows are fsw on the
19-state navigation filter, flown and timed in one campaign on WSL 2 on the development PC
(AMD Ryzen 7 7800X3D), one run at a time (`--jobs 1`) on an idle host (load average below
1). The cycle times are measured by hs-fsw from SensorFrame receipt to ActuatorCommand
sent, and the percentiles are upper edges of 1 µs histogram bins. They vary from run to
run with host load: on the 15-state filter, with four runs in parallel, the mean was 44 to
53 µs and one such run had a 5.1 ms maximum from WSL scheduling (the fsw budget is 10 ms).
With the divert planner in the cycle, the 18 `sil-precision` runs reach a p99 of 0.76 to
0.83 ms and a maximum of 2.3 to 3.8 ms, in the first-plan cycle after LAND_AT, with 0
overruns (docs/fsw/README.md). Each 39 s flight takes 0.40 to 0.45 s of wall time in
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
stage-1 estimator none changed). A known limit,
with and without the trim: after an IMU loss with a lateral CoM offset of 10 mm or more the
vehicle does not land on the test plant, and at 5–7 mm only some flights land
(docs/fsw/README.md, "IMU loss with a lateral CoM offset"). The held trim is never worse
than a centred gimbal there; the fix belongs to the backup estimator, which flies the
descent without the IMU.

**Stage-2 precision landing** (LAUNCH from LP-1, LAND_AT TP-1 50 m away, in turbulence
with every dispersion): `scripts/sil.sh --seeds 1-20 --scenario
sim/scenarios/precision_landing.toml --sequence config/sequences/precision_landing.toml`.
The crosswind campaign is the same scenario with `[wind] steady_mps = [-3.6, 4.8, 0.0]`
(6 m/s across the divert), `gust_sigma_mps = [1.5, 1.5, 0.0]` and `w20_mps = 15.4`,
seeds 1 to 10. Truth miss is the base centre at touchdown to the TP-1 centre (`report.md`);
guidance-relative miss adds the seed's GNSS bias (`summary.json` `dispersions`), the part
guidance controls while the estimate carries the whole bias, as on the stage-1 estimator
and the 15-state filter ([docs/fsw/guidance.md](docs/fsw/guidance.md)). The 19-state filter
estimates the bias (`b_p`), so its rows give |touchdown + bias − `b_p` − pad|, with `b_p` at
the touchdown tick from replaying the recorded sensors through `hs-fsw-nav-replay`, and the
first form in brackets; CI no longer bounds the first form ([docs/sil.md](docs/sil.md)).

| Campaign | Landed on TP-1 | Truth miss median / max | Guidance-relative median / max | Touchdown down / lateral (max) | Propellant LAND_AT → touchdown |
|---|---|---|---|---|---|
| precision_landing, seeds 1–20, 19-state filter, with trim | 20/20 | 0.11 / 0.17 m | 0.08 / 0.25 m (0.42 / 0.76 m) | 0.52 / 0.08 m/s | 90.5–95.1 kg |
| precision_landing, seeds 1–20, 15-state filter, with trim | 20/20 | 0.24 / 0.82 m | 0.11 / 0.19 m | 0.52 / 0.10 m/s | 90.6–95.3 kg |
| precision_landing, seeds 1–20, 15-state filter, without trim | 20/20 | 0.28 / 0.83 m | 0.09 / 0.27 m | 0.52 / 0.11 m/s | 90.5–94.8 kg |
| precision_landing, seeds 1–20, stage 1, without trim | 20/20 | 0.28 / 0.85 m | 0.13 / 0.27 m | 0.53 / 0.21 m/s | 90.5–95.5 kg |
| precision_landing, seeds 1–20, stage 1, with trim | 20/20 | 0.29 / 0.85 m | 0.11 / 0.23 m | 0.53 / 0.17 m/s | 90.6–93.2 kg |
| 6 m/s crosswind, seeds 1–10, 19-state filter, with trim | 10/10 | 0.11 / 0.18 m | 0.11 / 0.25 m (0.44 / 0.73 m) | 0.53 / 0.09 m/s | 90.7–92.6 kg |
| 6 m/s crosswind, seeds 1–10, 15-state filter, with trim | 10/10 | 0.36 / 0.76 m | 0.11 / 0.24 m | 0.53 / 0.12 m/s | 90.6–92.5 kg |
| 6 m/s crosswind, seeds 1–10, stage 1, without trim | 10/10 | 0.33 / 0.85 m | 0.12 / 0.25 m | 0.54 / 0.17 m/s | 90.5–95.4 kg |
| 6 m/s crosswind, seeds 1–10, stage 1, with trim | 10/10 | 0.30 / 0.81 m | 0.15 / 0.23 m | 0.53 / 0.14 m/s | 90.5–93.8 kg |

"19-state filter" rows fly this branch since its rebase onto #16; "15-state filter" rows
fly it before that (without the trim before its rebase onto it); "stage 1" rows are `main`
before the filter (`2d43dc9` without the trim, `3aefc69` with it). On stage 1 and the
15-state filter the truth miss is set by the GNSS bias (0.3 m 1σ per axis), which their
estimates carry whole; the trim changes it within noise (precision truth median +0.01 m on
stage 1, −0.04 m on the 15-state filter). The 19-state filter estimates the bias on the
pad, and its largest truth miss falls from 0.76–0.82 m to 0.17–0.18 m: the miss follows the
error of the bias estimate (at most 0.24 m at touchdown) instead of the bias (up to
0.79 m). The crosswind guidance-relative median rose 0.03 m on
stage 1 (0.12 to 0.15 m) while its maximum fell (0.25 to 0.23 m): within the seed-to-seed
spread of 10 runs.

**Stage-2 navigation filter, on the same 10 flights.** The job also records each
flight's sensor stream and runs the reference navigation filter
([`tools/nav/check_flight.py`](tools/nav/check_flight.py), docs/nav.md section 11.2)
against the simulator's truth from alignment through touchdown: mean NEES (position,
velocity, attitude; 9 states) 2.6 to 5.3 (4.29 over the 10 flights), no frame above the
99.9 % chi-square bound, RMS position error 0.03 to 0.10 m, velocity 0.008 to 0.014 m/s,
tilt 0.25 to 0.41 mrad, the unobservable yaw within 0.054 rad of truth, and over 99.7 % of
the altimeter samples and 99.7 % of the GNSS fixes it could fuse accepted. A run outside
the stated bounds fails CI. Because yaw is unobservable, hs-sim refuses a scenario whose on-pad yaw differs
from `alignment.initial_yaw_rad` in `config/nav.toml` (docs/nav.md section 7.5).
fsw flies the C++ implementation of this filter, which reproduces the reference bit for
bit on these flights, so these are also the errors of the estimate fsw flew on.

**Sensor biases.** The filter has 19 error states: besides position, velocity,
attitude and the IMU biases it estimates the receiver's position bias and the
altimeter's range bias, which `hover_dispersed.toml` draws per seed (1-sigma 0.3, 0.3,
0.5 m and 0.02 m), with a random walk sized for a receiver that drifts 0.02 m/s
(docs/nav.md sections 2 and 3.4). The `sil-dispersed` job flies 10 seeds of that
scenario and 3 that hold 30 s on the pad before `LAUNCH`, checks them the same way, and
checks that the filter follows a receiver drifting 0.02 m/s. Over 30 seeds each:

| | 15 states (before) | 19 states |
|---|---|---|
| `hover_dispersed`: runs passing, pooled NEES | 0 of 30, 217 | 30 of 30, 5.17 |
| `hover_dispersed`: touchdown horizontal nav error, median / max | 0.385 / 0.841 m | 0.086 / 0.155 m |
| `precision_landing`: runs passing, pooled NEES | 0 of 30, 229 | 30 of 30, 5.34 |
| `precision_landing`: touchdown horizontal nav error, median / max | 0.363 / 0.920 m | 0.084 / 0.205 m |
| 30 s pad hold: runs going `INVALID` after lift-off | 13 of 30 | 0 of 30 |

**Sensor faults in hover** ([`fsw/tests/sil_faults.py`](fsw/tests/sil_faults.py), the CI
job `sil-faults`: hs-sim and hs-fsw with a relay between them that corrupts what fsw
receives from 2 s into HOVER, seven cases on seeds 1 to 3). A GNSS receiver jump of
(15, 0, 8) m, for 3 s or for good, or an altimeter that reads 8 m long, makes the filter
`INVALID` within 0.5 s. fsw aborts and flies the fallback descent on the stage-1
estimator, whose innovation gates keep the bad fixes or samples out (docs/icd.md section
9.1). Those 9 flights land upright (LANDED, no HARD_IMPACT) at 0.52 to 0.54 m/s, at most
0.03 m/s lateral, 0.02 to 0.16 m from where the abort began. After the 3 s jump the filter
recovers 2.9 s after it became `INVALID`; the descent stays on the backup to touchdown. A
receiver offset ramped in over 20 s is caught later and lands 0.42 to 0.70 m from the
abort start. Ramped in over 60 s it is not caught while it matters: the filter takes the
drift into its receiver-bias estimate, so the vehicle lands where the filter put it, 0.79
to 1.02 m from the launch point. It may be caught only after touchdown, or not in flight
at all: the filter became `INVALID` 0.7 to 1.9 s before touchdown on seeds 1 to 3, but
only 0.16 s after `LANDED` on seed 7 (docs/nav.md section 7.4; the 15-state filter caught
the ramp 10.8 to 12.7 s after its onset). A GNSS outage of 3 or 8 s aborts on `GNSS_LOST`
and lands on the filter. All 21 flights end LANDED within the touchdown limits. Details:
[docs/fsw/README.md](docs/fsw/README.md).

**Rust and C++ navigation filters, cross-checked on the same flights.** The `nav
cross-check` job replays each recorded sensor stream, and the reference vector's, with the
reference filter, the Rust filter ([`crates/hs-nav`](crates/hs-nav), `hs-nav-replay`) and
fsw's C++ filter, the one that flies ([`fsw/src/nav`](fsw/src/nav), `hs-fsw-nav-replay`),
and compares every pair frame by frame (docs/nav.md sections 8.3 and 10.3): on all 62 flights
(the 10 hover flights, 3919 to 3923 frames each, the 13 of `sil-dispersed`, 3911 to
6722, the 18 precision landings, 3705 to 3826, and the 21 sensor-fault flights as fsw
received them, 2926 to 3922), a synthetic log of a reset on a held epoch and the vector
(1049 frames) every record is bit-identical,
so the largest normalized difference is 0 against a limit of 1e-9. A second pass
replays the same logs with a variant configuration
([`tools/nav/testdata/variant`](tools/nav/testdata/variant): off-axis lever arms, every
value distinct, gates that reject some measurements of every kind), which exercises the
terms the repository's configuration leaves at zero; it is bit-identical too.
Deliberate bugs that the first pass cannot see fail the second: a wrong sign in the
altimeter's lever-arm Jacobian and a ZUPT gate that reads the GNSS velocity threshold on
11 of 11 and 10 of 11 logs (the 10 hover flights and the vector), and the altimeter bias
sigma read from the altimeter noise sigma (both 0.02 m in `config/`) on 24 of 24 (the 23
flights and the vector), from the first frame after alignment. All three replay tools also refuse the five
malformed logs of [`tools/nav/testdata/conformance`](tools/nav/testdata/conformance) and
read its truncated one as 7 frames. The Rust filter takes 10 µs per frame on average (p99 21 µs)
on the development PC, so a 39 s flight replays in 0.05 s; the Python reference takes
about 4 ms per frame.

**Live, from the dashboard** ([docs/demo.md](docs/demo.md)): `scripts/demo.sh`, then ARM
and LAUNCH 20 m / 10 s in the browser. Same vehicle, same verdict (PASS, hover error
0.048 m max, touchdown 0.51 m/s, 0.07 m from the pad), commands acked in 7.2 ms and
1.8 ms, 0 telemetry lost.

![Ground station dashboard after an operator-commanded SIL flight: climb to 20 m, 10 s hover, descent and landing, with the flight-mode timeline](docs/img/dashboard-sil-flight.jpg)

**Tests** (all run in CI on every push):

| Component | Tests | Command |
|---|---|---|
| Flight software (C++) | 290 CTest cases (2 disabled), in Debug, RelWithDebInfo and ASan + UBSan, plus clang-tidy | `scripts/fsw.sh debug` |
| Simulator | 78 | `cargo test -p hs-sim` |
| Ground station | 81, plus the dashboard's strict TypeScript build and 3 `npm test` cases | `cargo test -p hs-ground` |
| Message codecs and generator | 18 + 6, plus the generated-code drift check | `cargo test -p hs-msgs -p msggen` |
| SIL runner and stage-2 campaign tools | 52 | `python3 -m unittest discover -s tools/sil` |
| Navigation filter (Rust) and replay tools | 36, including the reference vector at every frame | `cargo test -p hs-nav -p hs-nav-replay` |
| Navigation reference, flight check, replay tools and cross-check (Python) | 67, including 8 that run the cross-check end to end with the release Rust tools (skipped without them), one of them with fsw's `hs-fsw-nav-replay` too (skipped without it) | `python3 -m unittest discover -s tools/nav` |
| Navigation cross-check | Python reference, Rust and fsw's C++ on the 62 SIL flights (10 hover, 13 dispersed, 18 precision landings and the 21 sensor-fault flights as fsw received them), the synthetic log and the reference vector, in the repository's and a variant configuration, plus the conformance logs | `scripts/nav-crosscheck.sh --vector --conformance --impl cpp=PATH out/sil` (PATH: `hs-fsw-nav-replay`; both passes: docs/nav.md section 10.3) |
| End to end | 10 SIL hover flights; 13 dispersed ones with the navigation flight check (10 of `hover_dispersed.toml` and 3 more with a 30 s pad hold); 18 SIL precision landings on TP-1 (10 seeds, and 4 each in a 6 m/s head- and crosswind) held to regression bounds and to the mode sequence HOVER > DIVERT > TERMINAL_DESCENT > LANDED with no ABORT and no fault but LOOP_OVERRUN; 21 SIL sensor-fault flights (seven cases, seeds 1-3) that must touch down within the limits without HARD_IMPACT | `scripts/sil.sh --seeds 1-10 --jobs 4`; the `sil-dispersed` job of `.github/workflows/ci.yml`; the `sil-precision` job in [docs/sil.md](docs/sil.md); `scripts/sil-faults.sh --seeds 1-3` |

Component details and their own measured numbers: [docs/fsw/README.md](docs/fsw/README.md),
[sim/README.md](sim/README.md), [ground/README.md](ground/README.md).

## Roadmap

| Stage | Goal | Status |
|---|---|---|
| 0 | Repository, interface contract, code generator, CI | done |
| 1 | Hover demo: arm, launch to a target altitude, hover, descend, land | done |
| 2 | Precision landing on an offset pad with wind | planned |
| 3 | Monte Carlo SIL in CI with fault injection; triple-redundant fsw with voting | planned |
| 4 | (optional) Sensor node on a microcontroller in `no_std` Rust | planned |

## Repository layout

| Path | Contents |
|---|---|
| [`fsw/`](fsw) | Flight software, C++20, CMake, GoogleTest |
| [`sim/`](sim) | Vehicle simulator, Rust (`hs-sim`) |
| [`ground/`](ground) | Ground station, Rust (`hs-ground`), and the web dashboard in `ground/web` |
| [`interface/`](interface) | `messages.toml`, generated golden vectors, the navigation reference vector |
| [`tools/msggen/`](tools/msggen) | C++/Rust code generator |
| [`tools/sil/`](tools/sil) | SIL campaign runner (`hs_sil.py`), precision-landing bounds, results table, wind sweep and track plot (Python standard library); [`tools/demo-gif/`](tools/demo-gif) the dashboard demo GIF ([docs/sil.md](docs/sil.md)) |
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
through to each run, which is the hook for stage 3 dispersions and fault injection
(`python3 tools/sil/hs_sil.py --help`).

**Stage-2 precision landings** (the `sil-precision` CI job), the regression bounds, the
results table, the wind-envelope sweep, the track plot and the dashboard demo GIF:
[docs/sil.md](docs/sil.md).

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
