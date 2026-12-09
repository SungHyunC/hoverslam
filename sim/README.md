# sim: vehicle simulator (Rust)

`hs-sim` is the "world" of the hoverslam software-in-the-loop setup: a 6-DOF
model of the hopper (rigid body, engine and gimbal, mass depletion, drag and
wind, landing legs) with seeded sensor models, and the **clock master** of the
lockstep link to the flight software ([docs/icd.md](../docs/icd.md) section 6).
It can also fly on its own, with a built-in controller or a scripted actuator
profile, so it is testable without fsw.

Model equations and parameters: [docs/sim/models.md](../docs/sim/models.md).

## Usage

```sh
# Standalone hover demo (built-in controller), as fast as possible:
cargo run --release -p hs-sim -- --scenario sim/scenarios/hover.toml --seed 1 --standalone

# With flight software (start hs-fsw first), real time for the dashboard:
hs-fsw --sequence config/sequences/hover_demo.toml &
cargo run --release -p hs-sim -- --scenario sim/scenarios/hover.toml --realtime

# Stage-2 precision landing (divert from the launch pad to TP-1), built-in controller:
cargo run --release -p hs-sim -- --scenario sim/scenarios/precision_landing.toml --seed 1 --standalone

# CI / Monte Carlo style: lockstep as fast as possible, own port base per run:
cargo run --release -p hs-sim -- --pacing afap --port-base 48100 --seed 17
```

| Option | Default | Meaning |
|---|---|---|
| `--scenario <file>` | `sim/scenarios/hover.toml` | Scenario TOML |
| `--seed <n>` | scenario's `seed` | RNG seed for wind and sensor noise |
| `--standalone` | off | Fly with the scenario's `[standalone]` controller instead of fsw |
| `--pacing realtime\|afap`, `--realtime` | realtime with fsw (ICD §6.5), afap standalone | Wall-clock pacing |
| `--vehicle <file>` | `config/vehicle.toml` | Vehicle parameters (shared with fsw) |
| `--site <file>` | `config/site.toml` | Landing pads (ICD §11), validated at start |
| `--nav <file>` | `config/nav.toml` | Navigation filter tuning: the scenario must fit its GNSS latency bound and, on the pad, its initial yaw (docs/nav.md §4.1, §7.5) |
| `--record-sensors <file>` | off | Write every `SensorFrame` sent to fsw to a sensor replay log (docs/nav.md §10.1) |
| `--sensor-noise-salt <n>` | scenario's `[sensors] noise_salt` (0) | Re-seed the sensor noise only: dispersions and wind stay as the seed draws them; 0 changes nothing (docs/sim/models.md, Sensors) |
| `--duration-s <s>` | scenario's | Simulated time limit |
| `--port-base <p>` | 47100 | UDP ports are fixed offsets from it, up to +180 (ICD §2), so 1 to 65355; anything else is a usage error (exit 2) |
| `--out-dir <dir>` | `out/sim/<scenario>-seed<seed>` | Where `truth.csv` and `summary.json` go |
| `--no-truth-udp` | off | Do not send `TruthState` to the ground station (port base + 110, 50 Hz) |
| `--handshake-timeout-s <s>` | 10 | ICD §6.1 |

Exit codes (ICD §6.6): 0 complete or Ctrl-C (also during the handshake, within 100 ms), 1 internal error, 2 usage or
configuration error, 3 handshake timeout, 4 fsw stopped answering, 5 interface
mismatch, 6 vehicle lost. A run that completes but misses its pass criteria
still exits 0; `summary.json` carries the verdict.

### Outputs

* **`truth.csv`**: ground truth at `[output] truth_log_hz` (default 100 Hz):
  tick, MET, position, velocity, quaternion, body rate, mass, thrust and
  throttle (actual and commanded), gimbal (actual and commanded), wind,
  altitude, tilt, legs in contact, flight mode of the active command. Floats
  are printed in shortest round-trip form, so the file is lossless and two
  identical runs produce byte-identical files.
* **`summary.json`**: the mode and what flew the vehicle (`controller`:
  `builtin-truth-feedback`, `script-open-loop` or `fsw-sensor-feedback`; the
  console summary prints both), how the run ended, simulated and wall time, speed,
  max and min altitude, hover altitude error (mean, RMS, max over the whole
  HOVER segment and after the `hover_settle_s` transient), horizontal drift,
  touchdown (vertical and lateral speed, tilt, distance from the pad, per-limit
  flags; every touchdown is assessed, bounces and hops included, and the
  summary reports the latest one and the count), time in HOVER, propellant
  used and left, clamped-command counts, lockstep link
  statistics and fsw's shutdown report (lockstep runs), the dispersion draw
  (`dispersions`, `null` when off), the precision-landing score against the
  target pad (`landing`: miss distance from the pad center, touchdown speeds
  and tilt, propellant left, the limits and per-limit flags;
  [docs/sim/models.md](../docs/sim/models.md#precision-landing-score)), and
  pass/fail flags.
  Hover statistics use the mode fsw reports in `ActuatorCommand.mode`. When
  the mission has a hover, `hover_ok` requires HOVER to cover the commanded
  hover duration (after the settling transient, within one fsw cycle) as well
  as the error limit, so a flight software that skips or cuts the hover fails
  (with a `LAND_AT` in the mission, which ends the hover, only the error
  counts). `precision_landing_ok` is the `landing` score's verdict when the
  scenario has `[pass.landing]`, and true otherwise.

### Scenarios

A scenario holds everything about a run that is not the vehicle: mission
profile (`[mission]`: ARM and LAUNCH times, target altitude, hover duration,
matching `config/sequences/hover_demo.toml`; for stage 2 the target pad and
the `LAND_AT` time, matching the sequence file fsw flies), initial state, wind, sensor
parameters beyond the vehicle file (bias random walk, GNSS latency, resolver
noise, global noise scale), contact model, limits, output rates, pass criteria,
precision-landing limits (`[pass.landing]`), standalone controller, lockstep
transport delay, continuous turbulence
(`[wind.turbulence]`) and per-seed dispersions (`[dispersions]`). Only
`[scenario]` is required; every other key has a default, and unknown keys are
errors.

| Scenario | Content |
|---|---|
| [`scenarios/hover.toml`](scenarios/hover.toml) | Stage-1 hover demo; states every stage-1 key with its unit. Turbulence and dispersions off, so its numbers (and the `sil-hover` CI job) stay as they were. |
| [`scenarios/hover_dispersed.toml`](scenarios/hover_dispersed.toml) | The same mission in light Dryden turbulence (in place of the Gauss-Markov gusts, so only one gust model acts; light turbulence on the 2.24 m/s steady wind is a deliberate stress level) with every dispersion on; states the turbulence and dispersion keys. |
| [`scenarios/precision_landing.toml`](scenarios/precision_landing.toml) | Stage 2: launch from LP-1, climb to 20 m, `LAND_AT 2` at T+14 s, divert to TP-1 (`config/site.toml`, 50 m away) and land on it, with the wind, turbulence and dispersions of `hover_dispersed.toml`; scored with `[pass.landing]` (miss distance ≤ 1.0 m, the `vehicle.toml` touchdown limits, ≥ 20 kg propellant left). fsw flies it with [`config/sequences/precision_landing.toml`](../config/sequences/precision_landing.toml). |
| [`scenarios/precision_headwind.toml`](scenarios/precision_headwind.toml), [`scenarios/precision_crosswind.toml`](scenarios/precision_crosswind.toml) | `precision_landing.toml` with only the wind changed: a steady 6 m/s wind against the divert or across it, Dryden W20 matched to it (6 m/s), no Gauss-Markov gusts. Flown with the same sequence by the `sil-precision` CI job ([docs/sil.md](../docs/sil.md)). |

Pads come from the site file (`--site`, default `config/site.toml`):
`[mission] target_pad_id` names one (0 is the launch pad) and the scenario is
rejected if the pad does not exist, or if it is not the launch pad and the
mission has no `LAND_AT` (`land_at_met_s`) to take the vehicle there.
`[pass] max_landing_position_error_m` defaults to the target pad's
`landing_zone_radius_m`. Touchdown position, `landing_position_ok`
and the `landing` score are measured from that pad's center; the flight
volume limits stay centered on the launch pad.

Until fsw implements the divert it nacks `LAND_AT` with `NOT_IMPLEMENTED`,
hovers for the full `hover_duration_s` and lands back on LP-1, so a
`precision_landing` run with fsw ends with a 50 m miss and fails; the
standalone built-in controller flies the divert.

Turbulence (Dryden, MIL-F-8785C low-altitude form) and the
dispersions (distributions, bounds, where each acts, seeding) are specified in
[docs/sim/models.md](../docs/sim/models.md).

## Design

```
            +--------------------------- runner::run ---------------------------+
            |  every tick:          sim.step()  (RK4, actuators, contact,       |
            |                                    sensors, monitor)              |
            |  every 10th tick:     frame = sim.sensor_frame()                  |
            |                       cmd = flight_computer.cycle(frame, truth)   |
            |                       sim.command(cmd)                            |
            |  at log rates:        truth.csv row, TruthState datagram          |
            +-------------------------------------------------------------------+
   FlightComputer = LockstepLink (UDP to hs-fsw) | BuiltinController | ScriptedProfile
```

* **One loop for every mode.** Standalone and lockstep runs differ only in the
  `FlightComputer`, so the trajectory is a pure function of (vehicle,
  scenario, seed, command sequence). A lockstep run against a mock fsw is
  bit-identical to a standalone run fed the same commands, and real-time and
  as-fast-as-possible pacing give identical trajectories (both tested).
* **No global state.** A `Simulation` owns its plant, actuators, wind,
  sensors and monitor; many can run in one process (stage-3 Monte Carlo).
* **Seeded randomness with a pinned stream.** The simulator carries its own
  xoshiro256++ generator (pinned by a reference-vector test) instead of a
  crate whose stream could change on upgrade, and gives each noise source its
  own stream. Bit-identical replay of a seed holds on the same target and
  toolchain family: Gaussian deviates and the physics call `ln`, `exp`,
  `sin_cos`, `acos` and `atan2` from the platform math library, whose last
  bit can differ on another OS, architecture or libm. `tests/golden.rs` pins
  seed 1 of the hover scenario (final tick, truth-log hash on x86_64 Linux,
  summary values) so an unintended change in draw order or models fails CI.
* **Strict inputs.** `vehicle.toml` rejects unknown and missing keys (same
  rule as fsw); scenarios reject unknown keys and out-of-range values.
* **Lockstep per the ICD.** `SimHello` every 100 ms until `FswHelloAck`
  (mismatch: exit 5, 10 s timeout: exit 3); `SensorFrame(n)` retransmitted
  byte-identically every 20 ms, five times at most in real time, then
  `SimShutdown(FSW_TIMEOUT)` and exit 4, or 99 times (about 2 s) as fast as possible,
  then a host stall: `SimShutdown(SIM_ERROR)` and exit 1 (docs/sil.md, Monte Carlo); commands for another tick and undecodable datagrams are dropped
  and counted; per-APID sequence counters; real-time deadline misses counted;
  `SimShutdown` every 100 ms (10 at most) until `FswShutdownAck`.

| Module | Content |
|---|---|
| `math` | `Vec3`, Hamilton quaternion |
| `rng` | seeded xoshiro256++ streams |
| `config` | `config/vehicle.toml` reader and validation |
| `scenario` | scenario TOML reader and validation |
| `dynamics` | forces, moments, leg contact, RK4 |
| `engine` | ignition, throttle lag, gimbal servo and limits, clamping |
| `wind` | steady wind, Gauss-Markov gusts, Dryden turbulence |
| `dispersion` | per-seed vehicle, engine and sensor dispersions |
| `sensors` | IMU, GNSS, altimeter, chamber pressure, gimbal resolver |
| `monitor` | liftoff, touchdown assessment, crash detection, flight statistics |
| `sim` | one run, stepped tick by tick |
| `control` | `FlightComputer`, built-in controller, scripted profile |
| `lockstep` | UDP lockstep link, `TruthState` sender |
| `runner` | the run loop, truth CSV, run summary |

## Tests

`cargo test -p hs-sim` (part of `scripts/rust.sh` and CI): 114 tests, about 6 s
in a debug build.

| Suite | What it checks |
|---|---|
| `tests/physics.rs` | Free fall against the analytic solution (1e-9 m); fall with drag against the `tanh` terminal-velocity solution; thrust equal to weight is an equilibrium (no drift in 10 s); constant thrust against the rocket equation with gravity loss; mass stops at the dry mass; constant body rate gives `q0 ⊗ exp(ω t / 2)` (1e-10 rad); torque-free tumble conserves angular momentum and rotational energy (1e-10 relative); free fall conserves mechanical energy and horizontal momentum; drag only removes energy; gimbaled thrust gives the expected angular acceleration; inertia follows mass. |
| `tests/ground.rs` | Rest on the pad without creep; soft touchdown assessed with the impact speed `√(2 g h)` and the run ends after 2 s settled; hard, lateral and tilted touchdowns are crashes; tip-over; out of bounds; duration limit. |
| `tests/sensors.rs` | IMU white noise equals `N/√T` (2 %); turn-on bias spread equals the bias instability; bias random walk grows as `√t`; GNSS noise per axis, 10 Hz rate and 50 ms latency; altimeter noise, slant geometry, max range and invalid geometry; 1 g on the pad; noise scale 0 gives perfect sensors; chamber-pressure noise; seeding. |
| `tests/runs.rs` | Standalone hover scenario passes; same seed gives a byte-identical truth log and a different seed does not; scripted open-loop profile; eight further seeds land safely; a soft first contact followed by a hop that lands at 3.4 m/s fails the run; a flight computer that skips HOVER or reports it for only 5 of 10 s fails `hover_ok`, the full hover passes. |
| `tests/lockstep.rs` | Against a mock fsw on loopback UDP: one command per frame with per-APID sequence counts; lockstep run bit-identical to the same commands standalone; real-time pacing (1 s sim takes at least 1 s wall) gives the same trajectory as afap; a lost frame is retransmitted byte-identically; wrong-tick and garbage datagrams are dropped and counted; a silent fsw ends the run after its retransmissions (as fast as possible: 99, about 2 s, a host stall, `SIM_ERROR`, exit 1; real time: 5, `FSW_TIMEOUT`, exit 4); `SimHello` repeats until acked; a refused handshake is a mismatch; no fsw is a handshake timeout; a stop flag (Ctrl-C) ends the handshake within one hello interval; a port base whose ICD ports overflow is an error. |
| `tests/cli.rs` | The binary: outputs, and exit codes 0, 2, 3 and 6; every bundled scenario passes its checks against the site and nav files and flies standalone, the precision landing scored against TP-1; `--port-base` above 65355 (or 0) is a usage error; SIGINT during the handshake exits 0 within 3 s. |
| `tests/golden.rs` | Seed 1 of the hover scenario against pinned values: final tick, touchdown speed and position, propellant used, hover RMS (1e-9 relative), and the FNV-1a hash of `truth.csv` on x86_64 Linux. Seed 1 of `hover_dispersed.toml`: the whole dispersion draw (1e-12) and the `truth.csv` hash, which pins stream ids, draw order and where each draw acts. Update the pins deliberately, in the commit that changes the model. |
| `tests/dispersions.rs` | Mass draws set the initial mass; thrust bias scales thrust and mass flow exactly; +x misalignment rolls about −x and +x lateral CoM offset pitches about +y (the resolver still reads 0); GNSS, altimeter, chamber-pressure and resolver biases appear in the frame and nowhere else; the hover scenario keeps turbulence and dispersions off; the dispersed hover passes seeds 1 to 4, records its draw and is reproducible; turbulence changes the wind but not the draw; with a CoM offset the IMU sits at its structural mount and, after a gimbal step, reads the CoM specific force plus `ω̇ × r + ω × (ω × r)` rebuilt from the truth state (1e-4 m/s², against a 0.08 m/s² lever-arm term). |
| `tests/landing.rs` | The target pad comes from the site file (and moves with it); unknown pads, a `LAND_AT` without a pad or before launch, and bad `[pass.landing]` limits are rejected; the built-in divert lands seeds 1 to 3 on TP-1 within 0.3 m through DIVERT (at `land_at_met_s`) and TERMINAL_DESCENT, scored against the TP-1 center with the vehicle's limits as defaults; a tight miss limit fails only `precision_landing_ok`; without `[pass.landing]` the hover is scored against LP-1 but the verdict is unchanged; a target pad other than the launch pad without a `LAND_AT` is rejected with a clear message, and the position limit defaults to the pad radius; landing on the wrong pad (a `LAND_AT` that never takes effect) fails the score, `landing_position_ok` and `precision_landing_ok`. |
| unit tests | quaternion algebra, RNG reference vector and moments, wind gust statistics, Dryden scale lengths and intensities, Dryden variance and autocorrelation per axis, dispersion distributions, bounds, stream independence and the vehicle copy, engine ignition, lag, clamping, rate limit and flameout, config and scenario validation. |

`cargo run --release -p hs-sim --example mock_fsw -- <port_base>` starts a
minimal fsw stand-in (handshake, open-loop commands, shutdown ack) for trying
the lockstep mode without the C++ flight software.

## Measured numbers

Release build, WSL 2 (Ubuntu 24.04) on an AMD Ryzen 7 7800X3D, one core.

**Simulation speed** (simulated seconds per wall-clock second):

| Run | Speed |
|---|---|
| Standalone hover, 36 s simulated, truth CSV at 100 Hz | 1100 to 1300x real time (27 to 34 ms wall) |
| Standalone hover, no CSV (physics, sensors, controller only) | 1800 to 2150x real time (about 0.5 µs per physics tick) |
| 100 standalone hover runs, seeds 1 to 100, sequential, including process start and CSV | 4.0 s wall in total |
| Lockstep with `mock_fsw`, `--pacing afap`, 30 s simulated | 84x real time; 3000 frames, 0 retransmissions, mean round trip 101 µs, max 3.8 ms |
| `--realtime`, 5 s simulated | 4.99 s wall |

Lockstep speed is bounded by the UDP round trip, not by the physics: each
`SensorFrame` costs about 0.1 ms of loopback latency against 5 µs of
simulation, so stage-3 Monte Carlo should run many lockstep pairs in
parallel (one `--port-base` each).

**Standalone hover scenario** (built-in controller, wind 2.2 m/s steady with
1 m/s gusts, full sensor noise; 100 seeds):

| Metric | min / median / max over seeds 1 to 100 |
|---|---|
| Pass | 100 of 100 |
| Touchdown vertical speed | 0.600 / 0.601 / 0.602 m/s |
| Touchdown lateral speed | 0.000 / 0.002 / 0.006 m/s |
| Touchdown tilt | 0.002 / 0.025 / 0.068 deg |
| Touchdown distance from pad center | 0.002 / 0.012 / 0.026 m |
| Hover altitude error RMS (after 2 s settling) | 0.044 / 0.044 / 0.045 m |
| Hover altitude error max | 0.091 / 0.092 / 0.093 m |
| Propellant used | 142.1 / 142.2 / 142.2 kg (of 400) |
| Flight time (to settled after landing) | 36.1 s |

**Dispersed hover scenario** (`hover_dispersed.toml`: the same mission with
light Dryden turbulence in place of the Gauss-Markov gusts and every
dispersion; built-in controller; 100 seeds). Produced at the merge head by

```sh
cargo build --release -p hs-sim
python3 tools/sim/standalone_table.py sim/scenarios/hover_dispersed.toml --seeds 1-100
```

| Metric | min / median / max over seeds 1 to 100 |
|---|---|
| Pass | 100 of 100 |
| Touchdown vertical speed | 0.598 / 0.601 / 0.604 m/s |
| Touchdown lateral speed | 0.0002 / 0.0023 / 0.0064 m/s |
| Touchdown tilt | 0.03 / 0.27 / 0.64 deg |
| Touchdown distance from pad center | 0.010 / 0.197 / 0.477 m |
| Hover altitude error RMS (after 2 s settling) | 0.024 / 0.046 / 0.065 m |
| Hover altitude error max | 0.055 / 0.096 / 0.137 m |
| Largest airborne tilt | 0.07 / 0.51 / 1.15 deg |
| Propellant used | 139.4 / 142.4 / 145.3 kg |

The larger landing distance comes from the CoM offset and thrust
misalignment, which the built-in controller (no lateral integrator) does not
trim out.

**Precision-landing scenario** (`precision_landing.toml`: divert from LP-1
to TP-1, 50 m, in the same turbulence and dispersions; built-in controller;
100 seeds), produced by
`python3 tools/sim/standalone_table.py sim/scenarios/precision_landing.toml --seeds 1-100`:

| Metric | min / median / max over seeds 1 to 100 |
|---|---|
| Pass (`[pass.landing]` included) | 100 of 100 |
| Miss distance from the target pad center | 0.008 / 0.048 / 0.086 m |
| Touchdown vertical speed | 0.587 / 0.592 / 0.601 m/s |
| Touchdown lateral speed | 0.002 / 0.017 / 0.035 m/s |
| Touchdown tilt | 0.05 / 0.26 / 0.68 deg |
| Largest airborne tilt (divert) | 6.5 / 7.1 / 7.8 deg |
| Propellant left | 195.4 / 211.0 / 220.6 kg |
| Touchdown time | 44.5 / 45.3 / 48.8 s |

These numbers describe the built-in truth-feedback controller, which exists
to exercise the simulator; flight performance with the real GNC is reported by
the integration runs with `hs-fsw`. The built-in controller reads the true
state, mass and thrust, so the sensor-bias dispersions (GNSS, altimeter,
chamber pressure, resolver) do not affect these runs: in particular the
precision-landing table says nothing about the GNSS-bias budget of an fsw
landing on TP-1 ([docs/sim/models.md](../docs/sim/models.md#gnss-bias-against-an-absolute-target-pad)).

Summary of the seed-1 run (`hs-sim --standalone --seed 1`):

```json
{
  "scenario": "hover", "seed": 1, "mode": "standalone-builtin", "pacing": "afap",
  "end": { "kind": "landed" }, "exit_code": 0,
  "final_tick": 36144, "sim_time_s": 36.144, "wall_time_s": 0.0323, "speed_factor": 1120.1,
  "target_altitude_m": 20.0,
  "flight": {
    "max_altitude_m": 20.015, "min_altitude_m": -0.0098,
    "max_tilt_airborne_rad": 0.00062, "max_speed_mps": 3.000,
    "liftoff_met_s": 2.293, "hover_start_met_s": 9.911,
    "hover_error_settled": { "samples": 8000, "mean_m": -0.033, "rms_m": 0.044, "max_abs_m": 0.092 },
    "hover_max_horizontal_drift_m": 0.0092
  },
  "touchdown": {
    "met_s": 33.746, "vertical_speed_mps": 0.601, "lateral_speed_mps": 0.0003,
    "tilt_rad": 0.00017, "position_error_m": 0.0049,
    "vertical_ok": true, "lateral_ok": true, "tilt_ok": true
  },
  "propellant_used_kg": 142.23, "propellant_remaining_kg": 257.77,
  "pass": { "vehicle_intact": true, "touchdown_ok": true, "landing_position_ok": true,
            "hover_ok": true, "pass": true }
}
```

(Abridged; the file also holds the full hover statistics, clamp counts and,
for lockstep runs, link statistics and fsw's report.)

## Limitations and next steps

* Flat, non-rotating Earth, constant air density, no aerodynamic moments, no
  propellant slosh, no `İ ω` term; CoM fixed in the body.
* The legs are point contacts on a flat pad; no terrain.
* No wind shear (the steady wind is the same at every height) and no
  turbulence-induced moments (the wind acts at the CoM).
* Every pad is on the ground plane z = 0 (the altimeter ranges to that
  plane). Stage 3 Monte Carlo uses the per-seed dispersions, and fault injection goes into the sensor and engine
  models.
