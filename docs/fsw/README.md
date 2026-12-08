# hs-fsw: stage-1 flight software

The flight software of the hoverslam hopper: a C++20 100 Hz GNC loop that flies the
vehicle in lockstep with the simulator (interface: [docs/icd.md](../icd.md)). Stage 1
covers a hover demo: arm, climb to a commanded altitude, hover, descend, land, safe.

## Measured results

All numbers come from a local run on WSL2 (Ubuntu 24.04, g++ 13.3, RelWithDebInfo). The
tests that produce them are listed so you can reproduce them.

**Against the real simulator** (`hs-fsw --sequence config/sequences/hover_demo.toml` with
`hs-sim --scenario sim/scenarios/hover.toml --pacing afap`, scored by `hs-sim`'s
`summary.json`; the hover statistics come from the sim's truth model):

| Seed | Hover altitude error, settled (max / RMS) | Touchdown vertical / lateral | Off pad | Touchdown tilt | fsw exec max | Verdict |
|---|---|---|---|---|---|---|
| 1 | 0.048 m / 0.015 m | 0.51 m/s / 0.03 m/s | 0.09 m | 0.06° | 75 µs | PASS |
| 7 | 0.046 m / 0.014 m | 0.51 m/s / 0.04 m/s | 0.08 m | 0.09° | 76 µs | PASS |
| 42 | 0.055 m / 0.016 m | 0.51 m/s / 0.07 m/s | 0.05 m | 0.13° | 139 µs | PASS |

"Settled" excludes the sim's `hover_settle_s` transient. Over the whole HOVER segment
(seed 1) the error is 0.057 m max and 0.023 m RMS, and the horizontal drift is 0.08 m.
Each run reaches a 20.01 m apex, hovers for exactly 10.0 s, uses 155 kg of propellant,
lands about 39 s after start, and has 0 clamped commands, 0 retransmissions and 0
overruns. Both processes exit 0.

The rest of this section comes from the C++ test harness:

**Hover demo** (`config/sequences/hover_demo.toml`: ARM at T+1 s, LAUNCH 20 m with a
10 s hover at T+2 s). Truth taken from the test plant at 1 kHz.

| Run | Altitude error in HOVER (max / RMS) | Lateral drift in HOVER | Touchdown vertical / lateral | Off pad | Propellant |
|---|---|---|---|---|---|
| Noise-free | 0.048 m / 0.020 m | 0.00 m | 0.51 m/s / 0.00 m/s | 0.00 m | 155 kg |
| Sensor noise per `vehicle.toml` | 0.049 m / 0.020 m | 0.25 m | 0.51 m/s / 0.03 m/s | 0.16 m | 155 kg |
| Noise + 3.6 m/s wind | 0.048 m / 0.019 m | 0.15 m | 0.51 m/s / 0.03 m/s | 0.14 m | 155 kg |
| Real `hs-fsw` process over UDP (`hs_fsw.sil_smoke`, noise) | 0.047 m / 0.022 m | n/a | 0.51 m/s / 0.01 m/s | 0.24 m | n/a |

Touchdown limits from `vehicle.toml` are 2.0 m/s vertical and 0.5 m/s lateral. The
maximum altitude error happens at hover capture (ASCENT ends within 0.3 m and 0.3 m/s
of the target); after that the vehicle holds within a few centimetres. Ascent to landing
takes 36.8 s. Source: `ClosedLoop.*` in `fsw/tests/test_closed_loop.cpp` (each prints a
one-line summary) and `hs_fsw.sil_smoke`.

**Per-cycle execution time** against the real sim (seed 1, 3,919 cycles): mean 25 µs,
p50 ≤ 25 µs, p99 ≤ 40 µs, p99.9 ≤ 60 µs, max 75 µs, 0 overruns. From the stand-in sim
(`hs_fsw.sil_smoke`, 3,883 cycles,
measured from SensorFrame decode to ActuatorCommand sent, including the `sendto` call):

| mean | p50 | p99 | p99.9 | max | overruns (10 ms budget) |
|---|---|---|---|---|---|
| 26 µs | ≤ 25 µs | ≤ 41 µs | ≤ 67 µs | 154 µs | 0 |

Lockstep round trip seen by the stand-in sim: p50 68 µs, p99 102 µs, so a 38 s flight
completes in 0.29 s of wall time (135× real time) in as-fast-as-possible pacing.

**No heap allocation in the cycle**: `NoAllocation.TenThousandLockstepCyclesAllocateNothing`
replaces the global `operator new` with a counting hook and flies 10,000 lockstep cycles
through the complete executive path: decode, sequence and uplink commands with acks, GNC,
encode, and TelemetryState and TelemetryEvent downlink. The run covers a full flight
plus 60 s on the pad. Result: **0 allocations** (3,481 engine-on cycles, 5,000
TelemetryState and 113 events sent). `NoAllocation.OffNominalPathsAllocateNothing` counts
another 10,000 cycles through the off-nominal paths, with **0 allocations**:
- short IMU dropouts, then a permanent IMU loss in hover (IMU_INVALID, degraded descent and
  landing)
- uplink errors: a duplicate re-ack, INVALID_IN_MODE, STALE_SEQUENCE and QUEUE_FULL
- a duplicate and a stale SensorFrame
- a second flight with an operator ABORT
- a third flight with an engine failure, ENGINE_PRESSURE and a hard impact
- SimShutdown and its acknowledgement

**IMU loss in hover** (`ClosedLoop.ImuLossInHoverLandsUprightInLimits`, test plant, the IMU
lost 2 s into HOVER for good). The vehicle lands in LANDED in every case:

| Case | Max tilt | Touchdown vertical / lateral | Off pad |
|---|---|---|---|
| Seeds 3, 11, 42 | 0.5 to 0.8° | 0.50 to 0.54 m/s / 0.07 to 0.10 m/s | 0.1 to 0.4 m |
| Plant inertia +25%, or −20% with a 3× slower gimbal | 0.6 to 0.7° | 0.50 to 0.53 m/s / 0.02 to 0.13 m/s | 0.1 to 0.4 m |
| 3.6 m/s wind | 0.4° | 0.53 m/s / 0.06 m/s | 0.1 m |
| Unmodelled 60 N·m torque (a 5 mm CoM offset) | 3.8° | 0.53 m/s / 0.32 m/s | 3.2 m |

Before this fix the vehicle tumbled (153° at a 17 m/s impact) and fsw reported LANDED. The
torque row is with the held gimbal trim; on `main` (centred gimbal) it was 3.5°, 0.36 m/s and
3.6 m.

**IMU loss with a lateral CoM offset is a known limit.** The table covers a 5 mm offset
only. The review's sweep on the test plant (seeds 1–10, `main` against the held trim
against a centred gimbal) found:
- 5 mm, loss 2 s into HOVER: 9/10 land on `main`, with the held trim and with a centred
  gimbal; the held trim drifts 2.9 m against 3.1–3.3 m. Loss 3 s into DESCENT: 0/10 in
  every build.
- 7 mm: 4/10 on `main` and centred, 8/10 with the held trim (loss at H+2 s); 7/10 against
  9/10 at H+5 s.
- 10 mm and more (the sim's 1σ is 10 mm per axis): 0/10 in every build, about 3–4 m/s
  lateral at touchdown, 14–22 m off the pad; at the 30 mm bound the vehicle tumbles.
- LAND_AT, loss in TERMINAL_DESCENT with 5 or 10 mm: 0/10 in every build.

So the held trim is never worse than a centred gimbal, and often better, but neither
fixes it. The cause is the estimator's IMU-free model: it restarts its angular-acceleration
bias at zero at the outage, so it treats the trimmed gimbal torque as unbalanced and has to
re-learn the offset over its 3 s observer. Seeding that bias with the learned trim
(r_z T β̂ / I) turned 0/10 into 9–10/10 landings at 10 mm in the review's scratch build. That
change is in the estimator, which PR #13 replaces, so it is a follow-up after #13 merges
(Limits).

**Powered-descent guidance** (stage 2, library only so far): fuel-optimal divert plans
within 0.54 % of an offline Clarabel reference, infeasible targets reported with the
constraint they break, and closed-loop diverts on the test plant arriving within 0.8 m and
0.21 m/s. Planning adds at most 4 solver units (0.69 ms measured) to a cycle. See
[guidance.md](guidance.md).

**Tests**: 260 CTest cases (GoogleTest, the allocation test binary, `--help` and
`--dry-run` smoke tests, and the UDP SIL smoke test). They pass in Debug, RelWithDebInfo
and ASan + UBSan builds (locally with g++ 13.3; CI uses g++ 15). clang-tidy reports nothing
with `fsw/.clang-tidy`: CI runs Ubuntu's clang-tidy 21.1.8, and the sources are also clean
under clang-tidy 23.

## Architecture

```
            UDP :base+0                                         UDP :base+1
 hs-sim ───SensorFrame──▶ ┌──────────────── Executive ────────────────┐ ──ActuatorCommand──▶ hs-sim
                          │ handshake · lockstep · dup/stale/gap ·     │
 hs-ground ──Command────▶ │ shutdown · timeouts · cycle timing         │ ──TelemetryState──▶ hs-ground
            UDP :base+101 │            FlightComputer::step()          │   TelemetryEvent   UDP :base+100
                          │  1 commands   CommandHandler ◀ SequenceCursor
                          │  2 estimate   StateEstimator (CascadedEstimator)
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
| FlightComputer | `flight_computer.hpp` | One GNC cycle with no I/O. It owns every module below and builds the telemetry snapshot. |
| Commands | `command_handler.hpp`, `command_sequence.hpp` | Bounded queue (8, `QUEUE_FULL`). Per-source sequence numbers: a duplicate gets its original ack or nack again, a lower number gets `STALE_SEQUENCE`. Arguments are validated, and every command gets exactly one ack or nack event. The sequence file (ICD §8.3) is validated at init and fed into the same handler, keyed to simulated MET. |
| Events | `event_queue.hpp` | 32-entry ring that drops the oldest entry and counts the drop. `event_id` is monotonic, so the ground can see gaps. |
| Modes | `flight_mode_machine.hpp` | State machine below. It is pure logic and emits one MODE_CHANGE per transition. |
| Estimation | `estimator.hpp` | `StateEstimator` interface plus the stage-1 `CascadedEstimator`. |
| Guidance | `guidance.hpp` | Reference height, vertical speed and acceleration per mode, the hold point, and touchdown detection. |
| Powered-descent guidance | `guidance/*.hpp` | Fuel-optimal divert planning (SOCP), re-planning and plan tracking; not yet wired into the flight modes. See [guidance.md](guidance.md). |
| Control | `controllers.hpp` | Horizontal PD, vertical PID with feedforward, attitude PD to gimbal. |
| FDIR | `fault_monitor.hpp` | Persistence-filtered faults and the abort decision. |
| Config | `config.hpp` | Strict loaders for `config/vehicle.toml`, `config/site.toml` and `fsw/config/fsw.toml`. |

### Real-time rules

* Everything that can allocate or throw happens in `run()` before the loop: TOML parsing,
  the sequence file, sockets, and `make_unique` of the executive and flight computer. After
  that, all state lives in fixed-size members such as `std::array` rings and a 4096-bin
  timing histogram. The cycle has no `std::function`, no containers that grow, no strings,
  and no exceptions; GNC functions are `noexcept`.
* Each cycle is timed from SensorFrame receipt to ActuatorCommand sent. Last, max and
  overrun count go out in every TelemetryState, and a cycle over budget raises
  `LOOP_OVERRUN`. The mean, percentiles and max are printed at exit and reported to the
  sim in `FswShutdownAck`.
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
| ASCENT/HOVER/DESCENT → ABORT | `ABORT` command, or an abort-class fault (IMU_INVALID, GNSS_LOST, ENGINE_PRESSURE, ATTITUDE_LIMIT) |
| DESCENT/ABORT → LANDED | touchdown confirmed: h < 0.15 m and \|v_z\| < 0.25 m/s for 5 cycles, and the touchdown was inside the vehicle limits (see Touchdown assessment). The engine is cut in the same cycle (INFO `TOUCHDOWN`, `ENGINE_CUTOFF`) |
| DESCENT → ABORT | out-of-limits impact (INFO `HARD_IMPACT`); the engine is cut and the vehicle stays in ABORT |
| LANDED → IDLE | 5 s after touchdown with the engine off |

Every command not listed for the current mode is nacked with `INVALID_IN_MODE` and changes
nothing (BOOT accepts only NOOP). `NOOP` is acked in every mode. Arguments are checked
before the mode: an out-of-range LAUNCH gets `BAD_ARGUMENT`. All 35 (mode, opcode) pairs
are covered by `ModeMachineTest.CommandMatrix`.

ABORT is a controlled descent: it starts bumplessly from the measured height and vertical
speed, holds the horizontal position where the abort began, and descends at up to 3 m/s
(DESCENT: 2 m/s). It slows to 0.5 m/s for the last metre and lands like a normal descent.

INFO event codes (`TelemetryEvent.code`) are the generated `msgs::InfoCode` enum, defined in
`interface/messages.toml` and listed with their `value` in [docs/icd.md](../icd.md) §7.1:
1 BOOT_COMPLETE, 2 LOCKSTEP_GAP, 3 TOUCHDOWN, 4 ENGINE_CUTOFF, 5 STALE_SENSOR_FRAME (reserved,
not sent), 6 HOVER_START, 7 PROPELLANT_DESCENT, 8 HARD_IMPACT (critical), 9 IMU_DEGRADED
(critical), 10 DIVERT_ABANDONED (value: reason code, ICD §7.1).

### Stage 2: LAND_AT

Protocol 3 adds `LAND_AT`, the `DIVERT` and `TERMINAL_DESCENT` modes and the navigation and
guidance telemetry (ICD §7–§9). fsw flies `LAND_AT` with the powered-descent guidance of
[guidance.md](guidance.md) (design, verification and the measured numbers):

* **Commands** (ICD §7.1 order): after the mode check, `LAUNCH` and `LAND_AT` are refused
  `FAULT_ACTIVE` while a flight-blocking fault is active: the abort set plus NAV_INVALID
  and PROPELLANT_LOW (`kCommandBlockingFaultMask`; value: the whole fault mask). Warnings
  such as LOOP_OVERRUN after one slow cycle do not block. `LAUNCH` then needs
  `nav_status` NOMINAL and the position estimate within a pad's landing zone plus
  `[divert] launch_pad_margin_m` (1 m) of its centre (`NAV_NOT_READY`, value: distance to the
  nearest pad). `LAND_AT` needs a pad of `config/site.toml` (`UNKNOWN_PAD`), NOMINAL nav, and
  a target that passes guidance's acceptance checks, a start inside the glide-slope cone over
  the gate included (`TARGET_UNREACHABLE`, value: the reason bits). An accepted `LAND_AT` ends the climb or hover and its timer and enters DIVERT. A
  `Command` with an undefined opcode is nacked `UNKNOWN_OPCODE` by the executive.
* **DIVERT** holds the hover where `LAND_AT` was accepted until the first plan is ready
  (0.53 s), then flies it, re-planning every 2 s, to a gate 8 m above the pad.
  → TERMINAL_DESCENT when the vehicle is within 1 m of the gate and slower than 0.5 m/s.
  → DESCENT with `DIVERT_ABANDONED` when the first plan is infeasible (1) or failed (2),
  `nav_status` is DEGRADED (3), or the gate is not captured within 10 s of the plan's end
  (4); with `PROPELLANT_DESCENT` on PROPELLANT_LOW, which in DIVERT compares the propellant
  with reserve + the active plan's propellant left + the terminal descent from the gate. → ABORT on an abort fault or
  `nav_status` INVALID. DESCENT starts from the measured state, so the vehicle stops and
  lands where it is.
* **TERMINAL_DESCENT** descends vertically onto the pad with the stage-1 descent profile
  (2 m/s, 0.5 m/s for the last metre) while the tracker, its wind integrator carried over,
  nulls the horizontal error over the pad centre. Touchdown is assessed as in DESCENT
  (HARD_IMPACT kept). PROPELLANT_LOW and nav DEGRADED change nothing there.
* **Telemetry**: `target_pad_id` (kept after landing until the next `LAUNCH`),
  `guidance_status` (NONE while the first plan is computed), `guidance_plan_id`,
  `time_to_go_s`, the predicted touchdown, and `GuidancePlan` at 2 Hz while a plan exists.
* **`nav_status`**: until the stage-2 filter reports one, fsw derives it (UNINITIALIZED in
  BOOT, DEGRADED in the IMU-loss mode, else NOMINAL); `FlightComputer::inject_nav_status`
  lets the tests drive the nav-status rules.
* `config/sequences/divert_demo.toml`: ARM at T+1 s, LAUNCH 20 m at T+2 s, LAND_AT TP-1
  (pad 2) at T+16 s, about 3 s into the hover.

| Tests | File |
|---|---|
| `LandAt.*`, `Launch.*`: landings on the target pad (wind, noise, engine dispersions, GNSS bias), each command check and its order, the DIVERT and TERMINAL_DESCENT rules, abandon, telemetry and `GuidancePlan` | `fsw/tests/test_land_at.cpp` |
| `GuidanceTracking.*`: the divert alone, and why each tracker workaround is needed | `fsw/tests/test_guidance_tracking.cpp` |
| `ModeMachineTest.*`: the command matrix with DIVERT and TERMINAL_DESCENT, the DIVERT transitions | `fsw/tests/test_flight_mode_machine.cpp` |
| `ExecutiveTest.UnknownOpcode...`: the UNKNOWN_OPCODE nack | `fsw/tests/test_executive.cpp` |
| `NoAllocation.LandAtFlightAllocatesNothing`: the divert-demo flight through the executive | `fsw/tests/test_no_alloc.cpp` |
| `GuidanceSearch.*`: the time-of-flight search against a brute-force scan, the below-cone refusal, the ceiling; `GuidanceDivert.*`: a re-plan from below the cone; `GuidanceSearchSurvey.*` (disabled): the larger grids behind the docs | `fsw/tests/test_pdg_search.cpp` |
| `FswConfig.DivertCrossChecks`, `FswConfig.ThePlanThrustBandMustFitTheEngine`: the `[divert]` settings against each other and the vehicle | `fsw/tests/test_config.cpp` |

**Limits of stage 2**

* **IMU loss in DIVERT ends off the pad, usually in a hard landing.** Without the IMU there
  is no measured attitude: the gimbal holds the trim while samples are missing, and after
  IMU_INVALID the attitude comes only from the actuator-model dead reckoning and the slow
  GNSS-driven observer (Estimation). That is enough to keep a descent from a hover upright
  (`ClosedLoop.ImuLoss*`), not to fly the tilt that would cancel a divert's horizontal
  velocity, so the ABORT descent reaches the ground still moving sideways (the review
  measured 1.0–3.6 m/s lateral at touchdown, limit 0.5 m/s). `LandAt.ImuLossMidDivertOutcomes` pins the outcomes for an IMU lost at
  LAND_AT + 3, 6, 9 and 12 s (seed 3, wind (2, 1) m/s): HARD_IMPACT 44.7, 22.2 and 5.4 m
  from TP-1 for the first three, while the vehicle is still fast, and LANDED 0.1 m from it
  for the last, lost in TERMINAL_DESCENT over the pad. A redundant IMU (or an attitude
  source independent of it) is stage-3 work; until then an IMU loss mid-divert is a hard
  landing.
* **IMU loss with a lateral CoM offset of 7–10 mm or more does not land** (stage 1 and
  LAND_AT alike, on `main` too; see "IMU loss with a lateral CoM offset" above). The
  follow-up, after PR #13 replaces the estimator: seed the IMU-free model's
  angular-acceleration bias with the learned trim (r_z T β̂ / I) when the outage starts.
* **The trim is not in telemetry.** The ground cannot yet see the learned β̂; a
  `TelemetryState` field or an info event at HOVER start needs a msggen change (follow-up).
* The guidance limits (latency, below-cone starts, timing measured on a development host)
  are listed in [guidance.md](guidance.md#limits).

fsw is built with `-ffp-contract=off`, which docs/nav.md §8 requires of the filter.

### Touchdown assessment

An out-of-limits impact is never reported as LANDED. fsw cuts the engine, raises INFO
`HARD_IMPACT` and stays in ABORT (DESCENT goes to ABORT). The ICD has no CRASH mode;
ABORT with the engine off is the closest truthful state. Any of these checks trips it:

* the peak estimated sink rate below 1 m base height exceeds `max_touchdown_speed_mps`
  (checked as soon as the vehicle is near the ground, so a fall is caught on impact)
* the peak horizontal speed there exceeds `max_touchdown_lateral_mps`
* the estimated tilt exceeds `max_touchdown_tilt_rad` (only while the IMU is valid)
* tip-over, which is independent of the IMU and the estimator: the raw GNSS antenna height is
  more than 2.5 m below its upright height on the pad for 3 consecutive fixes. That is 4 σ of
  the averaged GNSS vertical noise, and it means the vehicle lies over by more than about 60°.

## Estimation

`StateEstimator` is the seam: `reset()`, `update(SensorFrame, dt)`, `state() → NavState`
(CoM position and velocity, attitude, body rate, 1-σ uncertainties). Stage 2 can drop in a
full error-state EKF without touching guidance or control.

`CascadedEstimator` (stage 1):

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
* Known limits, left for stage 2: no gyro or accelerometer bias states (the configured
  instabilities are 1e-5 rad/s and 1e-4 m/s²), yaw is unobservable and uncontrolled (a
  single gimbal has no roll authority), and the ground is flat.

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
  case: 4.00 mrad at LAND_AT, 3.52–4.14 mrad through DIVERT at 8.0–18.2 kN, and
  3.98–4.13 mrad in TERMINAL_DESCENT at 9.3–11.5 kN. `AttitudeTest.TrimIsAnAngleSteadyAcrossTheThrottleRange`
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

  On the test plant, a hover with that torque lands 1.06 m off the pad without the trim and
  0.12 m off with it. Against hs-sim, `hover_dispersed` seeds 1–20 land 0.05 / 0.14 / 0.45 m from
  LP-1 (min / median / max), against 0.11 / 0.57 / 1.12 m without the trim; the largest
  airborne tilt rises from 1.61° to 2.13° because the body now leans by the trim angle
  (README "Results" has the full before/after tables and commands).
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
  The attitude loop then steers on the IMU-free estimate (see Estimation) with the normal
  gains and limits, plus the held trim, and the vehicle flies the ABORT descent and lands.
  Centring the gimbal for the whole descent is not enough: the 0.2 to 0.3° tilt at the
  moment of loss alone gives about 0.5 m/s of drift in a 12 s descent, and the test plant
  measured up to 2.25 m/s, outside the 0.5 m/s limit.

## FDIR

| Fault | Condition | Response |
|---|---|---|
| IMU_INVALID | `imu_valid` false or non-finite for 10 consecutive samples (`imu_persist_cycles`; see below) | abort if airborne; INFO IMU_DEGRADED; IMU-free estimate, see Control |
| GNSS_LOST | no new fix for > 1 s | abort if airborne (altimeter keeps the vertical channel) |
| ALTIMETER_INVALID | invalid below 80 m while airborne for 0.5 s | warning |
| ENGINE_PRESSURE | \|p/p_max − modelled throttle\| > 0.25 for 0.5 s, after ignition delay + 5τ | abort |
| ATTITUDE_LIMIT | tilt > 20° while airborne and the IMU is valid | abort |
| LOOP_OVERRUN | previous cycle over 10 ms | warning, clears after 1 s |
| LOCKSTEP_LOST | sim silent for 2 s | engine-off command, fault event, exit 4 |
| PROPELLANT_LOW | see the mode table | early DESCENT (latched) |

**IMU persistence: 10 samples (100 ms).** A single bad sample used to abort the mission.
Below the threshold, the estimator coasts and the gimbal is centred, so a short dropout costs
almost nothing. The worst case at full gimbal and hover thrust is α = 2.5 m × 11.8 kN ×
sin 7° / 3708 kg·m² ≈ 1 rad/s². A dead-reckoned attitude is then off by at most ½αt² = 0.3°
after 100 ms; with the gimbal centred, it is off by far less. That is well inside the 20°
attitude limit and the controller's margin. A longer window would leave a genuinely failed
IMU unflagged for longer. `FaultMonitorTest.ImuDropoutsShorterThanThePersistence...` and
`...RaisesAtThePersistenceThreshold...` cover both sides of the threshold.
`ClosedLoop.ShortImuDropoutsDoNotAbortTheMission` flies the whole mission with 1 to 9
sample dropouts every second.

## Configuration

* `config/vehicle.toml` (shared with the sim): read strictly. Every key is required, and
  unknown keys, wrong types and out-of-range values are rejected with the dotted key name.
* `config/site.toml` (shared with the sim and ground): the landing pads, read strictly with
  the checks of ICD §11.2. Its pads are the targets of `LAND_AT` and the positions `LAUNCH`
  accepts.
* `fsw/config/fsw.toml`: gains, guidance profile, `LAND_AT` guidance (`[divert]`), touchdown
  and fault thresholds, and executive timeouts. It is strict in the same way. The defaults in `config.hpp` mirror
  this file, and a test keeps the two in sync.

## Build, test, run

```sh
scripts/fsw.sh debug | release | asan     # configure, build, ctest
scripts/clang-tidy.sh                     # CI runs it; locally: pip install "clang-tidy==23.*"

# Fly against the real simulator (from the repo root)
hs-fsw --sequence config/sequences/hover_demo.toml &
cargo run --release -p hs-sim -- --pacing afap

# Or without Rust: the stand-in simulator built with the tests
fsw/tests/sil_smoke.sh $B/hs-fsw $B/tests/hs-fsw-fake-sim . 47100 --noise
```

`hs-fsw --help` lists the options: `--vehicle`, `--site` (default: `site.toml` next to the
vehicle file), `--nav` (default: `nav.toml` next to the vehicle file; checked at startup,
docs/nav.md section 9.2, though the stage-2 filter does not fly yet), `--config`, `--sequence`, `--port-base`,
`--handshake-timeout`, `--dry-run`, `--version`. Exit codes follow ICD §6.6. On exit,
hs-fsw prints a summary with the final mode, the timing percentiles and the link counters.

### Test map

| Area | Tests |
|---|---|
| Math | `Linalg.*` |
| Config | `VehicleConfig.*`, `FswConfig.*`: shared files load; unknown, missing, mistyped and out-of-range keys are rejected |
| Commands | `EventQueue.*`, `CommandArguments.*`, `CommandHandler.*` (order, nack, duplicate re-ack, stale, separate source spaces, QUEUE_FULL and retry), `CommandSequence.*` |
| Modes | `ModeMachineTest.*`: every transition, abort from every airborne mode by command and by fault, the full command matrix |
| Estimation | `AxisKalman.*`, `EstimatorTest.*`: static, gravity correction, gyro integration, constant vertical and horizontal acceleration, noisy, invalid IMU, altimeter gating |
| Control | `VerticalTest.*` (feedforward, shaped tracking with mass error, anti-windup, limits), `AttitudeTest.*` (recovery, tracking, gimbal limits, sign, gimbal trim: offset torque, settling, windup at the gimbal limit, freeze and reset), `Horizontal.*`, `Guidance.*`, `Touchdown.*` against small plant models |
| FDIR | `FaultMonitorTest.*`, `CycleStats.*` (the slowest cycle's MET, mode and planner units) |
| Powered-descent guidance | `GuidanceSocp.*` (solver), `GuidancePdg.*` (against the Clarabel reference, infeasible and invalid targets, determinism, work bound, timing, 300 random states), `GuidanceSearch.*` and `GuidanceDivert.*` (search against a scan, below-cone rules, ceiling), `GuidanceTracking.*` (closed-loop diverts) |
| Executive | `ExecutiveTest.*`: handshake statuses, duplicate hello, telemetry rate, duplicate, stale and gap frames, uplink ack and nack, CRC drop, shutdown and linger, handshake and lockstep timeouts |
| End to end | `ClosedLoop.*`, listed below. Also `UdpTransport.*`, `App.*`, `hs_fsw.sil_smoke` and `NoAllocation.*` (nominal, off-nominal and guidance) |

The `ClosedLoop.*` flights cover:
- nominal, sensor noise and wind
- operator abort and GNSS loss
- low propellant
- IMU loss in hover (6 cases, including model mismatch and an unmodelled torque)
- a constant offset torque, with and without the gimbal trim
- short IMU dropouts
- an engine failure that must not be reported LANDED
- 10 minutes on the pad, and mass tracking through the burn

Their bounds are about 2× the measured values, with lower bounds on the touchdown speed, so
a regression fails them.

The closed-loop harness (`fsw/tests/support/plant.hpp`) is a 6-DOF rigid body at 1 kHz.
It models the actuators from `vehicle.toml` (ignition delay, throttle lag and clamp,
gimbal servo lag with angle and rate limits), mass depletion, drag with wind, flat-ground
contact, and ICD-conformant sensors with optional seeded noise. It is a test fixture, not
the truth model; `hs-sim` is.
