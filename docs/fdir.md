# Stage 3: fault detection, isolation and recovery (FDIR)

| | |
|---|---|
| Status | Contract for stage 3: requirements, design and acceptance. This PR puts in place the interface (protocol 4), the configuration (vehicle schema 4, nav schema 3) and the measurement-management specification with its Python reference. The PRs of section 9 build the rest. |
| Related | [icd.md](icd.md) (packets, ports, modes), [messages.md](messages.md) (generated field tables), [nav.md](nav.md) section 12 (measurement management, normative for the order of operations), [sil.md](sil.md) (campaigns), [fsw/README.md](fsw/README.md) (stage-2 fault responses), [fsw/guidance.md](fsw/guidance.md) (the planner thread and its handoff, `PLANNER_OVERRUN`) |

Stage 2 flies one unit of each sensor and one flight-software process. A
receiver that jumps, an altimeter that reads long or an IMU that returns
garbage makes the navigation filter `INVALID`, and fsw aborts into the
fallback descent on its backup estimator (icd.md section 9.1). Stage 3 makes
the vehicle **fail-operational after the first fault**: the mission goes on,
to the target pad of `LAND_AT`. Where it can, it is also **fail-safe after a
second fault**: the vehicle lands within the touchdown limits, if not on the
target pad. Section 1.2 states where it cannot.

It gets there with three changes:

* **Redundant sensors.** Each sensor comes in three units, and the legs have
  touchdown switches. Measurement management (nav.md section 12) checks and
  compares the units, then fuses them before either estimator sees a sample.
* **Triplex flight software.** Three replicas of hs-fsw (channels A, B and C)
  run behind hs-voter, which votes their commands bit for bit.
* **A safe abort in every phase.** The fallback descent must touch down
  within the limits whatever phase it begins in. Stage 2 does not do this
  yet. Section 4 gives the mechanisms found and the fixes that remove them.

"Within the touchdown limits" means **at every contact**: the simulator's
`summary.json` reports each contact in `touchdowns` and their per-field
maxima in `touchdown_envelope`, and every judgement in this document reads
the envelope.

## 1. Fault model

### 1.1 Faults covered

| Class | Faults | Where they come from in SIL |
|---|---|---|
| Sensor unit | One unit of an IMU, GNSS receiver or altimeter delivers a wrong sample: non-finite or out of range, a step bias, a ramp, stuck, noisy, or no sample at all (dropout, loss) | hs-sim's per-unit sensor models (section 6.1) |
| Leg sensor | A touchdown switch closes spuriously, sticks closed, or sticks open | hs-sim's leg-switch model (section 6.2) |
| Common-mode sensor | Every receiver drifts together, as a reference error would make them. The stage-2 relay faults, which corrupt every unit alike | hs-sim (common drift); `hs-fsw-fault-relay` (section 6.6) |
| Flight-software channel | A replica crashes, hangs, or has a bit of its state flipped. A datagram between the voter and a replica is corrupted or lost | the replica's test port (`ReplicaInjectFault`); hs-voter's link hook (section 6.3) |

A **fault** is one of these events at one onset tick, lasting to the end of
the flight unless the catalogue says otherwise. **Two faults** are two such
events, in the same class or in different classes, at any two onsets.

### 1.2 Tolerance per phase

The phases are the flight modes of icd.md section 9. **Commit** is the
point after which fsw lands whatever happens (section 4.4): the gate height,
8 m, which is also where `TERMINAL_DESCENT` begins.

| Phase | First fault (sensor unit, leg, channel) | Second fault, same kind | Second fault, other kind |
|---|---|---|---|
| On the pad (`IDLE`, `ARMED`) | `LAUNCH` refused: launch needs every kind TRIPLEX, the GNSS calibration complete and every leg closed (`SENSORS_NOT_READY`); triplex needs three live channels | not flown | not flown |
| `ASCENT`, `HOVER` | isolated; the mission continues; `LAND_AT` accepted | DUPLEX: tie-break (receivers, altimeters); if it declines, the kind's `*_DISAGREE` fault (abort-class for IMU and GNSS) | as a first fault for that kind |
| `DIVERT` | isolated; the divert continues | as above. With one usable IMU or receiver left the divert is abandoned (`DIVERT → DESCENT`, `DIVERT_ABANDONED` reason 6, land where it is); with one altimeter left it continues | as a first fault |
| `DESCENT` above commit (the stage-1 descent; the descent after `DIVERT_ABANDONED`) | isolated; the descent continues | as `HOVER`, without a divert to abandon | as a first fault |
| `TERMINAL_DESCENT`, any descent below commit | isolated; the landing continues | the landing continues on the best source left (section 4.4) | as a first fault |
| `ABORT` (fallback descent) | isolated; the descent continues | as `TERMINAL_DESCENT` | as a first fault |
| Common-mode fault, any phase | no tolerance: the filter's gates and the monitors detect it; fsw aborts into the safe abort of section 4, or warns (a common GNSS drift, section 3.7) | n/a | n/a |
| Second channel fault | n/a | an omission (crash, hang) leaves one channel, which flies on. A replica halts itself on a non-finite state or command (section 5.5), which turns the commonest commission, a high-bit flip, into an omission. **A second commission that stays finite is not fail-safe**: between two live channels it is detected (`NO_MAJORITY`) and not resolved | n/a |

### 1.3 Out of scope

* **Actuator and propulsion faults**: engine, gimbal, throttle response,
  chamber-pressure sensor, propellant system. The stage-1 checks
  (`ENGINE_PRESSURE`, `PROPELLANT_LOW`) stay as they are.
* **Common-mode software faults.** Three replicas of one binary fail
  together on the same input. Triplex covers random hardware faults
  (crash, hang, bit flips), not design errors.
* **The voter itself.** hs-voter is a single process. It is kept small, with
  a `no_std` core that does no allocation and has no clock reads in the
  vote, so that it can be checked exhaustively. It is not replicated
  (section 5.1, "The voter's own crash or stall").
* **Simulator and ground faults.** Lockstep loss with hs-sim stays
  `LOCKSTEP_LOST`, and an uplink loss is handled as in stage 1.
* **Terrain.** The world is flat (icd.md section 1). Altimeters looking at
  different ground heights are not modelled; section 3.4 leaves margin for
  them.
* **Jamming or spoofing every receiver at once.** This is outside the
  common drift of section 3.7, which is detected but not tolerated. A
  receiver whose Doppler velocity follows a position ramp is in the same
  class (section 4.3).
* **More than two faults in one flight**, or two faults within one
  isolation latency of each other in the same kind.

## 2. Requirements

Each requirement is numbered and tied to the test that shows it. A test
named in *italics* was built by the PR of section 9 named in brackets.
Every one of them has merged (section 9.2) except the later voter PR of
FDIR-20; [SIL] is the SIL PR, which adds the per-push `sil-fdir` sample,
the weekly campaigns and the README's stage-3 metrics.

| Id | Requirement | Test |
|---|---|---|
| FDIR-1 | With measurement management off, the stage-2 flight is unchanged bit for bit: fsw, hs-nav and the Python reference read unit A only. | Two guards (nav.md section 12): the cross-check of `reference_vector.json` in every `nav-crosscheck` cell, and `test_mm_ref.py`'s management-off identity (`test_reference_vector_through_the_wire_layout`); the 62 CI `truth.csv` files compared byte for byte against `main` for this PR; fsw's `ManagementOff.IsTheStage2FilterBitForBit` (the managed filter with management off against `NavFilter` on the whole of `reference_vector.json`, bit for bit) [fsw nav]; *the hs-nav port replays the management-off vector too* [Rust nav] |
| FDIR-2 | Measurement management gives the same result in Python, Rust and C++, to the tolerance of the filter cross-check (nav.md section 8.3), with bit-identical events and health. | `test_mm_ref` against `reference_vector_mm.json` (every branch of section 12 taken, state and covariance to 8.3); fsw's `ManagementReference.EveryCaseMatchesTheReference` (every management record identical, the filter's records bit-identical; built with GCC and with Clang in CI) [fsw nav]; the hs-nav replay of the same vector [Rust nav]; the management cases of the `nav-crosscheck` cells' `--vector` (Python, Rust and C++ management records identical, byte for byte as it happens, and identical to the vector's; `--require-management rust --require-management cpp`) |
| FDIR-3 | Neither the filter nor fsw's backup estimator ever sees a sample that is not finite, out of range, out of sequence, or from an isolated unit. | `test_mm_ref` (the 1e300 sample and implausible isolation); fsw's `ClosedLoop.TheBackupReadsTheFusedFrame` (the backup's input is the fused frame: never a NaN sample nor an isolated unit's) and `ClosedLoop.ManagementExcludesTheAbsurdGyroSample` (the 1e300 rad/s sample, in one unit or all three) [fsw nav]; the flight computer's own checks read the fused frame too: `FusedFrame.*` (IMU A NaN, receiver A without a fix, altimeter A without a return low in the descent: no `IMU_INVALID`, `GNSS_LOST` or `ALTIMETER_INVALID`, a landing on target; unit A reading lying over in an abort's arrest cuts nothing) [fsw FDIR] |
| FDIR-4 | A fault-free flight isolates nothing and raises no stage-3 fault. In particular, no false isolation in any CI campaign, nor in the weekly fault-free control (1000 flights). | *`sil-fdir` gate on every CI campaign; weekly control campaign* [SIL] |
| FDIR-5 | A single sensor-unit fault of the catalogue (section 6.1), with an onset in any airborne phase, is isolated within the latency of section 6.1 or masked by the median. The mission then completes: `LAND_AT` lands on the target pad within the precision bounds and the touchdown limits. | *Catalogue cases in `sil-fdir` (per push, the phases of section 6) and the weekly Monte Carlo* [SIL] |
| FDIR-6 | Isolation is latched for the flight. Every isolation sends `SENSOR_ISOLATED` with its reason, kind and unit, and `SensorHealth` shows it from the next 10 Hz sample. | `test_mm_ref` (every reason); fsw's `SensorHealthValues.AreTheManagementRecordFieldForField` (the record field for field, `SENSOR_ISOLATED` with its value), `Readiness.AReceiverIsolatedByTheCalibrationRefusesLaunch` (`GNSS_CALIBRATED` then `SENSOR_ISOLATED`), `SensorHealthValues.CarryTheExcludedCountsAndTheMonitorFlags` (both non-zero), `Fdir.NavMonitorChangeWarnsOnSetAndInformsOnClear` [fsw FDIR] |
| FDIR-7 | With two receivers or two altimeters left and disagreeing, the tie-break of nav.md section 12.11 isolates the unit far from the filter once the other agrees with it clearly, and otherwise declines. While it declines nothing of that kind is fused (DUPLEX_DISAGREE). The kind's `*_DISAGREE` fault is raised only once DUPLEX_DISAGREE has lasted the tie-break's decision time, (`window` + `isolate` − 1) epochs at the kind's rate: 0.7 s for the receivers, under the 0.9 s of `GNSS_LOST` on the fused frame, and 0.14 s for the altimeters. A pair the tie-break settles raises nothing. `GNSS_DISAGREE` aborts, `ALTIMETER_DISAGREE` warns. Two disagreeing IMUs are `IMU_DISAGREE`, which aborts. The tie-break never isolates the healthy unit of the slow-ramp study. | `test_mm_ref` (tie-break isolation of altimeter B and receiver B; the slow-ramp case declines); `tools/nav/study_tie_break.py`: 0 wrong isolations in 20 seeds; fsw's `Fdir.TwoImusDisagreeingAbort` and `Fdir.TwoReceiversDisagreeingAbort` (the abort lands, after 0.7 s of DUPLEX_DISAGREE); `TieBreakFirst.*` (receiver B stepped or ramping in DIVERT: isolated, no `GNSS_DISAGREE`, `DIVERT_ABANDONED` 6, landed; stepped in TERMINAL_DESCENT: on target; an altimeter: no `ALTIMETER_DISAGREE`), `FaultMonitorTest.DisagreementsRaiseTheirKindsFault` [fsw FDIR] |
| FDIR-8 | With one usable unit left, or none with one of the kind isolated, `SENSOR_REDUNDANCY_LOW` is raised (none left with none isolated is the units' samples lost together, the kind's stage-2 fault). The IMUs and receivers count at every height; the altimeters only on the ground and, airborne, below `altimeter_check_below_m` (80 m), where they are expected to return. It blocks `LAUNCH` and `LAND_AT`. A running divert is abandoned (`DIVERT_ABANDONED` reason 6) when the kind is IMU or GNSS, and only then. Every other phase continues. | fsw's `Fdir.OneReceiverLeftInDivertAbandonsIt` and `Fdir.OneImuLeftInDivertAbandonsIt` (reason 6), `Fdir.OneAltimeterLeftInDivertContinues`, `Fdir.TheAltimetersCountOnlyBelowTheirCheckHeight` and `Fdir.TheReceiversCountAboveTheAltimeterCheckHeight` (`altimeter_check_below_m`), `Readiness.OneReceiverLeftOnThePadIsRedundancyLow` (`LAUNCH` refused, cleared when the units come back), `LandAt.RefusedOnANavMonitorFlagAndOnLowRedundancy`, `FaultMonitorTest.RedundancyLow*` (cleared 0.5 s after the units return), `FaultMonitorTest.ImusAndReceiversCountAtEveryHeight` [fsw FDIR] |
| FDIR-9 | `LAUNCH` is refused with `SENSORS_NOT_READY` unless every kind is TRIPLEX, the GNSS calibration is complete and every leg sensor reads closed. A receiver whose calibration offset is beyond `calibration_limit_m` is isolated on the pad. | `test_mm_ref` (the latency case isolates receiver B by CALIBRATION); fsw's `Readiness.*` (values 1 and 2, the calibration isolation, the sequenced `LAUNCH` that is refused rather than waited for); value 3, the legs, with the leg disqualification [fsw FDIR] |
| FDIR-10 | The filter monitors (nav.md section 12.8) warn and never change the estimate. A GNSS drift of 0.05 m/s common to all receivers sets monitor bit 0 within 50 s of its onset, and `LAND_AT` is refused from then on. Until then the landing error it causes, measured from where the same flight lands without the drift (same seed, mission and configuration), is at most 0.3 × the drift accumulated since onset (section 3.7). | `study_tie_break.py --c1` (5 seeds: bit 0 after 39.5 to 47.9 s; 21 to 27 % of the drift in the position); *C1 in `sil-fdir`* [SIL]; the weekly drift campaign (100 dispersed flights): **not met at its edge**, 56 of the 58 flights at ≥ 0.05 m/s set bit 0 within 50 s, 2 late (0.051 m/s at 51.2 s, 0.054 m/s at 52.9 s), all 100 safe; the requirement and the monitor are unchanged, the way out is open in [#42](https://github.com/SungHyunC/hoverslam/issues/42). The second clause **met**: `scripts/drift-twins.sh` (all 100 flights, as in run 48340606695, each against its fault-free twin) gives 0.241 to 0.252 of the drift, largest 0.252 (flight 20). Measured from the pad instead, the largest is 0.340 (flight 65, 11 of 100 above 0.3): that measure also holds the landing error the flight has without the drift, 0.12 to 0.31 m in those 11 (0.03 to 0.33 m over the 100 twins) |
| FDIR-11 | The engine is not cut on the height estimate alone: every cut needs two independent pieces of evidence, the stage-2 confirmation and one closed leg, or two closed legs and the stalled descent (F3) or a stopped descent (section 3.8). A sustained under-read of one or all altimeters never ends in `LANDED` above the ground: issue #18's case touches down within the limits or ends in `HARD_IMPACT`, never in a silent `LANDED`. | `TouchdownJudgeTest` (`test_legs.cpp`); `ClosedLoop.EstimateArrestedInTheAirDoesNotCutTheEngine`, `ClosedLoop.ALightContactOnOneLegLandsAtOnce`, `ClosedLoop.AltimeterUnderReadTouchesDownOnTheLegs`, `ClosedLoop.EstimateReadingLowNearTheGroundTouchesDownOnTheLegs`, `LandAt.AltimeterUnderReadInTerminalDescentTouchesDownOnTheLegs`; SIL `sil_faults.py --cases altimeter-under-read` (CI `sil-faults`); *catalogue case S11* (`sil-fdir`) |
| FDIR-12 | A leg closure shorter than the debounce time changes nothing. A leg sensor stuck closed in flight is disqualified before the touchdown zone; until then a switch closed above the zone, or since the pad, never counts towards touchdown. One closure in the zone cuts nothing without the estimate's confirmation. One stuck open does not delay the engine cut beyond the touchdown limits. | `LegSensorsTest`, `TouchdownJudgeTest.ALegStuckClosedFromThePadOrAboveTheZoneDoesNotCount`, `TouchdownJudgeTest.ASingleClosureWithTheEstimateNotDownDoesNotCut`, `ClosedLoop.TwoWorkingLegsConfirmTheTouchdown`, `ClosedLoop.OneSwitchClosedWhileLeaningInTheAirIsNoCut`, `ClosedLoop.OneSwitchClosedInAFastDescentIsNoCut`, `LegSensors.OpenOnThePadIsDisqualifiedAndRefusesLaunch`, `LegSensors.StuckClosedInFlightIsDisqualifiedAndTheFlightLands`, `LegSensors.AClosureShorterThanTheDebounceChangesNothing`, `LegSensors.ManagementOffDisqualifiesNothing`, `LegSensors.StuckClosedWaitsTheDelayAfterLiftoff`, `LegSensors.AClosureAboveTheZoneIsStuckClosed`, `LegSensors.StuckClosedIsJudgedOnlyAirborne`, `LegSensors.OpenOnThePadIsJudgedInArmed`, `LegSensors.ADisqualifiedLegRefusesLaunchOnceClosedAgain`, `LegSensors.TheDisqualificationOutlivesTheFlight` (`test_fdir.cpp`); *catalogue cases L1-L5* (`sil-fdir`) |
| FDIR-13 | An abort-class fault (stage-2 relay faults, `*_DISAGREE`, `NAV_INVALID`), with an onset in any airborne phase, ends in a touchdown within the limits at every contact. **Gate:** on the 1000-flight relay-fault campaign, the Clopper-Pearson one-sided 95 % lower bound on the safe fraction is at least **98.0 %**. It fails at the 13th unsafe flight. Stage 2 has 896 of 1000 (87.87 %, #26's relay baseline, flown on #29); with the safe abort's three fixes, 1000 of 1000 (99.70 %) on stage 2's draw. The gate is on (#30 and #26 merged; this PR's stage-3 relay campaign, onsets phase-first, the first second of `ASCENT` included): 1000 of 1000 safe (577 on target, 423 elsewhere), bound 99.70 %, weekly run 48340606695. | *Relay-fault Monte Carlo* [#30, #26, SIL]; per push: *R6 and R2 (z −8 m) in `DIVERT`, R3 in `TERMINAL_DESCENT`, seeds 1-3* [#30 in `sil-faults`, then SIL in `sil-fdir`] |
| FDIR-14 | Below the commit height, no fault changes the vertical profile. The landing continues on the best source left. | The existing bumpless `ABORT` restart (section 4.4; 362 of 362 `TERMINAL_DESCENT` onsets landed in #30's investigation); the lower-height rule's bound: `AbortHeightRule.JustBelowTheCommitHeightADisagreementChangesNothing`, `AbortHeightRule.OnceCommittedTheOffsetIsFrozen`, `AbortHeightRule.JustAboveTheCommitHeightTheSourceMaySwitch` (`test_abort_height.cpp`), `AbortHeight.BelowTheCommitHeightADisagreementLeavesTheHeightSource`, `AbortHeight.AnAbortFromDescentCarriesTheRuleOver` (`test_fdir.cpp`); SIL `sil_faults.py --cases terminal-altimeter-plus-8m` (R3 in `TERMINAL_DESCENT`, per push); *catalogue cases with an onset below commit* [SIL] |
| FDIR-15 | A fault-free triplex flight is the simplex flight bit for bit (identical `truth.csv`). Every vote is UNANIMOUS, and the three replicas' downlinks are byte-identical: no host measurement enters the voted state or the telemetry (section 5.3). | *`sil-triplex`* [voter] |
| FDIR-16 | A single channel fault (crash, hang, bit flip in any region, a corrupted or lost datagram) at any tick is isolated within the latency of section 6.3. A corrupted or lost datagram is recovered by retransmission instead, and a flipped word that is overwritten before the hash has no effect. Either way, the flight's `truth.csv` is identical to the fault-free flight's. | *`sil-triplex` channel cases, weekly triplex campaign* [voter] |
| FDIR-17 | After one channel is isolated, the loss of a second (omission, or a self-halt on a non-finite value) leaves one channel flying, with `truth.csv` still identical. A finite commission between the two left is reported as `NO_MAJORITY`. | *`sil-triplex`* [voter] |
| FDIR-18 | A healthy replica never reaches the as-fast-as-possible omission timeout (5 s). In every CI triplex run as fast as possible, its answer time without the planner wait stays below 100 ms, and its planner wait (`planner_wait_max_us`) below 1 s. #29 measured at most 165 ms at a load of about 15, which leaves 6 times that margin, and the timeout is 5 times the 1 s bound. In real time, every vote is forwarded by its deadline except host overruns, which are counted and isolate nobody, and a fault-free flight lands with no channel isolated. | `VoterStatus` gates in `sil-triplex` (afap); RT, the fault-free real-time flight of `sil-triplex`: the landing, no channel isolated, no omission, downlinks identical, with its answer times, deadline misses and host overruns reported, not gated; X7 [voter] |
| FDIR-19 | A ground command reaches every replica at the same apply tick. The ground receives exactly one ack per command. | *Voter command test, with a dropped stamp* [voter] |
| FDIR-20 | A restarted channel re-integrated by replay rejoins with a state digest equal to the majority's, and the vote stays UNANIMOUS afterwards. | **Open, not verified.** hs-voter has no `--rejoin` yet, so X6 is not flown and the `[rejoin]` keys are reserved (5.8). *Rejoin case X6* [a later voter PR] |
| FDIR-21 | The ground sees one telemetry stream, with no duplicates and no gap when a channel is isolated, and `VoterStatus` at 10 Hz in triplex. | *Ground test; X1 at a tick with partial telemetry* [voter, ground] |
| FDIR-22 | The stage-2 relay faults stay as regression cases: in `HOVER` they keep their stage-2 outcome (`sil-faults`). | `sil-faults` (unchanged in this PR) |
| FDIR-23 | Acceptance: on the weekly sensor-fault Monte Carlo (3000 flights, one random airborne fault each, section 7), the Clopper-Pearson one-sided 95 % lower bound on the safe fraction is at least 99 %. | *Weekly Monte Carlo* [SIL] |
| FDIR-24 | Two faults (S13, S14, and two single faults drawn in turn): on the weekly second-fault campaign (300 flights), the bound is at least 97.0 %, that is at most 3 unsafe flights. | *Weekly second-fault campaign* [SIL] |

## 3. Sensor redundancy and measurement management

### 3.1 The sensor set

Every redundant kind has three units, A, B and C, of the same part
(`vehicle.toml` `[sensors.*]`). Each kind's specification (noise, bias,
range) is one value. What differs per unit is a list with unit A first:

| Kind | Units | Per unit | Placement |
|---|---|---|---|
| IMU | 3 | `mount_body_m`, `misalignment_rad` | avionics plate. Unit A at the nominal CoM as in stage 2; B and C 5 cm away, 120° apart |
| GNSS receiver | 3, separate antennas | `antenna_body_m`, `latency_s` | upper stage. Antenna A on the axis as in stage 2; B and C 0.4 m off the axis, 120° apart, 0.2 m lower |
| Laser altimeter | 3 | `mount_body_m` | base. Altimeter A on the axis as in stage 2; B and C 0.3 m off the axis, 120° apart |
| Touchdown switch | one per leg | (none) | one per leg of the `[geometry]` leg layout, referred to by leg index |

Units sit apart so that one local cause cannot reach all three: a shock, a
connector, multipath at one antenna, or debris under one beam. The receivers
use separate antennas and are compared after the lever arm is removed
(nav.md section 12.5). Their common error sources (the satellite geometry,
the reference) remain common: see section 3.7.

The **`SensorFrame`** (protocol 4, icd.md section 6.2) carries every unit
unit-major (unit `u`, axis `i` at index `3u + i`), with each unit's valid
flag, sample count and measurement time, and the leg switches as
`leg_contact`, one entry per leg of the layout (up to 8).

### 3.2 What the simulator provides

hs-sim simulates every unit of every kind on its own (docs/sim/models.md,
"Sensors"). Each unit has:

* its own noise stream, turn-on bias and bias random walk;
* its own mount, calibrated misalignment, antenna lever arm and latency
  (`vehicle.toml` `[sensors.*]`, one entry per unit), with the dispersed
  scenarios drawing each receiver's and altimeter's bias and a residual
  misalignment of IMUs B and C.

The CoM-offset dispersion moves every mount by `−c`, the IMU mounts
included, so the offsets `d_u` between units that management uses (nav.md
section 12.3) do not change with it. The leg switches are real: a leg's
switch reads closed while that leg is compressed by more than
`[sensors.legs] closure_compression_m`.

Unit A is pinned to stage 2: it draws from the streams the single sensor of
stage 2 drew from and sits where it sat. With management off, every flight
reads unit A only and is the stage-2 flight (FDIR-1); `sim/tests/unit_a.rs`
pins unit A's samples.

The faults of section 6 are injected by the scenario's `[[faults]]` table,
or by `hs-sim --faults <file>`, which appends one: the per-unit faults of
section 6.1, the leg-switch faults of section 6.2 and the common drift of
section 6.4. docs/sim/models.md, "Sensor faults", gives the keys, and
`sim/scenarios/faults/` holds the catalogue's cases.

### 3.3 Validity and calibration

Each unit's sample is classified first (nav.md section 12.2):

* **no sample** (the unit's valid flag is off, or its count did not move):
  not a sample of it. Whether it takes part in its kind's epoch is decided
  by the epoch (nav.md section 12.10). It is never isolated for it;
* **implausible** (not finite, beyond its range by more than the margin
  below, or out of sequence): excluded, and isolated after
  `implausible_isolate_*` consecutive samples;
* **plausible**: offered to the epoch and compared.

**Ranges with a margin.** A finite value is implausible only beyond the
part's range (`gyro_range_radps`, `accel_range_mps2`, `position_range_m`,
`velocity_range_mps`, `max_range_m`) by more than 6 × (its noise sigma +
its bias sigma). A healthy unit at the edge of its range must never count
towards isolation, and a gross value (a stuck word, 1e300) still does. The
altimeter, for example, accepts −0.24 m to 100.24 m. The 1e300 rad/s gyro
sample that turns the stage-2 filter into NaN (icd.md section 9.1) is
excluded in its own frame.

**Calibration.** The IMUs' misalignments are calibrated values in
vehicle.toml, applied before comparison. The residual misalignment between
two units after that calibration is up to 2 mrad
(`imu_management.set_change_misalignment_rad`), used in section 3.4 and
in the bias widening when the set changes (nav.md section 12.7). The
receivers' relative biases are calibrated on the pad: 20 stationary fused
epochs with all three receivers (2 s), each receiver's mean offset from the
median (nav.md section 12.5). A receiver whose offset exceeds
`calibration_limit_m` (2, 2, 3.5 m: about 5 σ of the difference of two
receiver biases) is isolated with reason CALIBRATION. Then the kind is no
longer TRIPLEX, and `LAUNCH` is refused. The altimeters are not calibrated
against each other: their bias spread (0.02 m) is small against the
threshold.

### 3.4 Cross-comparison thresholds

Each pair of units is compared on the mean of its difference over a window
(nav.md section 12.4). A pair **miscompares** when a component of that mean
exceeds its threshold. A unit is the odd one out when both of its pairs
miscompare and the third pair does not. It is isolated after the
persistence count.

Receivers and altimeters are compared **at the same measurement time**: an
epoch takes the samples measured at one time `τ`, whatever frame they
arrived in (nav.md section 12.10). A latency difference between two
receivers therefore adds no error term, even in a divert at 7 m/s. A unit
whose samples arrive later than the kind's timeout (60 ms for GNSS) takes
part in no epoch and stops counting as usable.

Each threshold is the sum of the error terms that a healthy pair can show:

* the deterministic terms, at their worst case;
* the noise of the window mean of the difference, with a margin.

The noise is `σ_d = √2 · σ / √W`, with `σ` the per-sample noise and `W` the
window. Then `θ = deterministic + k · σ_d`.

| Kind, component | σ per sample | W | σ_d | Deterministic terms (worst case) | θ (nav.toml) | Margin over the deterministic terms |
|---|---|---|---|---|---|---|
| IMU specific force | 0.01 m/s² (1e-3 m/s²/√Hz at 100 Hz) | 10 | 0.0045 m/s² | 2 mrad residual misalignment × 20 m/s² = 0.040; lever arm with the estimated angular acceleration ≤ 0.001; bias difference 1.4e-4 | 0.08 m/s² | 8.7 σ_d |
| IMU angular rate | 1e-3 rad/s | 10 | 4.5e-4 rad/s | 2 mrad × 1 rad/s = 0.002 | 0.005 rad/s | 6.7 σ_d |
| GNSS position E, N | 0.5 m | 5 | 0.32 m | calibration residual 0.16; lever arm with the attitude error ≤ 0.02 | 3.0 m | 8.9 σ_d |
| GNSS position U | 1.0 m | 5 | 0.63 m | calibration residual 0.32 | 6.0 m | 9.0 σ_d |
| GNSS velocity | 0.05 m/s | 5 | 0.032 m/s | lever arm `ω̂ × d` with the fused rate ≤ 0.001 | 0.3 m/s | 9.4 σ_d |
| Altimeter | 0.02 m | 10 | 0.0089 m | bias difference, 3 σ = 0.085; tilt compensation with a 0.02 rad attitude error over 0.3 m = 0.006 | 0.25 m | 18 σ_d |

**False alarms.** With the simulated white noise the tightest test is the
gyro's, at 6.7 σ_d. One component exceeds it by noise with probability
about 1e-11 per test. A flight of 120 s runs about 2.2e5 IMU epochs, each
with three pairs of three components, so about 2e-5 of flights see one IMU
pair miscompare once. A false isolation needs more: both pairs of the same
unit in the same window, for 5 windows in a row. That is many orders of
magnitude rarer. Every other kind has at least 8.7 σ_d, below 1e-17 per
test, and a false isolation rate below 1e-12 per flight.

The margins are wide on purpose. Real receivers have errors correlated over
seconds (multipath), which a 0.5 s window does not average. With no
averaging at all the GNSS margin falls to `3.0 / (0.5 √2)` = 4.2 σ per
test. The thresholds would be derived again from a real receiver's measured
error correlation; for the simulated parts they hold. A tight threshold
gains little anyway, because the median already masks a single
sub-threshold fault (below).

**Smallest fault detected.** This is a step in one unit for which **one
pair test** miscompares with at least 99 % probability: θ + the
deterministic terms + 2.33 σ_d. Isolation needs both pairs of the unit and
`isolate_*` windows in a row, so near these sizes the isolation probability
is lower. At 1.5 times these sizes it is effectively certain.

| Kind | Smallest step one pair test catches | Larger steps: latency from onset |
|---|---|---|
| IMU specific force | 0.13 m/s² on one axis | `ceil(0.8 / step)` + 4 frames: 60 ms for 0.5 m/s², 140 ms at most |
| IMU angular rate | 0.008 rad/s | likewise with `0.05 / step` |
| GNSS position | 3.9 m E or N, 7.8 m U | a 15 m step: 4 epochs, 0.3 to 0.4 s |
| GNSS velocity | 0.37 m/s | above 1.5 m/s one epoch's difference fills the window mean: 3 epochs; smaller steps up to 7 epochs |
| Altimeter | 0.36 m | an 8 m step: 5 samples, 0.05 s; the 0.4 m under-read of #18: 11 samples, 0.11 s |

**Why a fault below the threshold does no harm.** While three units take
part, the fused value is their per-component median. One wrong unit moves
the median by at most the spread of the two healthy units, which is noise.
An undetected single fault therefore does not reach the filter. Isolation
matters for the next fault: once a unit is isolated, the kind fuses the
mean of two, and the two-left rules of section 3.6 apply.

With three live receivers or altimeters of which only two take part in an
epoch (one missed it), a miscompare between those two withholds that
kind's fusion for the epoch: there is no majority to choose (nav.md
section 12.4, step 6). The missing unit's pending isolation holds and
neither clears nor advances.

**IMU_DISAGREE.** The IMUs have no tie-break, because nothing independent
measures specific force at 100 Hz. With two IMUs left, a miscompare is
`IMU_DISAGREE`: fsw raises it, and it is abort-class. The fused value stays
their mean, so the fault's effect is halved, until the abort (section 4)
lands the vehicle.

### 3.5 Persistence, isolation, fusion and the set change

| Kind | Window | Persistence (odd one out, tie-break) | Implausible persistence |
|---|---|---|---|
| IMU | 10 frames (0.1 s) | 5 frames | 3 frames |
| GNSS | 5 epochs (0.5 s) | 3 epochs | 3 fixes |
| Altimeter | 10 samples (0.1 s) | 5 samples | 3 samples |

Isolation is latched for the flight. There is no recovery: a unit that
was wrong once is not trusted again in the same flight.

Fusion takes the median of three, the mean of two, or the one unit left.
When the set changes, the fused measurement's bias steps. The filter keeps
its bias states and widens their variance by the part's bias spread, and
for the IMU also by the residual misalignment times g (nav.md section
12.7), so the step is absorbed within a few updates rather than tripping
the innovation gates. `sil-fdir` checks the filter's NEES over the 2 s
after every IMU isolation (section 7.1).

### 3.6 Two left and one left

**Two left (DUPLEX).** The pair is still compared. A miscompare that
persists cannot be resolved by majority:

* GNSS and altimeter: the **tie-break** (nav.md section 12.11) asks the
  filter, which fuses neither unit alone. It propagates the filter to the
  epoch's measurement time and takes each unit's residual against it with
  the full innovation covariance `S = H P Hᵀ + R`. The residuals are
  averaged over the window. The far unit is isolated (TIE_BREAK) when it is
  beyond the gate **and** the near unit is within `tie_break_separation` ×
  the gate (0.25), for the persistence count. Otherwise the tie-break
  declines, and the kind is DUPLEX_DISAGREE: nothing of it is fused while
  that lasts. The kind's fault waits for the tie-break: it is raised only
  when DUPLEX_DISAGREE outlasts the longest the tie-break takes to decide a
  step, (`window` + `isolate` − 1) epochs (nav.md section 12.11). That is
  0.7 s for the receivers, still under the outage response on the fused
  frame (`GNSS_LOST`, 0.9 s after the last fused fix), and 0.14 s for the
  altimeters. A second fault the tie-break settles is an isolation, not a
  disagreement. The separation makes a filter that has followed the mean of
  the two (a slow drift it absorbed) decline instead of picking the healthy
  unit. In the slow-ramp study (a receiver ramping at 0.1 m/s as the second
  fault, 20 seeds) it isolated the ramping receiver in all 20, 33 to 50 s
  after the ramp began, and the healthy one in none.
  * `GNSS_DISAGREE` aborts, because without fused GNSS the filter goes
    DEGRADED and the receivers cannot be trusted for the landing.
  * `ALTIMETER_DISAGREE` warns: the filter flies on GNSS and the IMU as it
    does above the altimeter's range, and the touchdown waits for the legs
    (section 3.8).
* IMU: no tie-break (section 3.4). `IMU_DISAGREE` aborts.

The DISAGREE faults are evaluated in every mode, `LANDED` included. That is
harmless and kept: the abort they call for applies only in an airborne phase
(section 4.2), and on the ground they only refuse `LAUNCH`, which a set that
cannot agree should. A touchdown jolt that splits a pair for a moment clears
0.5 s after the pair agrees again.

**One left (SIMPLEX).** A single unit is trusted alone. It has no
comparison, only its validity checks and the filter's gates. Isolating it on
the filter's word alone would turn a filter fault into a sensor loss.
`SENSOR_REDUNDANCY_LOW` is raised. Its effects:

* `LAUNCH` and `LAND_AT` are refused;
* a running divert is abandoned (`DIVERT → DESCENT`, `DIVERT_ABANDONED`
  reason 6, land where it is) when the kind is IMU or GNSS. One altimeter
  left does not abandon it: the terminal descent has the legs;
* other phases continue.

**Usable** is decided by participation (nav.md section 12.1): a live unit
is usable while it took part in at least one of its kind's last `W` epochs.
A unit that stops delivering, or whose samples always arrive too late for
their epoch, is counted out of the redundancy after one window without
being isolated. The fault clears 0.5 s after the unit comes back. The
altimeters count only where they are expected to return: on the ground,
and airborne below `altimeter_check_below_m` (80 m), so a climb past their
range is no loss of redundancy; the IMUs and receivers count at every
height.
`SensorHealth.set_status` reports the usable units.

**None left.** The kind's stage-2 faults apply: `IMU_INVALID`, `GNSS_LOST`
or `ALTIMETER_INVALID`, with their stage-2 responses. If one of the kind is
isolated, `SENSOR_REDUNDANCY_LOW` is raised as well (and its effects
apply): the set has lost a unit for good. If none is, the units have lost
their samples together (the altimeters out of range, an outage) and only
the stage-2 fault applies; they count again when they return.

### 3.7 Filter monitors and launch readiness

The monitors of nav.md section 12.8 watch the filter itself:

* the bias estimates `b_p` and `b_h` against 5 σ of their prior;
* the windowed innovation statistics of the GNSS and altimeter updates.

**The `|b_p|` monitor stays a warning.** Voted receivers remove a single
receiver's fault, but not a drift common to all three: such a drift is
caused by the reference or by the satellite geometry. It passes every
cross-comparison, and the filter, which has no other horizontal reference,
takes it into `b_p` or into the position. Aborting would not help, because
the abort flies on the same receivers. So the monitor sets bit 0
(`NAV_MONITOR`, `NAV_MONITOR_CHANGE`) and refuses `LAND_AT`, but a divert
already running continues. `NAV_MONITOR` is raised with the flags (their
windows already persist) and cleared 0.5 s after they have all cleared, so
that a statistic at its limit neither chatters nor opens `LAND_AT` for a
frame; `NAV_MONITOR_CHANGE` reports every change of the flags. Near the ground the altimeters set the height,
so a vertical common drift does not reach the touchdown.

**What a common drift does (measured, catalogue case C1).** In the Python
reference with a hover truth, a 0.05 m/s east drift of every receiver
(5 seeds, `study_tie_break.py --c1`):

* `b_p` takes about 70 % of the drift and the position estimate the rest.
  70 s into the flight, 3.05 m of drift had moved `b_p,E` by 1.98 to 2.29 m
  and the position estimate by 0.65 to 0.83 m (21 to 27 %);
* bit 0 sets once `|b_p,E|` passes 1.5 m: 39.5 to 47.9 s after the onset.

A precision flight lasts about 35 s, so a drift that begins in flight is
usually not flagged before touchdown. The landing point moves by the
position error: about **0.3 × the drift rate × the time since onset**,
0.3 m for this drift over a 20 s divert, measured from where the same flight
would land without the drift. That is the residual risk of the
design. FDIR-10 bounds it, and `sil-fdir` flies C1 per push.

**Launch readiness** (`SENSORS_NOT_READY`, value the first failed check):

1. every kind is TRIPLEX;
2. the GNSS calibration is complete;
3. every leg sensor reads closed on the pad (and none is disqualified).

The checks apply only with management on; with it off they are skipped, as
in stage 2.

### 3.8 Leg touchdown sensors

One switch per leg, in the order of the leg layout. A switch reads closed
while its leg is compressed by more than `closure_compression_m` (2 mm; a
leg on the pad is compressed by about 10 mm). The modelled faults are:

* **spurious closure**: closed for a short time while the leg is unloaded;
* **stuck closed**;
* **stuck open**.

**When fsw trusts a switch.** A switch is used only after a debounce: closed
for `[legs] debounce_cycles` consecutive cycles (5, 50 ms).
`legs_closed` in `SensorHealth` counts the debounced closed legs among those
not disqualified. A leg is **disqualified** for the rest of the flight
(`LEG_SENSOR_FAULT`, value the disqualified legs as bits):

* **OPEN_ON_PAD**: it reads open on the pad (`IDLE` or `ARMED`) before
  `LAUNCH`. This also refuses the `LAUNCH` (management on only, as below).
* **STUCK_CLOSED**: it reads closed (debounced) while the estimated base
  height is above `stuck_closed_height_m` (1 m), in an airborne mode, more
  than `stuck_closed_after_liftoff_s` (2 s) after liftoff.

A disqualification also sends `SENSOR_ISOLATED` with kind 4 (leg), the leg
index as the unit and the reason, as for the other sensors.

A spurious closure shorter than the debounce changes nothing.

A disqualification is never cleared: it holds after `LANDED`, and every
later `LAUNCH` is refused with `SENSORS_NOT_READY` 3 until fsw restarts,
even with every switch reading closed again
(`LegSensors.TheDisqualificationOutlivesTheFlight`).

The disqualification applies only with management on; with it off it is
skipped, as the launch checks are (section 3.7), and the flight is the
stage-2 flight (FDIR-1). The touchdown judgement below runs either way.

**Touchdown with legs** (the #18 fix, built by the touchdown PR:
`LegSensors` and `TouchdownJudge`, `fsw/src/legs.cpp`). Every engine cut in
a descending mode needs two independent pieces of evidence. A **closed
leg** is a switch that is debounced closed, qualified, and has read open at
least once since `LAUNCH`, with the estimated base height below
`stuck_closed_height_m` (1 m). Two kinds of leg are **excluded**:

* a switch closed throughout, from the pad on, never counts, whether or not
  it is disqualified yet;
* a switch that becomes debounced closed while the estimated base height is
  at or above `stuck_closed_height_m` neither counts nor is available until
  it reads open again, wherever the estimate goes meanwhile. A switch stuck
  closed in flight, or legs that closed under an estimate biased high by
  more than a metre, then do not cut the engine before the FDIR has
  disqualified them (STUCK_CLOSED).

While the legs are in use (at least `legs_required` legs neither
disqualified nor excluded), the touchdown is confirmed on one of these:

* **the estimate route**: the stage-2 confirmation (estimated base height
  below `touchdown.height_m`, |vz| below `touchdown.speed_mps`, for
  `confirm_cycles`) and **one** closed leg (a fixed rule,
  `TouchdownJudge::kEstimateLegs`, not a key);
* **the routes that do not trust the estimate**, each with
  `legs_required` (2) closed legs:
  * the stalled-descent confirmation (section 4.2, F3);
  * the descent stopped (|vz| below `touchdown.speed_mps` for
    `confirm_cycles`) with the estimate still higher, the reverse case
    below.

This keeps the two reasons for two legs:

* **A single stuck switch cannot cut the engine.** A leg stuck closed above
  1 m is excluded. A spurious closure in the last metre still needs the
  estimate to say down.
* **#18's under-read cannot cut the engine.** It reads the vehicle down in
  the air, and no leg is closed there.

The estimate route needs only one leg because a second switch need not
close while the engine still carries the weight. At first contact the
throttle is 0.50 to 0.52, so the floor (0.4) carries about 77 % of the
landing weight. A first contact that rocks the vehicle onto
one leg leaves the other feet touching with less than the switches' 2 mm of
compression, and the vehicle bounces. With two legs required on this route,
15 of 1000 `precision_nominal` flights and 1 of 1000
`precision_relay_faults` flights waited 0.7 to 1.5 s on one leg. Each
bounced, with a second contact at 0.19 to 0.25 m/s lateral, and raised
`TOUCHDOWN_DISAGREE`, losing *on target*. With one leg they land as main
does, about 80 ms after contact. The bounce remains on the routes that need
two legs: `terminal-altimeter-plus-30cm` seed 3 (estimate high, so the
estimate route is off) waits 1163 ms on one leg and re-contacts at
0.158 m/s lateral, inside FDIR-12's bound and faster than main's 2090 ms.

F3 stands in for the legs, on its own, in two cases: fewer than
`legs_required` legs remain available, or the legs have disagreed with the
estimate (next paragraph), which is how four switches stuck open (L4)
still end in a touchdown. F3 is the independent contact cue: the vehicle
has stopped while the height reference runs away below it and the thrust
has fallen short of the weight by more than a vehicle in the air could
absorb, which no estimate error alone produces. The
specific-force contact cue this section first named is not built: no
campaign yet supports a spike threshold that a 0.5 m/s contact on the leg
springs clears and the vertical loop's own transients do not.

| Legs | The touchdown is confirmed on |
|---|---|
| in use, agreeing with the estimate | stage-2 and one closed leg; or two closed legs and (F3 or the descent stopped) |
| in use, after `TOUCHDOWN_DISAGREE` | as above, or F3 alone |
| fewer than `legs_required` available | F3 alone |

**F3 at every landing mass.** #30's F3 tested the thrust cycle by cycle
against 0.94 of the weight. Below about 868 kg (68 kg of propellant) the
throttle floor's 8 kN is over 0.94 of the weight, so on a light vehicle F3
never confirmed on the ground. Where F3 decides alone, that left the engine
burning on the ground until the propellant ran out: L4 on a
`PROPELLANT_LOW` descent (contact with 49 kg), or legs excluded under an
estimate high at contact. F3 now integrates the deficit: over a window of
at least `stall_time_s` in which the geometric conditions hold, the
integral of g − thrust/mass must reach `stall_thrust_margin` × g0 ×
`stall_time_s` (0.59 m/s). On the ground at the floor that takes
0.59 / (g0 − 8000/m): 1.0 s at 68 kg of propellant, 1.7 s at 49 kg, 2.5 s
at 40 kg (the reserve) and 3.8 s at 35 kg, the floor burning 3.3 kg/s
meanwhile. In closed loop, counting the disagreement's 0.5 s and the
throttle's descent to the floor, L4 on the `PROPELLANT_LOW` descent lands
2.87 s after contact with 39.9 kg left, and the legs excluded under an
estimate 1.2 m high 2.46 s after contact
(`ClosedLoop.SwitchesStuckOpenOnALowPropellantDescentTouchDown`,
`ClosedLoop.LegsExcludedUnderAnEstimateHighTouchDownOnALightVehicle`). Above
868 kg nothing changes: #30's rule is the case of a constant deficit, and
L4 with 78 and 91 kg lands 1.97 s after contact as before.

**The limit: the floor itself.** Analytically, at the floor from the
contact on, below about 34 kg of propellant at contact the floor's burn
brings the weight down to the floor's thrust (815.8 kg, 15.8 kg of
propellant) before the deficit is gathered. In closed loop the deficit
gathers only once the reference has run 0.5 m below the estimate and the
throttle has come down to the floor, so the boundary is higher: L4 with
37.6 kg at contact lands 5.6 s after it, and with 35.7 kg it does not
(`ClosedLoop.SwitchesStuckOpenJustAboveTheF3LimitTouchDown`). No force
measurement tells ground from air there: the ground carries less than 2 %
of the weight. A tighter threshold moves the analytic limit only to about
23 kg; integrating from the contact rather than from the reference's
0.5 m gains about 2 kg in closed loop.

What follows below the limit
(`ClosedLoop.SwitchesStuckOpenBelowTheF3LimitBurnOutAndFall`, 33.7 kg at
contact): the engine burns on at its floor on the ground until the weight
falls to the floor's thrust, about 6 s after contact. Then the floor lifts
the vehicle off. It climbs to 0.78 m, the propellant runs out about 4 s
later, and it falls back at 3.8 m/s: `HARD_IMPACT` (`IMPACT_SINK_RATE`),
never `LANDED`.

Who lands that light. A `PROPELLANT_LOW` descent from `HOVER` reaches the
ground with about 49 kg, the fault's margin above the reserve. An arrest
inside it does not take it below the limit: `ABORT` descends faster than
`DESCENT`. A ground `ABORT` after a push to 5 or 7.6 m/s at 4 to 18 m
in that descent touches down with 44.2 kg or more (#30's check is not
evaluated in `DESCENT` or `ABORT`). The chain that does is
`PROPELLANT_LOW` raised in `DIVERT` at divert speed. It is raised once
the propellant falls to the reserve plus the plan's remainder plus the
terminal descent. The arrest that follows is not in that requirement
and takes 7.5 kg of the reserve at 5 m/s
(`LandAt.PropellantLowAtDivertSpeedIsCoveredByTheReserve`), so the
vehicle reaches the ground with about 32.5 kg. For `PROPELLANT_LOW` in
`DIVERT`, the flight must burn more than its plan allows: a thrust
shortfall (a fault), or a plan flown at its propellant floor whose
re-plans are rejected (no fault). With L4 that is a double fault, or
one fault plus that operating case: the fourth entry of the list below.

**What an in-air cut on F3 alone needs.** In the air the deficit is the
vehicle's own gain of downward speed. While |vz| stays below
`touchdown.speed_mps` for the whole window, that gain is at most
2 × 0.25 m/s, short of 0.59 m/s however long the window
(`GroundStallDetector.InTheAirTheDeficitCannotGatherInsideTheSpeedWindow`
flies every mass from empty to full). So with L4, or with the legs
excluded, an in-air cut needs a second fault: the vertical speed estimate
held inside ±0.25 m/s while the vehicle sinks, or the thrust or mass
estimate reading the thrust-to-mass ratio low. Over the 1 s window #30
needed a 6 % under-read; over the 3.8 s window at 35 kg about 1.5 %
does it.

When the estimate says down (the stage-2 confirmation) and no leg is
closed for `touchdown_disagree_s` (0.5 s), fsw raises `TOUCHDOWN_DISAGREE`
(a warning, value the estimated base height; latched for the flight,
cleared at the next `LAUNCH`) and keeps descending: every descending mode's
profile sinks at the terminal sink rate below an estimated zero. The engine
is not cut on the estimate alone, ever.

In the reverse case, two or more legs closed in a descent with the descent
stopped while the estimate is still above the confirmation height, fsw
confirms the touchdown on the legs and raises `TOUCHDOWN_DISAGREE` with the
estimated height.

**Stage-3 limits: four double faults.** The rule protects against any single
fault of the estimate or of a switch. Two faults together can defeat it:

* one switch closing spuriously, for the debounce or longer, inside the last
  metre, while the estimate falsely says down, cuts the engine in the air;
* the estimate biased high while the switches have failed open never starts
  the disagreement, and nothing cuts the engine. F3 needs the legs or the
  disagreement;
* F3 deciding alone (L4, or the legs excluded) with the vertical speed
  estimate held near zero while the vehicle sinks, or the thrust-to-mass
  estimate low (previous paragraphs), cuts the engine in the air;
* L4, or the legs excluded, on a landing below the F3 limit (about 37 kg
  of propellant at contact): `PROPELLANT_LOW` in `DIVERT` at divert speed
  reaches the ground with about 32.5 kg, and the engine burns on until the
  floor lifts the vehicle, then flames out (the limit above). The
  `PROPELLANT_LOW` needs a thrust shortfall, or a plan at its propellant
  floor with its re-plans rejected.

**On current main #18's case no longer cuts in the air.** #18 was found
before the navigation filter flew (#13). Now the filter rejects a 0.4 m
short range near the ground (in SIL it goes `INVALID` and the fallback
descent's gate rejects the altimeter too), and when the estimate does take
up a low height, the profile sinks on through the estimated zero, so the
stage-2 confirmation holds only once the vehicle has stopped on the ground. What still cut the
engine in the air is an estimate that reads the vehicle *arrested* and low:
a 0.1 s glitch to 0.05 m and |vz| 0 at 0.6 m was a `LANDED` 0.58 m up and a
3.1 m/s fall, with no `HARD_IMPACT` (`ClosedLoop.EstimateArrestedInTheAirDoesNotCutTheEngine`).
With the legs it lands at the terminal sink rate.

**Tip-over after contact.** While the legs are in use, the GNSS tip-over
check counts a low-antenna fix only after a leg contact in the descent (or
after `TOUCHDOWN_DISAGREE`): a low antenna before any leg has closed is a
receiver fault, not a vehicle on its side. With F1 (section 4.2) a fix must
also come with agreeing sensors; both conditions hold together. After a leg
contact, an IMU attitude past `max_touchdown_tilt_rad` for 0.3 s without a
touchdown is a `HARD_IMPACT` (`IMPACT_TILT`), counted only while the
estimated lowest foot is below `touchdown.height_m` or `legs_required` legs
are closed. One switch closing in the air below 1 m during an arrest
(tilted up to `arrest_max_tilt_rad`, 16 deg) is not enough.

**The interface to the leg sensor FDIR** (OPEN_ON_PAD and STUCK_CLOSED,
built by #39): `LegSensors::debounced()` gives the debounced switches as
bits, armed or not; the FDIR calls `LegSensors::disqualify(mask)` in step 3
of the cycle (fault detection), before the touchdown judgement of step 4,
and the leg stops counting in that cycle. `legs_closed` in `SensorHealth`
is `LegSensors::closed()` and `leg_disqualified` its `disqualified()`.

`LEG_CONTACT` reports the first debounced contact of the landing descent
with the estimated base height in the touchdown zone (below 1 m), once per
flight. The contact
time that freezes the touchdown assessment (icd.md section 7.1, #20's
lowest-foot definition) is unchanged, and fsw's `ImpactMonitor` keeps
judging every contact, as the simulator's `touchdown_envelope` does. The
legs also feed the fast-contact check: a sink rate above
`max_touchdown_speed_mps` with `legs_required` legs closed, or one leg closed
with the estimated lowest foot below `touchdown.height_m`, is a
`HARD_IMPACT` as with the estimated height below `touchdown.height_m`. One
switch closing during a 2 m/s sink in the zone does not cut the engine in
the air.

## 4. Abort and fallback in every phase

### 4.1 What the stage-2 campaign found

The Monte Carlo runner's first campaign (#26) flew the stage-2 fsw on the
precision-landing mission. Each of 1000 flights had one random relay fault
(a receiver jump or ramp, an altimeter offset, or a GNSS outage) with a
random onset. In the run the abort investigation analysed, flown on
f488bf7 before #29, **869 of 1000 were safe** (Clopper-Pearson one-sided
95 % lower bound 85.01 %). #26's relay baseline is the later run on #29:
896 of 1000 (87.87 %). The 131 unsafe flights of the investigated run were all crashes with fsw in
`ABORT`. Almost all came from a fault that began after `LAND_AT`, which the
`HOVER`-only `sil-faults` cases never flew.

The abort investigation traced the 131 to three mechanisms:

| Class | Flights | Mechanism | Trigger of the abort | State at the abort (min / median / max) |
|---|---|---|---|---|
| **V** (vertical) | 77 | A downward GNSS offset trips the tip-over check in the air. That check reads the raw GNSS antenna height, so fsw declares a tip-over and cuts the engine with the vehicle still flying. The flown height estimate was right (−0.09 to +0.15 m before touchdown) | `NAV_INVALID` 49 (31 from `DIVERT`, 16 from `TERMINAL_DESCENT`, 2 from `HOVER`); `HARD_IMPACT` on tip-over 28, all in `TERMINAL_DESCENT` | height 0.4 / 6.5 / 30.1 m |
| **L1** (lateral) | 52 | An `ABORT` from `DIVERT` holds its entry point with the hover loop, which is limited to 8.6° of tilt (1.5 m/s² of braking). It overshoots and touches down still moving | `NAV_INVALID` 36; `DIVERT_ABANDONED`, then `GNSS_LOST` 50 ms later, 16 | v_h 1.5 / 4.8 / 7.6 m/s |
| **L2** (no touchdown) | 2 | A permanent altimeter offset gets the altimeter rejected for good. The GNSS-only height then reads high on the ground and never confirms touchdown | `NAV_INVALID` | height 26.3 and 29.3 m |

The fixes:

* **F1, tip-over plausibility.** The tip-over check acts only when the
  sensors agree. It removes class V.
* **F2, arrest before descending.** On entry to `ABORT` or `DESCENT` faster
  than 0.5 m/s horizontally, the horizontal velocity is nulled first at up
  to 2.5 m/s², with the divert tracker's 16° tilt limit and a sink
  reference of at most 1 m/s. The stage-1 descent then follows from where
  the vehicle stopped. It removes class L1. **The limited arrest:** while
  the IMU is lost (`IMU_INVALID` in flight) or `ENGINE_PRESSURE` or
  `ATTITUDE_LIMIT` is active, the arrest asks only for what stage 1 flies:
  the hover hold's tilt (`[attitude] max_tilt_cmd_rad`, 0.15 rad), the
  lateral acceleration that tilt gives (g0 · tan of it), and the stage-1
  1 m/s² rate limit on the descent reference (`[guidance]
  descent_accel_mps2`) instead of the arrest's 2 m/s². The limit is
  latched: once it applies it holds until the arrest ends, even if the
  fault clears.
* **F3, stalled-descent touchdown.** In a descending mode, touchdown is also
  confirmed when the estimated height sits low, the vehicle has stopped,
  the height reference has run below the estimate, and the thrust measured
  from the chamber pressure (the modelled throttle's while the reading is not
  finite) is below (1 − `stall_thrust_margin`) = 0.94 of
  the estimated weight, all for `stall_time_s`: the ground, not the engine,
  holds the vehicle up. The configuration refuses a margin with
  `stall_thrust_margin` · g0 · `stall_time_s` ≤ 2 · `speed_mps`, so a vehicle
  in the air, which that thrust deficit accelerates downward, cannot meet the
  rule for `stall_time_s`. It removes class L2.

With all three, the same 1000 flights are **1000 of 1000 safe** (lower bound
99.70 %), all 131 crashes are cleared, and the nominal campaign stays at
1000 of 1000 on target.

**What the investigation had to settle, and its answers:**

| Question | Answer |
|---|---|
| The arrest's deceleration and tilt, and its duration from the largest divert speed | 2.5 m/s² at most, tilt limit 16°, peak tilt 12.4° measured (14.3° is the kinematic ceiling at 2.5 m/s²). At most 3.8 s measured from 7.56 m/s; 4.6 s in closed form from 7.6 m/s. It exits below 0.2 m/s or after 10 s, and no arrest reached the 10 s |
| The height an arrest loses | at most 8.6 m. The divert's own sink dominates: braking 6.2 m/s of sink to 1 m/s at 2 m/s² costs 9.4 m. The lowest arrest ended at 10.6 m |
| The propellant reserve | every flight kept at least 242 kg, 200 kg above the 40 kg reserve. `PROPELLANT_LOW` was never raised. It is checked in `ASCENT`, `HOVER`, `DIVERT` and `TERMINAL_DESCENT` only. Checked in `ABORT`, an arrest plus a descent from the highest abort would need about 150 kg |
| The commit height | 8 m, the gate height. Every arrest observed fitted above it, and at the gate `DIVERT` has already brought v_h under 0.5 m/s. **No commit rule changed any outcome**: an abort entered in `TERMINAL_DESCENT` restarts bumplessly over the pad and lands |
| The velocity source during the arrest | IMU-only drift is at most 0.2 m/s over 10 s (0.02 to 0.06 m/s during the arrests). The backup lags by up to 0.5 m/s while the vehicle manoeuvres, with or without a fault. The arrest flies the filter without GNSS after `GNSS_LOST` and `GNSS_DISAGREE`, and the backup after `NAV_INVALID` and `IMU_INVALID`; after `IMU_DISAGREE` the filter on the mean of the two IMUs, then the backup if `NAV_INVALID` follows; no separate switch is built (section 4.3) |
| Whether a sub-gate position ramp leaks into the horizontal velocity | not with intact Doppler: at most 0.08 m/s over 133 undetected ramps. A ramp whose Doppler follows the position is a limit of the campaign (section 4.3) |
| The GNSS-to-altimeter height switch | the lower-height rule and its bumpless switch (section 4.3) |
| The trigger, height and speed of each crash | the table above |

### 4.2 The abort, per phase

An abort-class fault (icd.md section 9 and the `*_DISAGREE` faults of
section 3.6) leads to `ABORT` in every airborne phase. The abort:

1. **Arrests the horizontal velocity first** (F2), when it is above
   0.5 m/s: at up to 2.5 m/s², 16° of tilt, sinking at most 1 m/s, until
   v_h is under 0.2 m/s or 10 s have passed. In `HOVER` there is nothing
   to arrest. In `DIVERT` the arrest removes the lateral crashes of 4.1.
2. **Descends** on the stage-1 profile from where it stopped, holding the
   horizontal position, on the source of section 4.3.
3. **Lands on the legs.** The engine is cut only on two closed qualified
   legs (section 3.8). The tip-over check runs only on agreeing sensors
   (F1), and once the legs are in use only after contact. The
   stalled-descent confirmation (F3) is the backup for a leg failure.

| Phase at onset | Abort-class fault | Single sensor-unit fault (management on) |
|---|---|---|
| `ASCENT`, `HOVER` | abort: nothing to arrest, descend | isolated, continue |
| `DIVERT` | abort: arrest the divert velocity, then descend where the vehicle stopped | isolated, continue the divert |
| `DESCENT` above commit | abort: arrest if the vehicle is still moving (after `DIVERT_ABANDONED`), then descend | isolated, continue |
| `TERMINAL_DESCENT`, any descent below commit | source change only, bumpless; no new profile (4.4) | isolated, continue |
| `ABORT` | source change only, as in stage 2 | isolated, continue |

With management on, the single-receiver jumps and ramps of 4.1 are isolated
by cross-comparison (section 6.1) and no longer reach the filter. The
abort is then left for the common-mode faults (the relay faults of section
6.6) and the second faults of section 3.6.

**Who builds what.** The safe abort, **#30**, builds F1-F3 and nothing
else of this section. It declares their keys: `fsw.toml` `[abort]`
(`arrest_enter_speed_mps` 0.5, `arrest_exit_speed_mps` 0.2,
`arrest_timeout_s` 10, `arrest_gain_per_s` 1.0, `arrest_accel_limit_mps2`
2.5, `arrest_max_tilt_rad` 0.28, `arrest_descent_speed_mps` 1.0,
`arrest_descent_accel_mps2` 2.0) and `[touchdown]` (`stall_height_m` 1.5,
`stall_ref_below_m` 0.5, `stall_time_s` 1.0, `stall_thrust_margin` 0.06).
This document cites those
keys and does not declare them. The rest is built by the stage-3 PRs of
section 9.2:

| Part | Built by | Keys (section 10) |
|---|---|---|
| The legs-only engine cut, and the tip-over check after contact once the legs are in use | touchdown (#18) | `[legs] legs_required`, `touchdown_disagree_s` (this PR) |
| The lower-height rule, with its bumpless switch (`AbortHeightRule`, `fsw/src/abort_height.cpp`); the sink below an estimated zero is guidance's existing floor at `touchdown_speed_mps` | fsw FDIR | `[abort] height_disagree_fixes`, `height_disagree_gate_m` |
| The height-disagreement gate | fsw FDIR | `[abort] height_disagree_fixes` (10), `height_disagree_gate_m` (4.0 m) |
| The commit height (8 m), the bound of the lower-height rule | fsw FDIR | `[abort] commit_height_m` |

**The relay gate of #26.** #26 gates the relay-fault campaign at a lower
bound of 0.80 against its stage-2 relay baseline. #30 (c3868a8), which merged
after #26 (9986d12), raised it to **0.98** (FDIR-13) and regenerated the relay
baseline with F1-F3 flying. The stage-3 relay campaign (7.1) gates at 0.98 too.

### 4.3 The sources the abort flies on

**Velocity.**

* After `GNSS_LOST` and `GNSS_DISAGREE` the arrest flies the filter
  **without GNSS**. Neither needs a switch: after `GNSS_LOST` no fix reaches
  the filter, and while the pair is DUPLEX_DISAGREE management fuses no
  GNSS (nav.md section 12.11). After `GNSS_DISAGREE` that holds only until
  the tie-break isolates one of the two, if it still does: from then the
  remaining receiver is fused (SIMPLEX) and the arrest flies with GNSS
  again. The filter's horizontal velocity drifts by at most
  0.2 m/s in 10 s, and 0.2 m/s exit plus 0.2 m/s drift stays under the
  0.5 m/s touchdown limit.
* After `NAV_INVALID`, the backup estimator, as in stage 2. This is the
  re-scope of the fsw FDIR PR. A `NAV_INVALID` from the GNSS innovations is
  a filter that has already reset its position and velocity to a fix it then
  failed to confirm (nav.md section 7.4): "the filter without GNSS" no
  longer exists at the abort, and rebuilding it would mean keeping a second
  filter state from before every reset, a new mechanism. The measurement
  does not ask for it: with the backup as the source, #30's relay campaign
  landed 1000 of 1000 (lower bound 99.70 %), the arrest exits on the
  backup's velocity, and no unsafe flight came from the backup's lag. With
  management on, a single receiver's fault is isolated before it reaches
  the filter (section 4.2), so a `NAV_INVALID` abort is left for the
  common-mode faults, which that campaign flies.
* After `IMU_INVALID`, the backup estimator, as in stage 2.
* After `IMU_DISAGREE`, **the filter**, which flies the mean of the two
  disagreeing IMUs (nav.md section 12.4, step 6): half of the faulty unit's
  error. If that error then drives the filter's GNSS innovations out,
  `NAV_INVALID` puts the ABORT on the backup and the fallback latch keeps it
  there to touchdown (catalogue case S14 shows the sequence). Latching the
  backup at `IMU_DISAGREE` instead was measured worse on S14 (seeds 1-4): the
  backup's lag let the arrest overshoot, from below 0.2 m/s 3.5 s after the
  abort back up to 1.15-1.30 m/s at 4 s, and the touchdown came at
  0.09-0.15 m/s lateral against 0.01-0.04 m/s on the filter.

**A ramp that leaks into the velocity.** The relay offsets the GNSS
position and leaves the Doppler velocity true. Both estimators fuse that
velocity, so an undetected ramp moved the flown velocity by at most
0.08 m/s (133 undetected ramps of 0.02 to 2.9 m/s). A receiver whose
Doppler follows the position ramp (spoofing, or velocity derived from
position) would put the whole ramp rate into the velocity: 0.75 m/s for R4,
over the limit. The arrest cannot remove that, because it nulls the
estimated velocity. Only a velocity cross-check can (voting, or IMU against
GNSS velocity). **The relay cannot inject it**, so no campaign of this
document tests it. Per-unit receivers in hs-sim vote out a single such
receiver; a common one is out of scope (section 1.3).

**Height: the lower of the two.** In the investigation the flown height was
not the cause of any crash. The backup fuses GNSS and altimeter height and
gates the altimeter against the rest. That gate keeps R3, the common-mode
altimeter 8 m long, safe: with the three fixes R3 lands 12 of 12 in
`DIVERT` and `TERMINAL_DESCENT`. An **altimeter-first rule fails R3**: an
8 m long reading makes the vehicle believe it is 8 m higher, and it sinks
into the ground. The design is therefore:

* when the GNSS and altimeter heights disagree beyond the gate, fly the sink
  schedule on the **lower** of the two. An over-estimate of height is the
  dangerous direction; an under-estimate only costs time and propellant;
* keep sinking at `touchdown_speed_mps` (0.5 m/s) **below an estimated
  zero** until the legs close. Each metre the vehicle believes itself lower
  costs about 1 / `touchdown_speed_mps` = 2 s at the hover flow (mass / isp:
  3.4 kg/s at the reserve, 4.8 kg/s at liftoff), so about 2 s and 7 kg per
  metre near the end of a flight: an 8 m under-read costs 16 s and about
  60 kg. #30's campaign left at least 242 kg in every flight, a long hover
  leaves far less, so the offset is bounded by the propellant (below);
* cut the engine **only on the legs** (two closed, section 3.8);
* make the switch between the heights **bumpless**: re-base the height
  reference on the new source and keep the current v_z, so that the step
  moves the target and not the sink rate. The descent's rate limit
  (1 m/s² in `ABORT`, 2 m/s² in the arrest) bounds what is left. The
  reference never steps. The thrust steps only when the re-base moves the
  flown height into the profile's floor zone (below about 2 m, where the
  feedforward turns from braking to holding the 0.5 m/s floor sink): once,
  by about 0.1 throttle (0.50 to 0.62 for a 25 m switch from 20 m,
  `AbortHeight.ASwitchIntoTheFloorZoneStepsTheThrustOnceAndBounded`).
  While the flown height is then below the off-pad height (0.2 m,
  `kOffPadHeightM`) the vertical integrator holds, to touchdown. That is
  acceptable: the integrator only trims a steady thrust error, which it
  keeps at its value from the switch, and the floor sink is flown on the
  proportional feedback; that case lands at the floor sink.

**How it is built** (`AbortHeightRule`). In `ABORT` and `DESCENT`, fsw
refers each new GNSS fix and the fused altimeter range to the base (the
antenna and altimeter mounts and the attitude, as the estimate does) and
keeps the mean of GNSS minus altimeter over the last
`height_disagree_fixes` (10) fixes that have an altimeter height. Once the
window is full and |mean| exceeds `height_disagree_gate_m` (4 m) the rule
engages for the rest of the descent. From then the flown height is the
estimate plus an offset, `min(h_alt + min(mean, 0) − estimate, 0)`: the
lower of the altimeter's and GNSS's heights where that is below the
estimate, never above it, and never lower than the propellant bound below.
Without an altimeter height (out of range, invalid) the offset holds. Each
change of the offset re-bases guidance's height reference by the same
amount (bumpless). The flown height drives guidance and the vertical loop;
the touchdown confirmation, the stalled descent and the impact monitor keep
the estimate. The rule is reset outside `ABORT` and `DESCENT`, so
`TERMINAL_DESCENT` never sees it. An `ABORT` from `DESCENT` carries the
rule over (the window, the engagement, the offset, the bound and the
commit), and guidance's `ABORT` restart starts from the flown height, so
the flown height, the reference and the thrust do not step at the
transition, above the commit height or below it
(`AbortHeight.AnAbortFromDescentCarriesTheRuleOver`).

**The propellant bound.** Every cycle above the commit height (section
4.4) fsw computes what the propellant can pay for:

    payable = touchdown_speed_mps × (propellant left − reserve − needed) / hover flow
    needed  = hover flow × (the normal profile's time from the flown height + 6 s)

with the hover flow mass / isp, the profile that of the mode
(`descent_speed_mps` in `DESCENT`, `abort_descent_speed_mps` in `ABORT`),
and 6 s the margin of the `DESCENT` propellant check. The bound is the
smallest payable seen so far: it only shrinks, and the offset is clamped
to it (offset ≥ −bound). When the bound shrinks below the offset the
offset shrinks with it, re-based bumplessly like any other change; at a
bound of 0 the rule flies the estimate. Below the commit height the bound
freezes with the offset.

The rule **engages on the disagreement alone**, whatever the bound: the
engagement is the detection, and a bound below the 4 m gate still lowers
the flown height by what the propellant pays for, which is never worse
than flying the estimate.

**What the bound gives up.** Where the propellant cannot pay the whole
offset, the vehicle flies a height up to (offset − bound) above the lower
source. If the lower source is the true one, the vehicle reaches the
ground that much earlier on its profile, at the sink the profile has there
rather than the floor sink; with the bound at 0 that is the estimate, the
stage-2 flight, R3's exposure. The bound trades that protection, late in a
long flight only, for landing above the reserve: unbounded, a 12 to 30 m
disagreement after a 60 s hover ran the tanks dry or left 10 to 13 kg
(long-mission set, below).

Measured on the closed-loop rig (`LAND_AT`, seeds 1-8): one fix's GNSS
minus altimeter has a standard deviation of about 1.0 m (extremes −3.6 and
+3.9 m), and the 10-fix mean stays within 1.22 m with management on and
0.97 m with it off, so the 4 m gate leaves a margin of more than 3 m. The
common-mode faults put the mean at −8.4 to −8.7 m (altimeters 8 m long,
or every receiver 8 m low) or +8.8 to +9.1 m (every receiver 8 m high),
past the gate in 0.45 to 0.6 s. In those step faults the filter's own
gates already keep the estimate on the lower source, so the rule engages
with an offset of at most about 0.5 m and lands the vehicle
(`AbortHeight.AltimetersReadingLongInAbortEngageTheRuleAndLand`,
`AbortHeight.ReceiversReadingHighInAbortNeverRaiseTheFlownHeight`); it is
the guard for an estimate that does follow the higher source
(`AbortHeightRule.AnAltimeterReadingLongFliesGnssLevel`).

The bound measured on a long mission: hover to 50 m, 60 s of hover, which
`PROPELLANT_LOW` ends after about 34 s, and the fault 0.3 s after the
`DESCENT` entry (altimeters reading 12 or 30 m short, or receivers 12, 20 or 30 m
low; management off on unit A through the relay, management on every unit
in hs-sim; seeds 1-2). The payable is about 0 at the `DESCENT` entry, so
the rule changes nothing there: every flight lands as on main, with the
same touchdown speed, landing time and propellant (78 to 80 kg left), and
the same outcome class. Unbounded, five of the twelve lost the vehicle out
of propellant and three landed with 10 to 13 kg. The closed-loop case
`AbortHeight.TheOffsetIsBoundedByThePropellantAboveTheReserve` pins it: a
20 m disagreement with 210 kg loaded, which without the bound lands with
23 kg, below the reserve. Per push, `sil-fdir` flies the long mission as the
height cases H1-H4 (altimeter A 12 m short and 8 m long, receiver A 20 and
30 m low; management off on unit A, and on with every unit alike; seeds
1-2), each gated on landing with at least the reserve: all 16 land on
target with 73 to 80 kg. Against fsw before the bound (7d4a6ba) 12 of the
16 fail: 11 lost out of propellant in the air, one landing with none.

On an ordinary flight the bound does not bite and the rule costs what it
did before it: the same faults on the hover mission (20 m, 10 s of hover,
the fault 0.3 s after the `DESCENT` entry, seeds 1-2) land 19.6 to 28.3 s
later than on main with 80 to 113 kg less propellant (141 to 175 kg left
against 245 to 255 kg), every one within the limits. Altimeter A
reading 30 m short with management off is the exception: the flight is
the same as on main (the rule does not engage).

### 4.4 Commit

`commit_height_m` (8 m, the gate height) is the bound of the lower-height
rule (section 4.3). Above it the rule may switch the flown height to the
lower source, bumplessly. Once the flown height is below it the offset is
frozen for the rest of the descent (an `ABORT` from `DESCENT` carries it
frozen, section 4.3), and in `TERMINAL_DESCENT` the rule does not run: below
the commit height, and in `TERMINAL_DESCENT`, the height source never
changes. Nothing else is added. An abort entered below it, or
in `TERMINAL_DESCENT`, takes the existing `ABORT` transition, which
restarts bumplessly, and with it fsw commits to landing:

* an abort-class fault switches the source as in section 4.3, bumplessly,
  and keeps the vertical profile and the horizontal hold it is flying. At
  the gate v_h is already under 0.5 m/s, so there is nothing to arrest;
* a `GNSS_LOST` or `GNSS_DISAGREE` there holds the horizontal velocity at
  zero on the IMU alone for the few seconds left;
* `IMU_INVALID` there falls back to the actuator-model dead reckoning of
  stage 2.

In the investigation, all 362 onsets in `TERMINAL_DESCENT` landed with the
fixes, and a rule that kept `TERMINAL_DESCENT` on `NAV_INVALID` would have
changed no outcome. FDIR-14 is met by that existing bumpless `ABORT`
restart; the commit height bounds only the lower-height rule, not the
transition.

### 4.5 Per-push abort cases

`sil-faults` flies the stage-2 relay cases in `HOVER` only, which is how
the 131 crashes went unseen. Three cases close that gap per push. Each uses
the precision-landing scenario and sequence: `LAND_AT` at MET 14.0 s, the
gate at MET 26.7 s, and the relay onset counted from `HOVER` entry at MET
12.98 s. Each takes about 3 s per seed. They run on seeds 1-3:

| Case | Phase | Relay fault | Stage 2 | With F1-F3 |
|---|---|---|---|---|
| R6-DIVERT | `DIVERT` (MET 21.8 s, v_h about 4.5 m/s) | GNSS outage of 8 s, 8.8 s after `HOVER` (was 9.2 s) | 1 of 3: `GNSS_LOST`, seeds 1 and 3 lateral 0.70 and 1.24 m/s | 3 of 3: lateral 0.06-0.13 m/s (management off), 0.01-0.09 (on) |
| R2z-DIVERT | `DIVERT` | receiver offset (15, 0, −8) m for good, 9.2 s after `HOVER` | 0 of 3: tip-over, 8.8-9.8 m/s vertical | 3 of 3: lateral 0.01-0.04 m/s |
| R3-TERMINAL | `TERMINAL_DESCENT`, below commit (MET 27.5 s, about 7 m) | altimeter +8 m for good, 14.5 s after `HOVER` | 3 of 3 | 3 of 3 |

R2 as section 6.6 has it, (15, 0, +8) m, does not discriminate: its upward
offset cannot trip the tip-over check, and it lands 3 of 3 on both builds.
The downward offset is the one every class-V crash had. R3-TERMINAL passes
on both builds too. It is the regression guard for FDIR-14 and fails under
an altimeter-first rule. #30 added these cases to `sil-faults`; the SIL PR
moved them into `sil-fdir`, which flies them as defined here: the stage-2
precision sequence, management off.

R6-DIVERT was re-timed in the SIL PR. At 9.2 s after `HOVER` it no longer
told the builds apart: with the planner thread the vehicle is slower at
the onset, and fsw without #30's arrest landed it 3 of 3 (0.17 to 0.28 m from the abort start). A sweep of the onset on
main without #30 (29c2aeb) found 8.8 s, where two of three seeds touch down
at 0.70 and 1.24 m/s lateral, over the 0.5 m/s limit, and main lands all
three. On the managed sequence (`LAUNCH` after the GNSS calibration) no onset
from 0.5 to 12 s after `DIVERT` and no outage of 1.7, 3 or 8 s told them
apart, which is why the abort cases keep the stage-2 timeline.

## 5. Triplex flight software

### 5.1 Topology

```
                 +-----------+   frames, stamps, control   +-------------+
  hs-sim  <----> |           | --------------------------> | hs-fsw  A   |
  (+0, +1)       |           | <-------------------------- | (--replica 0)|
                 |  hs-voter |   commands, status, acks    +-------------+
  hs-ground ---> |  (Rust,   | -----> ... B (--replica 1), C (--replica 2)
  (+101)         |  no_std   |
  hs-ground <--- |  core)    |   relays the replicas' downlink + VoterStatus
  (+100)         +-----------+
```

hs-voter takes fsw's place towards hs-sim (it binds +0 and sends to +1) and
towards the ground (it binds +101 for `Command` and sends to +100). hs-sim
and hs-ground do not change, except for hs-sim's give-up in triplex (5.4).
hs-voter starts the three replicas, each with `--replica k` and the same
configuration, owns their PIDs and reaps them (`waitpid`). Its vote,
deadline and isolation logic is a `no_std` core crate (`hs-voter-core`).
The core has no allocation and no clock: the shell passes in times and
datagrams. The shell (`hs-voter`) does the I/O, runs the processes and
keeps the recording of 5.8.

**The replicas die with the voter.** hs-voter passes its PID to each
replica (`--voter-pid`). At startup the replica asks the kernel for SIGKILL
when its parent exits (`PR_SET_PDEATHSIG`), then checks that its parent is
still that PID: a voter that died between the fork and that call has left
the replica re-parented, and the replica exits at once (exit code 1),
before it opens a port. If starting a later replica fails, hs-voter kills
and reaps the ones it has started before it exits. No replica outlives its
voter, so a crashed voter leaves no process flying a vehicle that no one
votes for, and no ports held for the next run.

**The voter's own crash or stall** is not tolerated (1.3): hs-voter is the
triplex's single point of failure, as fsw is simplex's.

* A **crash** of hs-voter kills the three replicas (above). hs-sim gets no
  more commands, retransmits, and ends the run after its give-up (the
  table of 5.4), as it ends a simplex run whose fsw died. The ground sees
  telemetry stop.
* A **stall** (the process alive, not running) is not detected from inside
  the triplex: nothing watches the voter. hs-sim gives up the same way.
  The replicas, which receive no frame, end with `LOCKSTEP_LOST` after
  `[replica] lockstep_timeout_s` (20 s). The run ends as a simulator
  give-up; no channel is isolated.

Tolerating either needs a second voter, or a voter in hardware, which this
stage does not build.

Ports of replica `k` (A = 0), with `P_k = base + 120 + 10k`:

| Port | Bound by | Receives |
|---|---|---|
| `P_k + 0` | replica `k` | `SimHello`, `SensorFrame`, `SimShutdown`, `CommandStamp`, `ReplicaControl` (from the voter) |
| `P_k + 1` | voter | `FswHelloAck`, `ActuatorCommand`, `ReplicaStatus`, `CommandStampAck`, `ReplicaControlAck`, `FswShutdownAck` (from replica `k`) |
| `P_k + 2` | voter | replica `k`'s downlink (`TelemetryState`, `TelemetryEvent`, `GuidancePlan`, `SensorHealth`) |
| `P_k + 3` | replica `k`, test builds with `--test-port` only | `ReplicaInjectFault` |

The block +120 to +143 does not overlap the stage-2 ports (icd.md section 2).

### 5.2 Simplex stays

Simplex (hs-sim ↔ hs-fsw, no voter) stays the default and is unchanged.
Every stage-1 and stage-2 campaign keeps flying simplex. Triplex is selected
by starting hs-voter instead of hs-fsw. A replica runs the same fsw code;
`--replica k` changes its ports, adds `ReplicaStatus` and the stamp and
control handling, fixes its host fields (5.3) and arms its self-halt
(5.5).

**Which campaigns fly triplex:**

* `sil-triplex` (per push): three precision-landing seeds fault-free, which
  must match simplex bit for bit, and the channel-fault cases of section 6.3;
* the weekly triplex campaign (section 7).

The sensor-fault and relay-fault campaigns fly simplex. Their faults reach
every replica alike, so triplex would add only run time.

### 5.3 Determinism

Replicas run the same binary on the same configuration and inputs, so
healthy replicas compute identical states, bit for bit. These rules keep it
that way.

**No host measurement enters the voted state or the telemetry.** In replica
mode:

* fsw raises no `LOOP_OVERRUN`. Its bit in `active_faults` stays clear, and
  no event or counter moves for it;
* `TelemetryState.exec_time_last_us`, `exec_time_max_us` and `overruns` are
  fixed at 0;
* the host values go only to `ReplicaStatus` (`exec_time_us`, `overruns`,
  `planner_wait_us`, `plan_ready`), which the voter does not vote.

The voter judges `LOOP_OVERRUN` per channel from `ReplicaStatus.exec_time_us`
against the cycle budget. It reports it in `VoterStatus.loop_overrun_mask`
and `loop_overruns`. Simplex keeps today's `LOOP_OVERRUN` unchanged. With
these rules the three replicas' downlinks are byte-identical (FDIR-15).

**No data race affects the state.** A worker thread's result enters the
state only at a fixed cycle.

**Planner handoff.** #29 defines the planner thread and its handoff
(fsw/guidance.md, "Planner thread and handoff"; icd.md, `PLANNER_OVERRUN`
and `DIVERT_ABANDONED` reason 5). A plan requested at cycle `N` is taken at
its handoff cycle `N + K`. This document adds only how a replica decides
"late":

* **As fast as possible**: the take at `N + K` waits for the plan (#29), so
  the result does not depend on the host. No replica is ever late.
* **Real time, triplex**: "late at `N + K`" is a **voter-stamped decision**,
  never a replica's own clock. Each replica reports the pending handoff
  cycle (`ReplicaStatus.plan_due_tick`, voted) and whether its plan is
  ready (`plan_ready`, host). Before it sends the frame of tick `N + K`, the
  voter stamps the majority's answer to every live replica as a
  `CommandStamp` with `apply_tick = N + K`:
  * **PLAN_TAKE**: a majority was ready. Every replica waits for its own
    plan and takes it. A replica whose planner is slower only waits
    (`planner_wait_us`). It is not isolated for that wait: the 50 ms lag
    limit of 5.4 does not apply to it while it waits. In its place it has
    the planner-wait bound of FDIR-18, 1 s, counted from the first answer
    to frame `N + K`. The vote goes on with the ready majority in the
    meantime, and the slow replica answers its queued frames once its plan
    is in. A planner that is still not done after 1 s is a fault of that
    replica, isolated as OMISSION.
  * **PLAN_LATE**: no majority was ready. Every replica applies #29's
    planner-overrun response: for a first plan, `PLANNER_OVERRUN` (value 1)
    and `DIVERT_ABANDONED` reason 5; for a re-plan, `PLANNER_OVERRUN`
    (value 2), the request dropped and the active plan kept.

  So every replica takes the same branch, even though the three planner
  threads share the host and its load. A late planner on one replica
  isolates nobody. A common-mode overrun gives the same response on all
  three, as it would in simplex.
* **Replay**: frames replayed for re-integration (role CATCHING_UP, before
  `live_from_tick`) follow the as-fast-as-possible rules, and the recorded
  PLAN stamps replay every decision the live replicas took (5.8).

**State digest.** After each cycle a replica hashes its deterministic state
with FNV-1a 64 and sends it in `ReplicaStatus.state_digest`. The voter
votes it with the command and with `plan_due_tick`.

* **Encoding.** The digest is a field-by-field serialisation of every
  registered state object, in registration order, never a `memcpy` of a
  struct: doubles by their IEEE-754 bit pattern as `u64`, integers at their
  declared width, enums as their representation, bools as one byte 0 or 1,
  arrays element by element, optionals as a presence byte and then the
  value. All values are little-endian. Padding and uninitialised bytes
  cannot enter. Each FNV-1a step is a bijection of the hash state, so a
  single-byte difference always changes the digest.
* **What is registered**: every object that carries a value from one cycle
  to the next:
  1. the mode, its timers and the liftoff time;
  2. the command handler (queued commands, the last sequence numbers, the
     applied stamps and controls);
  3. the fault monitor: the active faults, persistence timers and counters,
     the latched values;
  4. the event queue and the event and telemetry sequence counters;
  5. measurement management (`nav::ManagedFilter`): everything nav.md
     section 12.12 lists. Per kind: the validity runs, the live entries of
     the pair windows (oldest first), the latched isolations and reasons,
     the health, and the tie-break's windows, unit and run. Then the
     pending samples and last epoch times, the sample counts, the carried
     angular rates (ω̂ of the last two frames), the fused fix and altimeter
     sample, the calibration, the NIS windows and monitor flags, and the
     frame's events and record (`SensorHealth`'s source);
  6. the leg sensors: debounce counters, the debounced, armed,
     disqualified and excluded masks; the touchdown judge's stopped-cycle
     count and estimate-only time, the `TOUCHDOWN_DISAGREE` latch and its
     event; the descent's leg-contact latch, its `LEG_CONTACT` event and
     the leaning-on-the-legs count;
  7. the navigation filter: nominal state, covariance, the fixed-lag buffer
     of delayed epochs (every field of every epoch), the counts, the status,
     the divergence and recovery state, and the frame's gated updates;
  8. the backup estimator, its input sample and the fused altimeter count
     it last read;
  9. the actuator-model dead reckoning;
  10. the controllers' integrators and the gimbal trim;
  11. guidance: the divert state, the active plan, the planner's pending
      request (its inputs and `plan_due_tick`) and the plan taken;
  12. the touchdown detector, the ground-stall detector (its window and
      the thrust deficit over it) and `ImpactMonitor`;
  13. the propellant estimate.
* **Test** (voter PR, in fsw): the digest of two flight computers driven by
  the same inputs is equal. Changing any one bit of any one registered
  object changes it. The test walks the registry and fails if an object is
  missing from it.
* **Tripwire** (a member added to a registered class and forgotten). On the
  CI toolchain (x86-64, libstdc++), every class the registry walks has its
  `sizeof` pinned by a `static_assert` in `replica.cpp`, next to the
  exclusion list of the members that stay out and why. A class that grows
  or shrinks fails the build, with a message that names the field list to
  update. A test fills every registered scalar with a value made from its
  byte offset in the flight computer and checks a golden digest, so a
  member dropped from, added to or moved within a field list, which leaves
  the size alone, fails the test. The rule is in 9.2. **Its limit:** a new
  member small enough to fit in a class's existing padding (a `uint32_t`
  after the last `uint32_t` of an 8-byte-aligned class) leaves the size
  alone and is not caught. Review, under the rule of 9.2, catches that
  one.

The digest catches a corrupted state in the cycle of the flip, before it
reaches a command, unless the flipped word is overwritten before the hash
(a value recomputed every cycle). In that case the flip has no effect.

### 5.4 Vote and deadlines

For each `SensorFrame` from hs-sim, the voter sends the frame to every live
replica and collects each replica's `ActuatorCommand` and `ReplicaStatus`.
It votes on:

* the **`ActuatorCommand` payload bytes and header tick**, compared bitwise;
* the **`state_digest`** and **`plan_due_tick`**.

The sequence count, `met_us` and the host fields of `ReplicaStatus` are not
part of the vote. The result (`VoteResult`) is UNANIMOUS, MAJORITY,
DUPLEX_AGREE, SINGLE or NO_MAJORITY. The voter forwards the majority's
`ActuatorCommand` to hs-sim unchanged, so the command hs-sim receives is
one that two replicas computed. On NO_MAJORITY (two live replicas that
differ) it forwards the lowest live channel's command and counts the vote.

**A retransmitted frame.** hs-sim retransmits `SensorFrame(n)` when no
command came within 20 ms. The voter treats a frame with the tick it is
voting, or has voted, as a duplicate. If the vote of `n` is done, it
answers with the cached voted command. If not, it drops the duplicate.
**It never fans out a frame twice.** Retransmissions between the voter and
a replica are the voter's own (5.5).

**Crashes.** A replica's exit is seen by `waitpid`, in either pacing: the
channel is isolated (EXITED) at once, and the vote goes on without it.
No timeout is involved.

**As fast as possible** (CI, Monte Carlo):

* The voter waits for every live replica. Nothing a host does can change a
  vote.
* The **omission timeout** is 5 s of wall time. A healthy replica answers in
  milliseconds. #29 measured at most 165 ms for the planner wait at a load
  of about 15. FDIR-18 gates the answer time and the planner wait well
  below the timeout.
* An omission past the timeout on a channel carrying an injected hang (X2,
  X5; the runner tells the voter with `--injected-hang`) is isolated
  (OMISSION).
* **Any other afap omission is a host stall**, not a flight outcome: the
  process is alive, and nothing was injected. The voter shuts the run down,
  prints a host-stall summary and exits with exit code 7. The runner
  classes the run as a tool failure (#26's `tool_failure`, INVALID_RUN in
  section 7.2): flown again, counted against `max_tool_failures`, never a
  pass or a fail.

**Real time** (demos, the real-time cases of `sil-triplex`):

* The vote for tick `n` is due at its cycle deadline, `wall start + n` ms
  plus the 10 ms cycle budget minus the voter's own share.
* At the deadline, two agreeing answers are forwarded (MAJORITY or
  UNANIMOUS).
* With fewer than two agreeing at the deadline, the voter waits on, and the
  missed deadline is counted. If no live channel had answered by then, it
  counts as a **host overrun** (`VoterStatus.host_overruns`), which isolates
  nobody. It forwards as soon as two agree, or every live channel has
  answered, or the lag limit has passed.
* **Lag is measured against the leading replica**, not the clock. A live
  replica whose answer to frame `n` has not arrived `lag_limit_frames` (5)
  cycles, 50 ms, after the **first** answer to frame `n` is isolated
  (OMISSION). A stall of the whole host delays the leading replica too, so
  it isolates no channel. `VoterStatus.lag_frames` shows each channel's lag
  behind the leader.
* **Except a replica waiting on a PLAN_TAKE** (5.3). From frame `N + K`,
  where the stamp tells it to wait for its own plan, until it is back within
  `lag_limit_frames` of the leader, its limit is the planner-wait bound
  (1 s from the first answer to frame `N + K`), not 50 ms. The voter knows
  which replica waits: it is the one whose `plan_ready` was false in the
  majority's PLAN_TAKE decision. Its late answers are still compared with
  the recorded votes.
* **A late answer** (one that arrives after its frame's vote was
  forwarded) is never forwarded: hs-sim already has the voted command for
  that tick. The voter compares it with the recorded vote when it arrives.
  If it is equal, it changes nothing but the channel's answer time and lag.
  If it differs, the channel is isolated (MISCOMPARE or
  DIGEST_MISCOMPARE), as an on-time difference would be. A replica that is
  late every cycle is carried by the other two until its lag reaches the
  limit above; a whole host that is late is a host overrun, and the votes
  go out late but correct.
* With **no answer at all** the voter has nothing to forward, and it does
  not invent or hold a command. hs-sim retransmits and, after its own
  give-up, ends the run as it would end a simplex run with a silent fsw.

**The invariant: hs-sim and the replicas never give up before the voter
decides.**

| Pacing | The voter decides within | hs-sim gives up after | A replica gives up (`LOCKSTEP_LOST`) after |
|---|---|---|---|
| Simplex, afap (no voter) | n/a | 99 retransmissions × 20 ms ≈ 2 s (#29). #26 classes a give-up with fsw alive as a host stall | 2 s (`[executive] lockstep_timeout_s`) |
| Triplex, afap | crash: the next `waitpid`. Hang or host stall: 5 s | 749 retransmissions × 20 ms ≈ 15 s. The triplex runner sets this with hs-sim's retransmission option | 20 s (`[replica] lockstep_timeout_s`) |
| Triplex, real time | 50 ms after the first answer, plus the 10 ms cycle (a replica waiting on a PLAN_TAKE: 1 s, while the majority's votes keep hs-sim served) | 5 retransmissions × 20 ms ≈ 120 ms (today's default) | 20 s |

In afap, 15 s against 5 s leaves room for a stamp or control the voter is
still holding (5.5, 5.6), each bounded by the same 5 s. A replica idle
while another one stalls sees no frame for up to 5 s, which the 2 s simplex
`lockstep_timeout_s` would end. Replica mode therefore reads its own,
longer, limit.

### 5.5 Mismatch, isolation and the isolated channel

* **Any miscompare isolates at once.** One differing command, digest or
  `plan_due_tick` is enough (MISCOMPARE, DIGEST_MISCOMPARE): healthy
  replicas never differ, so there is no persistence count. The same goes
  for a crash (EXITED), an omission past the deadline (OMISSION), and a
  replica that refuses the handshake (HANDSHAKE).
* **Corrupted or lost datagrams are not faults.** A datagram that fails to
  decode (CRC) is dropped and counted. A frame not answered within 20 ms of
  wall time is sent again (`retransmissions`). A replica answers a frame it
  has already answered by re-sending its cached answer, without running the
  cycle again.
* **A replica halts itself** on a non-finite value: after each cycle and
  before it answers, it checks that the command and every double the digest
  covers are finite. If one is not, it exits with exit code 8 and sends
  nothing for that frame. The voter sees EXITED. This turns the commonest
  commission, a high-bit flip that makes a value huge or NaN, into an
  omission, which two channels tolerate. Simplex has no self-halt.
* **The isolated channel:**
  1. the voter stops sending it frames and kills the process by its PID;
  2. its answers, if any arrive, are ignored;
  3. `VoterStatus` shows ISOLATED with the reason and the tick;
  4. with `--rejoin` the voter restarts it for re-integration (5.8);
     otherwise it stays out for the flight.
* **The live replicas learn of it deterministically.** The voter sends
  each live replica a `ReplicaControl` with the isolated mask and an
  `isolated_apply_tick` (the next frame not yet sent). It repeats the
  control every 20 ms of wall time until that replica's
  `ReplicaControlAck`, and **sends that replica no frame at or after
  `isolated_apply_tick` before the ack**. Every live replica raises
  `CHANNEL_ISOLATED` at that tick, so their states stay identical and the
  ground sees the event once. The same hold applies to `live_from_tick`
  (5.8). A lost control datagram therefore delays a frame by 20 ms; it
  cannot split the replicas (X4b).
* **`CHANNEL_ISOLATED` is never command-blocking.** A channel loss must not
  nack a `LAND_AT` or change the flight in any other way.
* **Two live channels.** An omission or a self-halt leaves one (SINGLE),
  which flies on. A commission that stays finite (the two differ) is
  NO_MAJORITY: detected and counted, but not resolved. The voter cannot
  tell which replica is right, and it forwards the lowest live channel's
  command. That is the limit of "fail-safe where possible" for channels
  (section 1.2).

### 5.6 Commands: stamps, apply tick and acks

In triplex the ground's `Command` reaches the voter, not a replica. The
voter wraps the datagram, byte for byte, in a `CommandStamp` (kind COMMAND)
with `apply_tick` = the next frame tick not yet sent to any replica, plus
one frame. An uplink datagram longer than 64 bytes does not fit
`command_bytes`: the voter drops and counts it instead of truncating it. It
sends the stamp to every live replica and waits for each
`CommandStampAck`, repeating every 20 ms, before it sends that replica any
frame at or after `apply_tick`.

Each replica decodes the bytes with its own uplink path and pushes the
command into its command handler at the start of the `apply_tick` cycle, as
if it had arrived on its uplink port then. So every replica acks or nacks
it in the same cycle. The ground gets one `CMD_ACK` or `CMD_NACK` (5.7).
`VoterStatus.last_stamp_acked` shows how far each channel has acked. A
command sequence file (icd.md section 8.3) is read by every replica alike
and needs no stamp. The PLAN stamps of 5.3 use the same message, ack and
hold.

### 5.7 What the ground sees

* **One telemetry stream.** The replicas' downlinks are byte-identical
  (5.3). The voter forwards the **first copy of each (APID, sequence
  count)** to arrive from any live channel and drops later copies. It keeps
  a window of the sequence counts already forwarded per APID, so a count
  that wraps is new again. This gives no gap and no duplicate by
  construction, including a channel that crashes after sending part of a
  tick's telemetry. `VoterStatus.telemetry_channel` names the channel whose
  copy was forwarded most recently.
* **`VoterStatus`** (APID `0x140`) at 10 Hz of simulated time, and on every
  channel-state change. It carries per channel:
  * the state and the isolation reason and tick;
  * the miscompare, omission, retransmission and rejoin counts;
  * the lag behind the leading replica and the longest answer time;
  * the last stamp acked, the loop overruns and the longest planner wait;

  and the latest vote result, the host overruns and the pacing.
* The replicas' events (`CHANNEL_ISOLATED`, `CHANNEL_REJOINED`) arrive in
  the relayed stream.

### 5.8 Re-integration by replay

**The recording.** The voter's shell records every input it sends:
`SimHello`, every `SensorFrame`, every `CommandStamp` with its apply tick
(the PLAN stamps included, so every wall-clock decision is recorded), and
every `ReplicaControl` isolation notice. `LOOP_OVERRUN` is the voter's own
judgement and never enters a replica, so it needs no recording. The
recording lives in the shell, not in the `no_std` core. A `SensorFrame` is
about 460 bytes, so a 120 s flight at 100 Hz is about 5.5 MB. The shell
preallocates 12 MB at start, which also holds the stamps and controls, and
never grows it. A flight that would overflow it disables re-integration
(the channel stays isolated) rather than allocate.

**Catching up.** To re-integrate, the voter restarts the isolated replica
and sends it `ReplicaControl` with role CATCHING_UP and `live_from_tick` =
u64 max (not known yet). It then replays the recorded inputs as fast as
possible. Once the replica's answers are within 10 frames of the live tick,
the voter sets `live_from_tick` to a frame boundary 10 frames ahead of the
next frame not yet sent, in a new `ReplicaControl`, held until acked (5.5).
If the replica has not answered every frame before `live_from_tick` when
that frame is due, the voter moves `live_from_tick` 10 frames later and
keeps replaying. After 10 such moves the rejoin fails (REJOIN_FAILED), and
the channel stays isolated.

The replica's answers to replayed frames are compared with the recorded
votes. A difference is REJOIN_FAILED. When the replica has answered up to
`live_from_tick` it is LIVE again, joins the vote at that frame, and every
replica raises `CHANNEL_REJOINED`.

Because the replay follows the as-fast-as-possible rules (5.3) and the
recorded stamps, it reproduces the original states. The rejoined replica's
digest equals the majority's at the rejoin tick (FDIR-20).

**Not built yet.** hs-voter has no `--rejoin`: an isolated channel stays
out for the flight. `[rejoin] margin_frames` and `max_moves` in
`voter.toml` are reserved and unused until then; `recording_mb` is used
(the recording is kept). FDIR-20 is open.

## 6. Fault catalogue

Each case gives:

* the fault;
* the phase of its onset in the per-push `sil-fdir` sample (the weekly
  campaigns draw the phase, section 7.1);
* how it is detected, and the latency from onset;
* the outcome required;
* the test.

**Latency** is from onset to isolation, or to the fault being raised. "Masked"
means the median kept the fault out of the fused value before it was
isolated.

**Missions.** *Precision* is `precision_landing` with its sequence
(`ASCENT`, `HOVER`, `LAND_AT` at MET 14 s, `DIVERT`, `TERMINAL_DESCENT`).
*Hover* is the hover mission without `LAND_AT`, which ends in `DESCENT`.
*Abort* is the precision mission with a ground `ABORT` command 4 s into
`DIVERT`.

### 6.1 Sensor-unit faults (hs-sim, per unit)

| Id | Fault | Phase (mission) | Detection, latency | Outcome | Test |
|---|---|---|---|---|---|
| S1 | One gyro sample of 1e300 rad/s on one IMU (the stage-2 NaN case) | `HOVER` (precision) | implausible: excluded in its frame. Not isolated: one sample does not reach the persistence count | no effect on either estimator | `test_mm_ref` (unit C's sample); `sil-fdir` |
| S2 | IMU unit returns 1e300 (or NaN) from onset on | `ASCENT` (precision) | implausible, isolated after 3 frames (30 ms) | mission continues | `sil-fdir` |
| S3 | IMU unit gyro bias step 0.05 rad/s (one axis) | `ABORT` (abort) | cross-comparison: 60 ms, masked before | the abort lands | `test_mm_ref` (IMU B); `sil-fdir` |
| S4 | IMU unit lost (valid off for good) | `DIVERT`, mid-divert (precision) | no sample: takes no part from its first missed frame. Never isolated: counted unusable after one window (section 3.6) | the divert continues on two IMUs | `sil-fdir` |
| S5 | Receiver off by (15, 0, 8) m, for good | `HOVER`, 0.5 s in (precision: `HOVER` lasts 1.01–1.04 s before `LAND_AT`) | cross-comparison: 4 epochs, 0.3 to 0.4 s, masked before | mission continues; `LAND_AT` lands on the target pad | `test_mm_ref` (receiver C); `sil-fdir` |
| S6 | Receiver offset ramped to (15, 0, 8) m over 60 s | `HOVER` (precision); isolated in `DIVERT` | the east component passes 3 m 12 s after onset: isolated about 12.4 s after onset at 3.1 m, masked before | mission continues | `sil-fdir` |
| S7 | The same ramped over 20 s | `DIVERT` (precision) | about 4.4 s | mission continues | `sil-fdir` |
| S8 | Receiver without fix from onset (outage of one) | `DIVERT` (precision) | no sample. GNSS fuses two. Counted unusable after one window (0.5 s) | mission continues | `sil-fdir` |
| S9 | Receiver bias of 4 m east from power-on | pad (precision, every dispersion on) | on the pad, by the cross-comparison (CROSS_COMPARE, 0.65 s on seed 1): 4 m is over the 3 m east position threshold, and the calibration, which needs 2 s of epochs with all three receivers, never completes. A bias of 3 m or more is caught by CROSS_COMPARE before the calibration | `LAUNCH` refused (`SENSORS_NOT_READY`) | `test_fdir` (`Readiness.TheSequencedLaunchIsRefusedNotWaitedFor`); `sil-fdir` command case; `fdir_pad` campaign |
| S9c | Receiver bias of 2.5 m east from power-on, the receivers' own biases off (`precision_landing_gnss_unbiased.toml`) | pad (precision) | the calibration on the pad: isolated (CALIBRATION) when it completes, about 2.95 s after start: 2.5 m lies between `calibration_limit_m` (2 m) and the 3 m threshold | `LAUNCH` refused (`SENSORS_NOT_READY`) | `test_mm_ref` (the latency case, receiver B); `sil-fdir` command case |
| S10 | Altimeter reads 8 m long, for good | `TERMINAL_DESCENT` (precision) | cross-comparison: 5 samples, 0.05 s | mission continues | `test_mm_ref` (altimeter A); `sil-fdir` |
| S11 | Altimeter reads 0.4 m short from 0.8 m base height (#18's case, one unit) | `TERMINAL_DESCENT`, last 2 s (precision) | cross-comparison: 11 samples, 0.11 s, masked before | lands within the limits; the legs confirm touchdown | `sil-fdir`; #18 closed-loop |
| S12 | Altimeter returns NaN or a negative range beyond the margin | `DESCENT` (hover) | implausible, 3 samples | mission continues | `test_mm_ref` (altimeter C); `sil-fdir` |
| S13 | Second fault in one kind: S5 on receiver A, then a 0.1 m/s east ramp on receiver B | A 0.5 s into `HOVER` (as S5), B at `LAND_AT` (precision) | B passes the threshold. The tie-break isolates B once the filter clearly agrees with A; `GNSS_DISAGREE` (abort) only if DUPLEX_DISAGREE outlasts the tie-break's decision time (0.7 s, FDIR-7) | lands within the limits (fail-safe): on target if the tie-break decides first, by the abort otherwise | `test_mm_ref` (tie-break, slow-ramp case); `study_tie_break.py`; `sil-fdir` |
| S14 | Second fault in one kind: S3 on IMU A, then a 0.5 m/s² accelerometer bias on IMU B | A in `HOVER`, B in `DIVERT` (precision) | `SENSOR_ISOLATED` 110 (A, CROSS_COMPARE) in `HOVER`; `IMU_DISAGREE` within 60 ms of B's onset (20 ms measured), and the abort. The filter flies the mean of B and C, which carries half of B's bias (0.25 m/s², nav.md 12.4 step 6), so its GNSS innovations grow: `NAV_MONITOR` toggling bit 3 (the altimeter innovations) from 3.87 s after the abort, and bit 2 (the GNSS NIS) alone 5.15 to 6.25 s after it, then a reset of 2.6 to 3.0 m (`NAV_RESET`) and `NAV_INVALID` for 0.3 s 7.6 to 8.9 s after it, which latches the backup for the rest of the ABORT (section 4.3); `NAV_MONITOR` clears about 2 s later | abort with an arrest, lands within the limits away from the pad (`SAFE_ELSEWHERE`, measured 29 to 30 m off TP-1). The arrest on the filter leaves 0.24 to 0.56 m/s of true horizontal speed 8 s after the abort, which the descent on the backup removes: touchdown 0.01 to 0.04 m/s lateral, 0.51 to 0.53 m/s vertical (seeds 1-4, management on) | `sil-fdir` |

The ids are the per-push sample's names.

**S9 and S9c: the calibration window against the receivers' own biases.** The window
between `calibration_limit_m` (2 m east) and the cross-comparison's position threshold
(3 m east) is 1 m wide. Each receiver's own east bias is drawn with σ 0.3 m (bound
0.9 m), so a receiver's offset from the median, which the calibration judges, and its
distance to the other two, which the cross-comparison judges, each move by about
±0.4 m (σ) and by up to 1.8 m. Flown as the pad campaign flies S9 (precision,
headwind and crosswind, the unit drawn, every dispersion on), a 2.5 m pad bias was
caught by CALIBRATION in 27 of 50 flights, by CROSS_COMPARE in 9, and launched in
14, where the drawn biases took the offset under the 2 m limit. The 14 launched
flights cost nothing measurable: the calibration removes the offset, no isolation or
fault followed, and all 14 landed on target, 0.02 to 0.09 m from the pad centre
(fdir_campaign.py, `fdir_pad.toml` with S9 at 2.5 m, flights 1-100 at the commit
after #38). So the pad campaign keeps S9 at 4 m, refused on every flight by
CROSS_COMPARE, with the full dispersion, and the per-push sample adds S9c, at 2.5 m
on a scenario with the receiver-bias dispersion off. That removes the draws, not the
receivers' white noise (0.5 m per fix, vehicle.toml): a 5-fix window mean of a pair's
difference still has σ 0.32 m against the 0.5 m to the threshold, and the median the
calibration measures from leans about 0.28 m toward the biased receiver. Over 30 flights
of S9c (seeds of a scratch pad campaign, the unit drawn) CALIBRATION isolated it in 28;
one was isolated by CROSS_COMPARE (0.85 s) and one launched and landed on target. A
lower bias moves flights to launching, a higher one to CROSS_COMPARE, so 2.5 m is about
the best a 1 m window allows. The per-push flight is deterministic: seed 1 is
CALIBRATION, and it is S9c's gate.

### 6.2 Leg-sensor faults (hs-sim)

| Id | Fault | Phase (mission) | Detection, latency | Outcome | Test |
|---|---|---|---|---|---|
| L1 | One leg's switch closes for 20 ms | `HOVER` (precision) | below the debounce: ignored | nothing changes | fsw unit test; `sil-fdir` |
| L2 | One leg's switch stuck closed | `ASCENT`, from 2 s after liftoff (precision) | STUCK_CLOSED after the debounce, at once if above 1 m | `LEG_SENSOR_FAULT`; landing on the other legs | `sil-fdir` |
| L3 | One leg's switch stuck open | `ASCENT` onset, effect at touchdown (precision) | at touchdown: the others close | lands as nominal | `ClosedLoop.TwoWorkingLegsConfirmTheTouchdown`; `sil-fdir` |
| L4 | Every leg's switch stuck open (with three, the fourth confirms the estimate as in L3) | as L3 | `TOUCHDOWN_DISAGREE` after 0.5 s; the stalled descent (F3) confirms on the integrated thrust deficit | lands within the limits with about 37 kg of propellant or more at contact (1.97 s after contact with 78-91 kg, 2.87 s with 49.6 kg, 5.6 s with 37.6 kg); lighter, the engine burns on at its floor until the floor lifts the vehicle, which falls back at flameout: `HARD_IMPACT` (section 3.8) | `ClosedLoop.SwitchesStuckOpenTouchDownOnTheStalledDescent`, `ClosedLoop.SwitchesStuckOpenOnALowPropellantDescentTouchDown`, `ClosedLoop.SwitchesStuckOpenJustAboveTheF3LimitTouchDown`, `ClosedLoop.SwitchesStuckOpenBelowTheF3LimitBurnOutAndFall`, `ClosedLoop.ALightContactOnOneLegLandsAtOnce`; `sil-fdir` |
| L5 | One leg open on the pad | pad | OPEN_ON_PAD before `LAUNCH` (management on) | `LAUNCH` refused with management on; with it off nothing is judged and the flight goes as in stage 2 | fsw command test; `sil-fdir` command case |

### 6.3 Channel faults (triplex)

Injected through the replica's test port (`ReplicaInjectFault`, a test-only
port of a replica started with `--test-port`), at an exact tick, in
`DIVERT` of the precision mission unless the row says otherwise. Link
faults are injected by hs-voter's test hook (`--corrupt-link
channel:tick:direction` flips a byte of one datagram, `--drop-link
channel:tick:message` drops one).

| Id | Fault | Detection, latency | Outcome | Test |
|---|---|---|---|---|
| X1 | Replica B crashes at tick t | `waitpid`: EXITED at the next vote, in either pacing | isolated; `truth.csv` identical to the fault-free flight | `sil-triplex` |
| X2 | Replica B hangs (`--injected-hang B`) | omission: 5 s of wall time as fast as possible; 50 ms after the leading answer in real time | isolated; `truth.csv` identical | `sil-triplex` |
| X3 | Bit flip in a region of replica C's state (`NAV_STATE`, `NAV_COVARIANCE`, `BACKUP_ESTIMATOR`, `CONTROLLER`, `GUIDANCE`), one case each | digest miscompare in the same cycle (0 frames), or EXITED if the flip made a value non-finite | isolated, or no effect if the flipped word is overwritten before the hash; `truth.csv` identical either way | `sil-triplex` |
| X4a | One corrupted datagram, voter → replica and replica → voter | dropped on its CRC; retransmitted after 20 ms | no isolation; `truth.csv` identical | `sil-triplex` |
| X4b | After X1, the `ReplicaControl` to replica C is dropped once | no ack: repeated after 20 ms; C gets no frame at or after `isolated_apply_tick` before its ack | no isolation of C; A and C raise `CHANNEL_ISOLATED` at the same tick; digests equal; `truth.csv` identical | `sil-triplex` |
| X4c | A `CommandStamp` to replica A is dropped once (`sil-triplex` uplinks a `NOOP` with hs-voter's `--uplink`: a second `LAND_AT` would change the flight its `truth.csv` is compared with) | as X4b, for the stamp | every replica applies the command at the same tick; one ack on the ground | `sil-triplex` (FDIR-19) |
| X5 | X1, then a crash of a second replica | `waitpid` | one channel flies (SINGLE); `truth.csv` identical | `sil-triplex` |
| X6 | X1 with `--rejoin` | n/a | B rejoins by replay; digest equal; UNANIMOUS after | `sil-triplex` (not flown yet: hs-voter has no `--rejoin`) |
| X7 | Real time: every replica stopped together for 30 ms (hs-voter's `--stop-replicas tick:ms` sends SIGSTOP to the three in one `kill`, SIGCONT after 30 ms) | missed deadlines, counted as host overruns | no isolation; `host_overruns` > 0 | `sil-triplex` (real time) |
| RT | Real time, no fault: the fault-free flight paced by hs-sim's clock | none | lands; no channel isolated; downlinks byte-identical; answer times, deadline misses and host overruns reported, not gated | `sil-triplex` (real time) |

A bit flip in the high bits of a double turns it into a large or
non-finite number. The self-halt or the digest catches it. One in the low
bits may change no command for many cycles; the digest catches it in the
cycle of the flip. A flip into a word that the cycle recomputes before the
hash (a scratch value, an output) leaves no trace, and has no effect.

The voter-core unit tests (voter PR) also cover the PLAN_TAKE and PLAN_LATE
majorities of section 5.3 and an afap host stall (a replica stopped for 6 s:
exit code 7).

### 6.4 Common-mode GNSS drift (hs-sim)

| Id | Fault | Phase (mission) | Detection | Outcome | Test |
|---|---|---|---|---|---|
| C1 | Every receiver drifts together at 0.05 m/s east from onset | `HOVER`, 9 s after liftoff (hover, with a 60 s hover) | no cross-comparison can catch it. Monitor bit 0 once `|b_p,E|` exceeds 1.5 m (5 × 0.3 m): 39.5 to 47.9 s after onset in the reference study | warning within 50 s of onset; `LAND_AT` refused once set; lands within the limits, off its start point by about 0.3 × the drift | `sil-fdir` (per push); weekly sensor-fault campaign, reported separately from the bound |

### 6.5 Named cases

The cases the stage-3 brief names, and where they are:

| Case | Catalogue |
|---|---|
| The 1e300 gyro sample | S1, S2; relay case R1 (common-mode) |
| The 60 s receiver ramp | S6; relay case R5 |
| The persistent 15 m offset in `HOVER` | S5; relay case R2 |
| An altimeter offset | S10; relay case R3 |
| The #18 under-read | S11, with the legs (section 3.8) |
| An IMU loss mid-divert | S4 |

### 6.6 Stage-2 relay faults as regression cases

`hs-fsw-fault-relay` sits between hs-sim and hs-fsw and corrupts the frames
fsw receives (fsw/README.md, "Sensor faults in hover"). Since protocol 4 it
corrupts unit A's view and copies it into every unit. Its faults are
therefore **common-mode**: management sees three agreeing units, and the
filter's gates and the fallback descent handle them as in stage 2. It
offsets the GNSS position and leaves the Doppler velocity true (section
4.3).

| Id | Relay case (stage 2) | Stage-3 requirement |
|---|---|---|
| R1 | 1e300 gyro (closed-loop harness) | `NAV_INVALID` abort, fallback, safe |
| R2 | receiver off by (15, 0, 8) m for 3 s / for good | as stage 2 in `HOVER`; safe in every phase (FDIR-13). The per-push case flips the vertical part to −8 m, which is the one that discriminates (4.5) |
| R3 | altimeter 8 m long | likewise; per push in `TERMINAL_DESCENT` (4.5) |
| R4 | receiver ramp over 20 s | likewise |
| R5 | receiver ramp over 60 s | likewise |
| R6 | GNSS outage 3 s / 8 s | `GNSS_LOST` abort, safe in every phase; per push in `DIVERT` (4.5) |

`sil-faults` keeps flying them in `HOVER` unchanged. The relay-fault Monte
Carlo of section 7 draws them in every phase.

## 7. Monte Carlo acceptance

### 7.1 Campaigns

| Campaign | Flights | Mission | Fault per flight | fsw | Cadence | Gate |
|---|---|---|---|---|---|---|
| Sensor-fault | 3000 | precision, dispersed, wind; the hover and abort missions for the `DESCENT` and `ABORT` onsets | one draw from the airborne single faults S1-S8, S10-S12 and L1-L4 (uniform over cases), unit uniform | simplex, management on | weekly | FDIR-23: bound ≥ 99 % |
| Pad cases | 100 (50 each) | precision, dispersed | S9, L5 | simplex, management on | weekly | every one refused; reported separately, outside the bound |
| Common drift | 100 | hover, 60 s | C1 with a drawn rate (0.02 to 0.1 m/s) and onset | simplex, management on | weekly | reported separately, outside the bound (FDIR-10) |
| Second-fault | 300 | as sensor-fault | S13 or S14 (100 each, by flight index), or two single faults drawn in turn (100): the second after the first's isolation, same kind on another unit or another kind | simplex, management on | weekly | FDIR-24: bound ≥ 97.0 % |
| Relay-fault | 1000 | precision, dispersed, wind | one draw from R2-R6 | simplex | weekly | FDIR-13: bound ≥ 98.0 % (on: #30 and #26 merged) |
| Fault-free control | 1000 | as sensor-fault | none | simplex, management on | weekly | FDIR-4: 0 isolations, 0 stage-3 faults |
| Triplex | 500 | precision, dispersed | one draw from X1-X4 | triplex | weekly | 500 of 500 safe, `truth.csv` identical |
| `sil-fdir` sample | 46 | as each case's row in section 6; the height cases the long mission of 4.3 | S1-S14, S9c, L1-L5 and C1 once each (seed 1); the three abort cases of 4.5 on seeds 1-3; the height cases H1-H4 of 4.3 on seeds 1-2, management off and on | simplex; management on, the abort cases off (4.5) | per push | every flight safe; the mode and fault gate; the NEES check; the height cases land with the 40 kg reserve |

**Onsets cover every phase.** The runner flies the fault-free flight of the
seed first. It draws the phase uniformly among `ASCENT`/`HOVER`, `DIVERT`,
`DESCENT`, `TERMINAL_DESCENT`, the last 2 s before touchdown and `ABORT`,
then the onset uniformly within that phase's span in the fault-free flight.
A `DESCENT` draw flies the hover mission, and an `ABORT` draw the abort
mission (section 6). Each flight records the phase drawn, so the results
can be split by phase.

**The NEES check.** In every `sil-fdir` flight with an IMU isolation, the
filter's normalised estimation error squared over the 2 s after the
isolation stays within its 99 % chi-square bound for the filter's error
dimension. This confirms that the bias widening of nav.md section 12.7
covers the set change.

Dispersions are those of the stage-2 dispersed scenarios plus the sim PR's
per-unit spreads: each unit's bias, misalignment and receiver bias are drawn
per flight.

### 7.2 Outcome classes

Each flight gets one class: the simulator's verdict, judged at every contact
through its `touchdown_envelope` and its pad contacts. The classes map onto #26's
run classes, which the runner reports:

| Class | Definition | #26 class | Safe |
|---|---|---|---|
| ON_TARGET | at rest on the ground with the engine off (hs-sim's `landed`), on the target pad within the precision bounds, every contact within the touchdown limits | `on_target` | yes |
| SAFE_ELSEWHERE | as ON_TARGET but away from the target (abort, abandoned divert, refused `LAND_AT`); or an abort before or at liftoff that ended on the launch pad: hs-sim's `settled_on_pad`, every pad contact within the limits, and fsw `LANDED` | `degraded` | yes |
| REFUSED | the fault refused `LAUNCH` on the pad (S9, L5) as required | `degraded` | yes (pad cases only) |
| HARD_LANDING | a contact outside the limits, a touchdown or a pad contact (hs-sim's `hard_touchdown`) | `crash` | no |
| LOST | crash, out of bounds, or tip-over; or fsw crashed in flight (`fsw_crash`: killed by a signal or exited with an error before hs-sim ended the run, which afap pacing would otherwise end as a host stall) | `crash` | no |
| FALSE_LANDED | `LANDED` reported above the ground (#18's signature) | `crash` | no |
| TIMEOUT | the scenario ended with the vehicle still airborne, or on the ground but not at rest with the engine off | `timeout` | no |
| INVALID_RUN | the run did not complete for a host reason: a port clash, a tool's process killed, a host stall (5.4), never an fsw crash | `tool_failure` | flown again, not counted; at most `max_tool_failures` |

The class is the simulator's verdict. fsw's own touchdown report (`LANDED`,
`HARD_IMPACT`, judged on its estimate) never sets one: a vehicle that came to rest
within the limits after fsw reported `HARD_IMPACT` (fsw then stays in `ABORT` with
the engine off, never `LANDED`) is classed by where it came to rest, ON_TARGET
included. The one place fsw's `LANDED` counts is the launch pad, where it tells an
abort that ended from a vehicle still on the pad.

**The pad rules** (hs-sim, docs/sim/models.md "Pad contact" and "Settled on the
pad"). A vehicle that lit its engine but never flew (its base never rose the 0.15 m
that arms the touchdown) and is at rest with the engine off for the settle time
ends the run as `settled_on_pad`, not at the duration limit. Every leg contact after
liftoff (50 contact-free ticks) but before the touchdown is armed is a pad contact,
judged against the touchdown limits like a touchdown; one outside them ends the run
as `hard_touchdown`. A hop shorter than the 50 ticks never counts as a liftoff and is
not judged: it rises a few millimetres. Such a flight is SAFE_ELSEWHERE when fsw
reported `LANDED`, and TIMEOUT otherwise.

Each campaign reports the two
disagreements, outside any gate: fsw reported `HARD_IMPACT` with the truth inside
the limits, and the truth outside the limits with no `HARD_IMPACT` from fsw (the
direction that matters).

### 7.3 The bound

The **safe fraction** is (ON_TARGET + SAFE_ELSEWHERE) / flights. REFUSED
counts only in the pad cases, which are outside the bound. The claim is
the **Clopper-Pearson one-sided 95 % lower bound** on it: the `p_L` with
`P(X ≥ safe | n, p_L) = 0.05`, that is, the 5 % quantile of
`Beta(safe, n − safe + 1)`. It is #26's `[gate] min_success_lower_bound`.

| Flights | Bound with 0 / 1 / 5 / 20 unsafe |
|---|---|
| 46 (per push) | 93.7 % / 90.1 % / 78.5 % / 43.4 % |
| 300 | 99.01 % / 98.43 % / 96.53 % / 90.46 % |
| 500 | 99.40 % / 99.05 % / 97.91 % / 94.24 % |
| 1000 | 99.70 % / 99.53 % / 98.95 % / 97.11 % |
| 3000 | 99.90 % / 99.84 % / 99.65 % / 99.03 % |

**Acceptance.**

* **FDIR-23**: the sensor-fault campaign's bound is at least 99 %, no more
  than 20 unsafe flights in 3000.
* **FDIR-13**: the relay-fault campaign's bound is at least 98.0 %, no more
  than 12 unsafe flights in 1000. The stage-2 relay baseline is 896 of
  1000 (87.87 %, flown on #29). With the safe abort's fixes, the
  investigation measured
  1000 of 1000 (99.70 %).
* **FDIR-24**: the second-fault campaign's bound is at least 97.0 %, no
  more than 3 unsafe flights in 300.
* The control campaign: 0 isolations and 0 stage-3 faults in 1000 flights
  (FDIR-4).
* The triplex campaign: 500 of 500 safe, with `truth.csv` identical to the
  fault-free flight of the same seed, since a channel fault must not change
  the flight at all.
* The per-push sample makes no statistical claim. It is a regression gate:
  every flight safe.

### 7.4 CI budget

Per push, CI takes about 9 min of wall time today. The longest path runs
through the nav cross-check cells. Stage 3 keeps it under about 12 min:

| Job (per push) | Adds | Wall time (estimated) |
|---|---|---|
| `sil-fdir` | 46 flights of about 3 s each (C1 about 6 s, the 16 height flights about 4.5 s; the 16 took 0.3 min with 4 jobs), the catalogue cases with management on, with the mode, fault, NEES and reserve gates | about 2 min with the build, in parallel |
| `sil-triplex` | 3 fault-free triplex flights, X1-X7 and RT | about 2 min, in parallel |
| `sil-faults` | none: the three abort cases of 4.5 moved to `sil-fdir` (9 flights fewer) | under 30 s less |
| `nav-crosscheck` | the management vector in the Rust and C++ replays (seconds); the `sil-fdir` logs in two cells of their own (`fdir`, both passes; 29 logs, S2 excepted, nav.md section 10.3) | the fdir cells took 2.2 and 3.6 min with their builds (default, variant), the others 2.0 to 2.7 min; the cells end before the fsw jobs do |
| fsw and Rust tests | management, legs, digest, voter-core unit tests | under 1 min in the existing jobs |

The new jobs run beside the existing ones and are shorter than the current
longest path, so the total stays near 9 min. The weekly campaigns run in a
separate scheduled workflow (the Monte Carlo runner's), with
`--port-base 47000` and its own ports per flight (sil.md, "Port bases").
Measured on the SIL PR's branch: `sil-fdir` took 1.8 min with its build, and
the whole CI run 10.6 min, its longest path the fsw jobs (debug and
clang-tidy), not the cross-check.

### 7.5 README metrics

The README's stage-3 section reports:

* the sensor-fault campaign: safe fraction and its 95 % lower bound, split by
  outcome class and by the phase of onset;
* the pad cases and the common drift, separately;
* the second-fault campaign: the same as the sensor-fault campaign;
* the relay-fault campaign: the same, next to the stage-2 relay baseline
  (896 of 1000, 87.87 %, flown on #29);
* the fault-free control: isolations and stage-3 faults (target 0 of 1000);
* the triplex campaign: safe flights, flights with `truth.csv` identical, and
  the channel-fault detection latency;
* the detection latency of each catalogue case of section 6.1, measured;
* the voter's overhead: the median and largest added wall time per cycle in
  real time.

## 8. Telemetry for the ground views

The dashboard views are built by the ground PR. This PR defines the
messages, and hs-ground accepts and counts them.

| View | Needs | From |
|---|---|---|
| Flight (existing) | mode, state, faults, events | `TelemetryState`, `TelemetryEvent` (unchanged; in triplex the host fields are 0) |
| Sensors (new) | per kind: set status; per unit: health, isolation reason, test statistic against its threshold, excluded count; GNSS calibration offsets; legs: raw contact, disqualified, debounced count | `SensorHealth` (10 Hz) |
| Navigation (extended) | `b_p` with its sigma, `b_h` with its sigma, the monitor flags, the gimbal trim | `SensorHealth`; `TelemetryState` for the rest |
| Voter (new, triplex) | per channel: state, reason, isolation tick, miscompares, omissions, retransmissions, rejoins, lag, answer time, last stamp acked, loop overruns, planner wait; the relayed channel; vote result and counts; host overruns; pacing | `VoterStatus` (10 Hz and on change) |
| Event log (existing) | `SENSOR_ISOLATED`, `GNSS_CALIBRATED`, `NAV_MONITOR_CHANGE`, `LEG_CONTACT`, `CHANNEL_REJOINED`; the faults 11 to 18, and `PLANNER_OVERRUN` (10, #29) | `TelemetryEvent` |

Downlink messages decode enums **open**: a newer fsw's unknown value shows
as `UNKNOWN(n)`. Telecommands and the lockstep and triplex link messages
decode **strict** (icd.md section 7).

## 9. Work breakdown

### 9.1 This PR: the contract and the stubs

* the interface: protocol 4, the per-unit `SensorFrame` with leg sensors,
  `SensorHealth`, `VoterStatus`, the triplex messages (with
  `ReplicaControlAck` and the PLAN stamps), and the new `InfoCode`,
  `FaultCode` (11 to 18, after #29's 10) and other enums, regenerated with
  the golden vectors;
* the configuration: vehicle schema 4 (per-unit sensors and leg sensors,
  over #27's leg layout), nav schema 3 (management and monitors) and
  fsw.toml `[legs]`, validated strictly by hs-sim, fsw and the Python tools;
* nav.md section 12, with the Python reference (`tools/nav/mm_ref.py`), the
  reference vector and its tests, the tie-break study, and sensor log
  format 2 in all three replay tools;
* this document.

The stubs that keep `main` green:

* **hs-sim** fills units B and C with unit A's sample and models the leg
  switches (section 3.2).
* **fsw** reads unit A only. It sends `SensorHealth` with management off
  (NOT_MANAGED, the leg contacts, `b_p`, `b_h` and the trim filled in) and
  raises nothing new.
* **hs-nav and fsw** refuse `management.enabled = true` (exit 2).

Stage-2 flights, gates and the cross-check are bit-identical (FDIR-1).

### 9.2 Later PRs

| PR | Builds | Depends on |
|---|---|---|
| **#29** (planner thread) | the planner thread and handoff, `PLANNER_OVERRUN` = 10, `DIVERT_ABANDONED` reason 5, hs-sim's afap retransmissions (99) | merged (5bae1ba) |
| **#26** (Monte Carlo runner) | the runner, the outcome classes and `[gate]` keys of section 7, the host-stall classification | merged (9986d12) |
| **safe abort (#30)** | F1-F3 (section 4): the tip-over plausibility, the arrest, the stalled-descent touchdown; the per-push abort cases in `sil-faults`; if it merges after #26, #26's relay gate raised to 0.98 and its relay baseline regenerated (4.2) | merged (c3868a8) |
| **sim** | `sim/src/sensors.rs`, `sim/src/faults.rs` (new), the scenario fault tables, `docs/sim/models.md` | merged (#32, 998acd7) |
| **Rust nav** | `crates/hs-nav` (management module), `crates/hs-navcfg` (accepts `enabled = true`), `tools/nav-replay` | merged (#33, 3d4c045) |
| **fsw nav** | `fsw/src/nav/management.cpp` (new), `fsw/include/hoverslam/nav/management.hpp` (new), `fsw/src/nav_estimator.cpp`, the backup's fused input | merged (#35, 0fefb0c) |
| **touchdown (#18)** | the touchdown confirmation with the legs (the touchdown detector and `ImpactMonitor`); the legs-only engine cut and the tip-over check after contact (4.2) | merged (#34, 9ec8427) |
| **fsw FDIR** | faults 11 to 17, readiness, redundancy, leg disqualification, the `SensorHealth` values; the abort's lower-height rule, its height-disagreement gate and the commit height (4.2) | merged in two parts: #38 (39b5132; faults 11 to 15, readiness, redundancy, `SensorHealth`) and #39 (50815e2; leg disqualification FDIR-12, readiness value 3, the lower-height rule with its propellant bound) |
| **voter** | `voter/` (new crates `hs-voter-core`, `hs-voter`), `fsw/src/replica.cpp` (new), replica mode, stamps, the test port, the digest registry, its tripwire (5.3) and its test, the self-halt | merged (#36, 7839c5b) |
| **SIL** | `tools/sil/` fault campaigns, `.github/workflows/ci.yml` (`sil-fdir`, `sil-triplex`), the weekly workflow, `docs/sil.md`, the README's stage-3 metrics | this PR |
| **ground** | `ground/src/view.rs`, `ground/web/` (Sensors and Voter views) | merged (#31, 6915b58) |

**Shared files.** These files are edited by more than one PR. The owner
reviews every other PR's hunks in the file and resolves conflicts there.
The PRs merge in the order given, and each later PR rebases on the earlier
ones. Generated files are never edited by hand: a PR that changes
`messages.toml` regenerates them.

| File | Edited by | Owner | Merge order |
|---|---|---|---|
| `fsw/src/config.cpp`, `fsw/include/hoverslam/config.hpp`, `fsw/config/fsw.toml`, `fsw/tests/test_config.cpp` | #29 (planner keys); this PR (`[legs]`); #30 (`[abort]`, `[touchdown] stall_*`); touchdown (uses `[legs]`); fsw nav (accepts `enabled`); fsw FDIR; voter (`[replica]`) | fsw FDIR | #29, this PR, #30, touchdown, fsw nav, fsw FDIR, voter |
| `fsw/src/flight_computer.cpp` (and its header) | #29; #30 (`ABORT` entry, the arrest); touchdown (the engine cut on the legs); fsw FDIR (readiness, redundancy, legs, `SensorHealth`); voter (stamp injection, `CHANNEL_ISOLATED`, the digest registry, host fields in replica mode) | fsw FDIR | #29, #30, touchdown, fsw FDIR, voter |
| `fsw/src/fault_monitor.cpp` (and `kCount`) | #29 (`PLANNER_OVERRUN`, `kCount` 19); fsw FDIR (11 to 17); voter (18, no `LOOP_OVERRUN` in replica mode) | fsw FDIR | #29, fsw FDIR, voter |
| `fsw/src/executive.cpp` | #29 (the afap planner wait); voter (replica mode, test port, self-halt) | voter | #29, voter |
| `fsw/src/guidance.cpp` | #30 (the arrest, the stall confirmation); touchdown (the touchdown detector, `ImpactMonitor`) | #30 | #30, touchdown |
| `fsw/src/estimator.cpp` (the backup) | #30 (the velocity source after a GNSS-triggered abort); fsw nav (the fused frame as input, FDIR-3) | fsw nav | #30, fsw nav |
| `interface/messages.toml` and the generated files | #29 (`PLANNER_OVERRUN`); this PR (protocol 4); any later change | this PR until it merges, then the PR that changes it | #29, this PR |
| `sim/scenarios/*.toml` | #27 (merged: the leg layout); sim (fault tables); SIL (campaign scenarios) | sim | sim, SIL |
| `sim/src/lockstep.rs` | #29 (afap retransmissions); voter (the triplex give-up option) | voter | #29, voter |
| `tools/sil/hs_sil.py` | #26 (the runner, the classes); this PR (`FAULT_CODES`); SIL | SIL | this PR after #29, #26, SIL |
| `fsw/tests/sil_faults.py`, `.github/workflows/ci.yml` | #30 (the per-push abort cases); #26; SIL (`sil-fdir`, `sil-triplex`) | SIL | #30, #26, SIL |

**Order:** #29, then this PR; #26 and #30; then sim, Rust nav,
fsw nav, touchdown and ground in parallel; then the voter, with the digest
tripwire, **before** fsw FDIR; then fsw FDIR; SIL last. The voter merged
ahead of fsw FDIR so that fsw FDIR's new state is registered under the
tripwire rather than after it.

**The registry rule.** Every member of a class the digest registry covers
(`fsw/src/replica.cpp`, `StateAccess`) is either in its object's field
list or on the exclusion list there, with the reason it stays out (a
configuration value, a host measurement, a test hook, or state hashed
elsewhere). A PR that adds, removes or moves such a member updates the list
in the same PR, then the class's pinned size and the golden digest in
`fsw/tests/test_replica.cpp`. The tripwire enforces it on the CI
toolchain: a size pin fails the build when a class changes size, and the
golden digest, which fills every scalar from its byte offset, fails the
test when a field list drops, adds or reorders a member.

## 10. Where each key and constant lives

Every number this document gives a name, with its home. "This PR" means
the key exists now; the others are declared by the PR named, in that file.

| Key or constant | Value | Home | Declared by |
|---|---|---|---|
| Thresholds, windows, persistence, calibration limits, `tie_break_separation`, `set_change_misalignment_rad`, the monitors | nav.md 9.1 | `config/nav.toml` (nav schema 3) | this PR |
| Per-unit mounts, misalignments, antennas, latencies, ranges, biases; `[sensors.legs] closure_compression_m` | vehicle.toml | `config/vehicle.toml` (vehicle schema 4) | this PR |
| `[legs] debounce_cycles` | 5 | `fsw/config/fsw.toml` | this PR |
| `[legs] stuck_closed_height_m`, `stuck_closed_after_liftoff_s` | 1.0 m, 2.0 s | `fsw/config/fsw.toml` | this PR |
| `[legs] legs_required`, `touchdown_disagree_s` | 2, 0.5 s | `fsw/config/fsw.toml` | this PR (used by the touchdown PR: `legs_required` on the routes that do not trust the estimate; the estimate route needs one closed leg, a fixed rule, `TouchdownJudge::kEstimateLegs`) |
| `[abort] arrest_*`; `[touchdown] stall_*` | section 4.2 | `fsw/config/fsw.toml` | #30 |
| `[abort] commit_height_m` (the bound of the lower-height rule), `height_disagree_fixes`, `height_disagree_gate_m` | 8 m, 10 fixes, 4.0 m | `fsw/config/fsw.toml` | fsw FDIR |
| `[replica] lockstep_timeout_s` | 20 s | `fsw/config/fsw.toml` | voter |
| Omission timeout (afap), lag limit, the lag limit of a replica waiting on a PLAN_TAKE, link retransmission interval, rejoin margin and moves, recording size | 5 s, 5 frames, 1 s, 20 ms, 10 frames and 10, 12 MB | `voter/config/voter.toml` (strict, as fsw.toml) | voter |
| hs-sim's retransmissions in triplex afap | 749 | hs-sim option, set by the triplex runner | voter |
| Exit codes 7 (voter: host stall) and 8 (replica: self-halt on a non-finite value) | 7, 8 | icd.md section 6.6 | voter |
| `CommandStamp` and `ReplicaControl` repeat interval; the 64-byte command limit | 20 ms, 64 bytes | `interface/messages.toml` (protocol 4) | this PR |
| Monte Carlo sizes, phase strata and gates | section 7 | the campaign files of `tools/sil/` and #26's `[gate]` keys | SIL, #26 |
