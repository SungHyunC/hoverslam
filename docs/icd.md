# hoverslam Interface Control Document

| | |
|---|---|
| Status | Baseline for stage 2 (navigation filter and divert to a target pad), with the stage-3 contract (fault tolerance, [fdir.md](fdir.md)): the messages, codes and ports of stage 3 are defined; fsw reads unit A of each sensor, sends `SensorHealth` with measurement management off and raises none of the stage-3 codes yet (fdir.md section 9) |
| Protocol version | 4 (`meta.protocol_version` in `interface/messages.toml`). 4 made `SensorFrame` carry three units of the IMU, the GNSS receiver and the altimeter and one touchdown switch per leg (section 6.2), and added `SensorHealth`, the triplex messages (`CommandStamp`, `CommandStampAck`, `ReplicaStatus`, `ReplicaControl`, `ReplicaControlAck`, `ReplicaInjectFault`, `VoterStatus`), the `NackReason` `SENSORS_NOT_READY`, the fault codes 11-18 (10 is the planner thread's), the info codes 16-20 and the enums of measurement management and the voter. 3 added the altimeter and GNSS timing fields to `SensorFrame`, `Command.pad_id` and `LAND_AT`, the `DIVERT` and `TERMINAL_DESCENT` modes, the navigation and guidance fields of `TelemetryState` and the `GuidancePlan` message. 2 made `TelemetryEvent.code` the `InfoCode` enum and the downlink messages decode enums open (section 7) |
| Packet definitions | [`interface/messages.toml`](../interface/messages.toml) (normative), [messages.md](messages.md) (generated field tables) |
| Related | [nav.md](nav.md): navigation filter, measurement management, sensor replay log and nav output formats; [fdir.md](fdir.md): stage-3 fault tolerance, triplex fsw and the voter; [`config/site.toml`](../config/site.toml): landing pads (section 11) |
| Parties | `hs-sim` (simulator, Rust), `hs-fsw` (flight software, C++), `hs-ground` (ground station, Rust + web dashboard); in triplex (stage 3) `hs-voter` (Rust) between them and three `hs-fsw` replicas |

This document fixes how the three processes talk to each other: transport,
framing, timing, the lockstep protocol, telemetry and commanding. Field-level
layouts live in `messages.toml`; anything here that conflicts with it is a bug
in this document.

The key words MUST, SHOULD and MAY are used as in RFC 2119.

## 1. Conventions

| Item | Convention |
|---|---|
| Units | SI everywhere: m, s, kg, N, Pa, rad. Field names carry the unit as a suffix (`_m`, `_mps`, `_mps2`, `_radps`, `_rad`, `_pa`, `_kg`, `_us`). Dimensionless values (`throttle`, quaternions) have unit `1`. |
| World frame | ENU (x east, y north, z up), origin at the pad center on the ground. Flat, non-rotating Earth for stage 1. |
| Body frame | Origin at the center of mass, +z along the vehicle axis toward the nose; +x and +y complete a right-handed frame (x and y are fixed to the airframe, not to the gimbal). |
| Attitude | Quaternion, scalar first, Hamilton convention, `q = (w, x, y, z)`, rotating body-frame vectors into the world frame: `v_world = q ⊗ v_body ⊗ q*`. Identity means body axes coincide with world axes (vehicle upright). |
| Angular rate | Body rate of the body frame relative to the world frame, expressed in body axes. |
| Gimbal | Two angles `(δx, δy)` in rad: rotation of the thrust line about body +x, then about body +y. Thrust direction in body axes: `d = (sin δy · cos δx, −sin δx, cos δy · cos δx)`. Zero gimbal: thrust along +z (pushes the vehicle up). The force acts at the gimbal point `engine.gimbal_point_body_m` (2.5 m below the CoM), so torque `τ = r_gimbal × F`. |
| Specific force | Accelerometer output `f = a − g` in body axes; at rest on the pad it reads about `(0, 0, +9.81)`. |
| Altimeter | Slant range along body −z from the sensor mount `sensors.altimeter.mount_body_m` to the ground plane z = 0. The beam has no return (`altimeter_valid` false) when the range exceeds `max_range_m` or the beam is more than `max_incidence_rad` from vertical, and on a random dropout (`dropout_probability`). Samples are taken at `rate_hz`, which divides the 100 Hz frame rate. |
| Pads | Landing pads are fixed points on the ground plane listed in [`config/site.toml`](../config/site.toml) (section 11). The launch pad is at the world origin; stage 2 adds a target pad about 50 m away at (40, 30, 0). A pad is named on the wire by its `id` (1..255, 0 = no pad). |
| Altitude | Height of the base center (center of the landing-gear plane) above the pad, **not** the CoM height: `h = p_com.z + (R_body_to_world · (0, 0, −com_height_above_base_m)).z`, with `geometry.com_height_above_base_m` from `config/vehicle.toml` (3.0 m). It reads 0 when the vehicle sits on the pad. This definition applies to `Command.target_altitude_m`, `TelemetryState.target_altitude_m`, every altitude shown to an operator, and run-summary altitude statistics. Position and velocity fields (`position_m`, `position_est_m`, `gnss_position_m`, velocities) remain CoM (or antenna) quantities. |
| Throttle | Fraction of `engine.max_thrust_n`, 0..1. While the engine runs, the plant clamps it to `[throttle_min, throttle_max]` = [0.4, 1.0]. |

Vehicle parameters (mass, inertia, engine, sensors, limits) come from
[`config/vehicle.toml`](../config/vehicle.toml), the single source read by both
sim and fsw. The site (pads) comes from [`config/site.toml`](../config/site.toml),
read by sim, fsw and ground (section 11). Both are read strictly: an unknown,
missing or mistyped key is a configuration error (exit code 2).

## 2. Transport and ports

All links are UDP over IPv4 loopback (`127.0.0.1`). One datagram carries exactly
one packet; packets are never split or concatenated. Receivers MUST use a
buffer of at least 1024 bytes (`kMaxDatagramSize` / `MAX_DATAGRAM_SIZE`) and
MUST drop datagrams that fail to decode (and count them).

Every process takes `--port-base` (default **47100**); all ports are fixed
offsets from it so several SIL runs can execute in parallel (stage 3 Monte
Carlo) by giving each run its own base.

| Port (default) | Offset | Bound by | Receives | Sent by |
|---|---|---|---|---|
| 47100 | +0 | fsw | `SimHello`, `SensorFrame`, `SimShutdown` | sim |
| 47101 | +1 | sim | `FswHelloAck`, `ActuatorCommand`, `FswShutdownAck` | fsw |
| 47200 | +100 | ground | `TelemetryState`, `TelemetryEvent`, `GuidancePlan`, `SensorHealth`; in triplex also `VoterStatus` | fsw (in triplex: hs-voter) |
| 47201 | +101 | fsw | `Command` | ground |
| 47210 | +110 | ground | `TruthState` (optional) | sim |
| 47280 (TCP) | +180 | ground | HTTP + WebSocket for the web dashboard | browser |

**Triplex** (fdir.md section 5.1): hs-voter binds +0 and +101 and sends to
+1 and +100 in fsw's place, so hs-sim and hs-ground do not change. Replica
`k` (channel A = 0, B = 1, C = 2) uses the block `P_k = base + 120 + 10k`:

| Port (default) | Offset | Bound by | Receives | Sent by |
|---|---|---|---|---|
| 47220, 47230, 47240 | `P_k` + 0 | replica `k` | `SimHello`, `SensorFrame`, `SimShutdown`, `CommandStamp`, `ReplicaControl` | voter |
| 47221, 47231, 47241 | `P_k` + 1 | voter | `FswHelloAck`, `ActuatorCommand`, `ReplicaStatus`, `CommandStampAck`, `ReplicaControlAck`, `FswShutdownAck` | replica `k` |
| 47222, 47232, 47242 | `P_k` + 2 | voter | replica `k`'s downlink (`TelemetryState`, `TelemetryEvent`, `GuidancePlan`, `SensorHealth`) | replica `k` |
| 47223, 47233, 47243 | `P_k` + 3 | replica `k`, only with `--test-port` | `ReplicaInjectFault` | SIL runner |

Senders send to the fixed destination port, not to the source address of the
last datagram. fsw and sim send telemetry whether or not anyone listens
(fire-and-forget); a missing ground station never blocks flight.

## 3. Packet framing

Every packet is a CCSDS Space Packet (CCSDS 133.0-B) with a mandatory
secondary header and a CRC trailer. All multi-byte fields, in the header and
in the payload, are **big-endian**. Floats are IEEE-754 binary32/binary64
transmitted as their bit pattern in big-endian order.

```
 0                   1                   2                   3
+-----+-+-+---------------------+---+---------------------------+
| ver |T|S|        APID         |SF |      sequence count       |  primary
+-----+-+-+---------------------+---+---------------------------+  header
|        packet data length     |                                  (6 B)
+-------------------------------+
|                 tick (u64)                                    |  secondary
|                 met_us (u64)                                  |  header (16 B)
+---------------------------------------------------------------+
|                 payload (fixed size per APID)                 |
+-------------------------------+-------------------------------+
|        CRC-16 (u16)           |
+-------------------------------+
```

| Field | Bits | Value |
|---|---|---|
| Version | 3 | `000` |
| Type (T) | 1 | 0 = telemetry, 1 = telecommand. Only `Command` is TC. |
| Secondary header flag (S) | 1 | always 1 |
| APID | 11 | per message type, see section 4 |
| Sequence flags (SF) | 2 | `11` (unsegmented) |
| Sequence count | 14 | per sender and APID, starts at 0, +1 per *new* packet, wraps 16383 → 0. Retransmissions reuse the original count. Receivers use it to count lost packets. |
| Packet data length | 16 | (bytes after the primary header) − 1 = 16 + payload + 2 − 1 |
| `tick` | 64 | simulation tick, see section 5 |
| `met_us` | 64 | mission elapsed time in µs, see section 5 |
| CRC | 16 | CRC-16/CCITT-FALSE over every byte from the first header byte to the last payload byte |

**CRC-16/CCITT-FALSE**: polynomial 0x1021, initial value 0xFFFF, no input or
output reflection, final XOR 0x0000. Check value: `"123456789"` → `0x29B1`.

**Payload encoding**: fields in schema order, no padding, no alignment. `bool`
is one byte, 0 or 1. Enums are their `repr` integer. Arrays are their elements
in index order.

**Decoding** is strict. A receiver MUST reject a packet if any of these fail,
in this order: exact size for the APID, version 0, type bit, secondary header
flag, APID, sequence flags `11`, data length, CRC, enum values defined, bools
0 or 1. The generated codecs return `DecodeError` for each case and never
write to the output on failure.

Every message has a fixed size, so encoders use fixed `std::array` / `[u8; N]`
buffers with no allocation.

## 4. Packet catalogue (APIDs)

| APID | Message | Type | Link | Rate |
|---|---|---|---|---|
| `0x010` | `SimHello` | TM | sim → fsw | 10 Hz until acked |
| `0x011` | `FswHelloAck` | TM | fsw → sim | once per `SimHello` |
| `0x012` | `SimShutdown` | TM | sim → fsw | 10 Hz until acked (max 10) |
| `0x013` | `FswShutdownAck` | TM | fsw → sim | once per `SimShutdown` |
| `0x020` | `SensorFrame` | TM | sim → fsw | 100 Hz (every 10th tick) |
| `0x021` | `ActuatorCommand` | TM | fsw → sim | 100 Hz (one per `SensorFrame`) |
| `0x030` | `TruthState` | TM | sim → ground | 50 Hz |
| `0x040` | `CommandStamp` | TM | voter → replica (triplex) | per ground command, repeated every 20 ms until acked |
| `0x041` | `CommandStampAck` | TM | replica → voter (triplex) | once per `CommandStamp` received |
| `0x042` | `ReplicaStatus` | TM | replica → voter (triplex) | 100 Hz (one per `ActuatorCommand`) |
| `0x043` | `ReplicaControl` | TM | voter → replica (triplex) | on a role or isolation change, repeated every 20 ms until its `ReplicaControlAck`; no frame at or after its `isolated_apply_tick` or `live_from_tick` goes to that replica before the ack (fdir.md section 5.5) |
| `0x044` | `ReplicaControlAck` | TM | replica → voter (triplex) | once per `ReplicaControl` received, retransmissions included |
| `0x050` | `ReplicaInjectFault` | TM | SIL runner → replica (test port) | on test action |
| `0x100` | `TelemetryState` | TM | fsw → ground | 50 Hz |
| `0x101` | `TelemetryEvent` | TM | fsw → ground | on event |
| `0x102` | `GuidancePlan` | TM | fsw → ground | 2 Hz while a plan exists |
| `0x103` | `SensorHealth` | TM | fsw → ground | 10 Hz |
| `0x140` | `VoterStatus` | TM | voter → ground (triplex) | 10 Hz and on every channel-state change |
| `0x180` | `Command` | TC | ground → fsw | on operator action |

APID ranges: `0x010–0x02F` lockstep, `0x030–0x03F` simulator outputs,
`0x040–0x04F` voter ↔ replica, `0x050–0x05F` test injection,
`0x060–0x0FF` reserved, `0x100–0x13F` fsw downlink, `0x140–0x14F` voter
downlink, `0x150–0x17F` reserved downlink, `0x180–0x1FF` uplink, `0x7FF`
reserved (idle). Stage 3 narrowed the simulator range from `0x030–0x0FF`
and the fsw downlink range from `0x100–0x17F`; no APID in use moved.
APIDs and enum values are never reused; retired ones stay reserved.

## 5. Time base

* **Tick** (`u64`): number of physics steps since the start of the run. The
  physics rate is 1000 Hz, so one tick is 1 ms of simulated time. Tick 0 is
  the initial state, vehicle on the pad.
* **Mission elapsed time** `met_us` (`u64`): simulated time since tick 0 in
  microseconds, `met_us = tick × 1 000 000 / physics_rate_hz` (= `tick × 1000`
  in stage 1). It is carried explicitly so consumers never need the rate.
* Simulated time is the only time that matters for behavior. Wall-clock time
  is used only for pacing (section 6.5), link timeouts and performance
  statistics.
* Headers: sim packets carry the tick they describe. fsw packets carry the tick
  of the `SensorFrame` being processed. `Command` packets carry the latest
  tick/MET the ground station has seen in telemetry (informational only; fsw
  does not use it).

## 6. Lockstep protocol (sim ↔ fsw)

The simulator is the clock master. fsw has no timer of its own in SIL: each
`SensorFrame` is one GNC cycle.

| Parameter | Value |
|---|---|
| Physics rate | 1000 Hz (`physics_rate_hz`) |
| fsw rate | 100 Hz: one `SensorFrame` every `fsw_rate_divider = 10` ticks |
| GNC cycle budget | 10 ms wall time in real-time mode; fsw also reports its execution time |

### 6.1 Startup handshake

1. fsw starts first, loads `config/vehicle.toml`, binds port +0 and waits for
   `SimHello` (`--handshake-timeout`, default 30 s; on expiry fsw exits with
   code 3).
2. sim binds port +1 and sends `SimHello` (protocol version, schema hash,
   rates, pacing mode, seed, `start_tick = 0`) every 100 ms.
3. fsw answers every `SimHello` with `FswHelloAck`:
   * `PROTOCOL_MISMATCH` if `protocol_version` differs,
   * `SCHEMA_MISMATCH` if `schema_hash` differs (one side was built from a
     different `messages.toml`),
   * `RATE_UNSUPPORTED` unless `physics_rate_hz / fsw_rate_divider == 100`,
   * otherwise `OK`.
   After a non-OK status fsw exits with code 5.
4. On `OK` the sim sends `SensorFrame(start_tick)`. If no `OK` arrives within
   10 s, the sim exits with code 3; on a non-OK status it exits with code 5.
5. Duplicate `SimHello` after `OK` (the ack was lost) is answered again with
   the same `FswHelloAck`, until the first `SensorFrame` arrives.

### 6.2 Steady state

For each tick `n` with `n % 10 == 0`:

1. sim samples the sensors from the state at tick `n` and sends
   `SensorFrame` with header `tick = n`. IMU values are averages over the
   preceding 10 ms. GNSS updates at 10 Hz; `gnss_fix_count` tells fresh from
   stale data. See "Sensor timing" below for when each measurement is valid.
2. fsw runs exactly one GNC cycle on it and answers `ActuatorCommand` with
   header `tick = n`, then sends any telemetry due in this cycle (section 7).
3. sim MUST NOT integrate past tick `n` until `ActuatorCommand(n)` arrives.
   The command takes effect for the physics steps `n → n+10` (zero-order
   hold), passed through the actuator models (throttle lag, ignition delay,
   gimbal servo lag, rate and angle limits) from `config/vehicle.toml`. The sim
   MAY add a configurable transport delay in whole ticks; default 0.
4. The sim clamps out-of-range commands (throttle, gimbal) to the physical
   limits and counts them; it never rejects a command.

This makes a run a pure function of (`messages.toml`, `vehicle.toml`,
`site.toml`, scenario, seed, command sequence): the same inputs give
bit-identical trajectories in both pacing modes.

**Sensor timing.** The navigation filter (nav.md) needs to know when each
measurement in a `SensorFrame` was taken. With `t_n = met_us` of the frame:

| Sensor | Valid at | New sample when |
|---|---|---|
| IMU | mean over the interval `(t_n − 10 ms, t_n]` | every frame (`imu_valid`) |
| GNSS position and velocity | `gnss_time_met_us`: the epoch of the fix, `gnss_latency` (scenario, default 50 ms) before the frame that first carries it | `gnss_fix_count` changes |
| Altimeter | `altimeter_time_met_us` (= `t_n` at the stage-2 rate of 100 Hz) | `altimeter_count` changes; `altimeter_valid` tells whether that sample has a return |

A receiver MUST use these fields, not the frame time, as the measurement time.
GNSS fixes are measured at multiples of 100 ms of MET, so with the default
latency a fix measured at `t` first appears in the frame at `t + 50 ms`.
`gnss_time_met_us` and `altimeter_time_met_us` are 0 before the first sample.
Every measurement time is the `met_us` of a frame (on the 10 ms grid); the
navigation filter fuses a measurement only at the frame with exactly that
time and counts any other as late (nav.md section 4.3). The GNSS latency MUST
be at most `fusion.max_gnss_latency_s` of `config/nav.toml` (60 ms), which
hs-sim checks at startup against the scenario (nav.md section 4.1).

**Redundant sensors (protocol 4).** Each IMU, GNSS and altimeter field is
an array over three units, A, B and C, of the same part (fdir.md section 3;
`vehicle.toml` `[sensors.*]` gives each unit's mount, misalignment, antenna
and latency). A per-unit array holds unit A first; a 3-vector per unit is
unit-major, unit `u` and axis `i` at index `3u + i`. Each unit carries its
own valid flag, sample count and measurement time, and the timing rules
above apply to each unit separately. `imu_count` tells a new IMU sample from
a repeated one, as `gnss_fix_count` and `altimeter_count` do for theirs. An
IMU unit's specific force and rate are in the unit's own axes at its mount.

`leg_contact` holds one touchdown switch per landing leg, in the order of
the leg layout of `vehicle.toml` `[geometry]`: closed while that leg is
compressed beyond `[sensors.legs] closure_compression_m`. Entries past the
vehicle's leg count are false.

Until measurement management is enabled (`nav.toml` `management.enabled`,
nav.md section 12), fsw and the replay tools read unit A only, and hs-sim
fills units B and C with unit A's sample (fdir.md section 3.2).

**Sensor replay log.** `hs-sim --record-sensors <path>` writes every
`SensorFrame` packet the sim sends, byte for byte, with a header holding the
vehicle, site and scenario config hashes (section 11.3). The format, and the nav output
format the replay tools write, are specified in nav.md section 10.

### 6.3 Timeouts and loss handling

| Situation | Behavior |
|---|---|
| sim: no `ActuatorCommand(n)` within 20 ms (wall) | Retransmit the identical `SensorFrame(n)` (same bytes, same sequence count). Up to 5 retransmissions in real time, 99 as fast as possible (section 6.5: fsw may wait there for a divert plan). `hs-sim --max-retransmits N` overrides the count; the triplex runner sets 749 as fast as possible, so hs-sim waits past hs-voter's 5 s omission timeout (fdir.md section 5.4). |
| sim: still nothing after the last retransmission (~120 ms total in real time, ~2 s as fast as possible) | Real time: declare fsw dead, send `SimShutdown(FSW_TIMEOUT)`, exit code 4. As fast as possible: end the run as a host stall (`end.kind` `host_stall` in summary.json), send `SimShutdown(SIM_ERROR)`, exit code 1. Without deadlines a missing answer is the host's (or a dead fsw's, or a planner that never finishes), never a flight outcome, so every SIL tool scores it a tool failure. |
| fsw: receives `SensorFrame(n)` it already answered | Re-send the cached `ActuatorCommand(n)` without running GNC again (cycles are idempotent). |
| fsw: receives `SensorFrame(m)` with `m` < last tick | Drop and count as stale. |
| fsw: receives `SensorFrame(m)` with `m` > last + 10 | Process it, and raise a lockstep-gap warning event (frames were skipped; should not happen on loopback). |
| sim: receives `ActuatorCommand` whose tick is not the outstanding `n` | Drop and count. |
| fsw: no packet from sim for 2 s after the handshake | Raise `LOCKSTEP_LOST`, command engine off in its last output, send a fault event, exit code 4. Unchanged in both pacings; in afap SIL only a stalled host silences the sim, so the SIL tools score this exit as a host stall (docs/sil.md, Monte Carlo). |
| Real-time mode: `ActuatorCommand(n)` arrives after the 10 ms frame deadline | Still used (lockstep is never broken); the sim counts a deadline miss. fsw independently counts overruns against its 10 ms budget. |

### 6.4 Shutdown

1. The sim ends a run when the scenario completes (duration reached, or
   vehicle landed and settled for 2 s), on operator Ctrl-C, on fsw timeout, or
   when the vehicle is lost (crash per `[landing]` limits or out of bounds), or
   on a host stall (section 6.3).
2. It sends `SimShutdown(reason, final_tick)` every 100 ms, at most 10 times,
   until `FswShutdownAck` arrives.
3. fsw answers with `FswShutdownAck` (cycles completed, worst execution time,
   overruns), flushes pending telemetry and exits 0.
4. The sim prints a run summary and exits 0 for `COMPLETE` / `OPERATOR`, 4 for
   `FSW_TIMEOUT`, 6 for `VEHICLE_LOST`, 1 for `SIM_ERROR` (a host stall included).

### 6.5 Pacing

| Mode | Flag | Behavior | Use |
|---|---|---|---|
| Real time | `hs-sim --pacing realtime` (default) | Before sending `SensorFrame(n)` the sim sleeps until `wall_start + n ms`. | Live demos with the ground station and dashboard |
| As fast as possible | `hs-sim --pacing afap` | No sleeping; the rate is set by the lockstep round trip. | CI, Monte Carlo |

Pacing lives in the sim, which announces it in `SimHello`. fsw computes the
same outputs in both modes, with one exception, the divert planner's handoff
(docs/fsw/guidance.md, "Planner thread and handoff"): the planner runs in its
own thread, and the loop takes a plan at a fixed cycle N + K after posting its
request at cycle N.

* **As fast as possible:** the loop waits at N + K until the plan is there
  (up to a few tens of ms on the development host), so every flight is
  bit-identical whatever the host's speed. The wait is left out of that
  cycle's execution time (and only that cycle's), so it raises no
  `LOOP_OVERRUN`; the sim's longer retransmission limit (section 6.3) covers
  it. fsw itself does not bound the wait.
* **Real time:** the loop never waits. A plan not there at N + K is a
  planner overrun: `PLANNER_OVERRUN` (section 7.1) and the response of
  section 9: a first plan's overrun ends DIVERT (`DIVERT_ABANDONED`, reason
  5), a re-plan's is dropped and the active plan is kept.

### 6.6 Exit codes

| Code | Meaning | Used by |
|---|---|---|
| 0 | Success / orderly shutdown | all |
| 1 | Internal error | all |
| 2 | Usage or configuration error | all |
| 3 | Handshake timeout | sim, fsw |
| 4 | Lockstep timeout (peer lost) | sim, fsw |
| 5 | Interface mismatch (protocol version or schema hash) | sim, fsw |
| 6 | Vehicle lost (crash or out of bounds) | sim |
| 7 | Host stall: as fast as possible, a replica silent for the omission timeout with no injected hang (fdir.md section 5.4); a tool failure, never a flight outcome | voter |
| 8 | Self-halt: a non-finite command or digest-covered state value; nothing is sent for that cycle (fdir.md section 5.5) | fsw (`--replica` only) |

## 7. Telemetry (fsw → ground)

* `TelemetryState` is sent on every second fsw cycle, i.e. when
  `(tick / 10) % 2 == 0`, giving **50 Hz** of simulated time.
* `GuidancePlan` is sent while a plan exists (`TelemetryState.guidance_plan_id`
  not 0) on cycles with `(tick / 10) % 50 == 25`, giving **2 Hz**, offset from
  the cycles that carry `TelemetryState` at 1 Hz boundaries. It carries up to
  20 points of the trajectory being flown, for the dashboard map: positions
  of the base center (section 1), the point that touches down, so the last
  point is the planned touchdown on the pad; a new
  `plan_id` replaces the previous plan. fsw keeps no plan, and sends none,
  outside `DIVERT` and `TERMINAL_DESCENT` and after landing.
* `SensorHealth` is sent on cycles with `(tick / 10) % 10 == 3`, giving
  **10 Hz**: per sensor kind the redundancy state, per unit its health,
  isolation reason, test statistic and excluded count, the GNSS calibration,
  the leg switches, the navigation-filter monitor flags, the bias estimates
  `b_p` and `b_h` with their sigmas, and the gimbal trim (fdir.md section 8).
  With measurement management off, every health field reads `NOT_MANAGED`
  or 0, and the leg, bias and trim fields are filled in.
* In triplex, the replicas' downlinks are byte-identical (their host fields
  read 0). hs-voter relays the first copy of each (APID, sequence count)
  from any live replica unchanged (fdir.md section 5.7) and adds `VoterStatus` on frames with `(tick / 10) % 10 == 7`
  (10 Hz) and on every channel-state change.
* `TelemetryEvent` is sent in the cycle the event occurs. fsw keeps a bounded
  event queue (32 entries) and sends at most 8 events per cycle; on overflow
  the oldest event is dropped and `TelemetryState.events_dropped` increments.
  `event_id` increments by one per event so the ground can detect gaps.
* Events: mode transitions (`MODE_CHANGE`), fault raise/clear (`FAULT_RAISED`,
  `FAULT_CLEARED`), command acks and nacks (`CMD_ACK`, `CMD_NACK`), and
  informational events (`INFO` with a `code`). Every code is an enum in
  `messages.toml` (section 7.1), so the ground can name each event.
* **Undefined enum values.** Every message declares `enum_decode` in
  `messages.toml`, and msggen generates the matching Rust and C++ decoders:
  * `open`: `TelemetryState`, `TelemetryEvent`, `GuidancePlan`,
    `SensorHealth` and `VoterStatus`, the downlink the ground only displays. A decoder keeps an enum value the schema does not define
    (for example an `InfoCode` added by a newer fsw), decodes the rest of the
    packet and re-encodes it unchanged; framing, CRC and bool checks still
    apply. hs-ground shows the value as `UNKNOWN(n)`, with `n` the decimal
    wire value, in its log, CSV export and dashboard, and counts it as a
    decode warning (`warnings` in the link statistics), never as a rejected
    packet.
  * `strict` (the default): `Command`, every sim ↔ fsw lockstep message and
    every voter ↔ replica and test-injection message, whose values drive
    behaviour. A packet with an undefined value is
    rejected (`BadEnum`) like a CRC error and counted as a decode error. fsw
    drops such a `Command` without a nack (section 8.2); in lockstep the
    retransmission and timeout rules of section 6.3 apply, so a persistent
    mismatch ends the run. msggen refuses `open` on a telecommand.

  `TruthState` has no enum fields. Changing a message's `enum_decode`
  changes the schema hash.
* **Navigation and guidance fields** of `TelemetryState` (protocol 3):

  | Fields | Meaning |
  |---|---|
  | `nav_status` | `NavStatus` of the navigation filter (nav.md section 7.3): `UNINITIALIZED`, `ALIGNING` (averaging IMU on the pad), `NOMINAL`, `DEGRADED` (no GNSS position accepted for `gnss_outage_degraded_s`; the estimate drifts but is usable), `INVALID` (divergence detected, or an estimate that is not finite; the estimate MUST NOT be used, section 9.1) |
  | `position_sigma_m`, `velocity_sigma_mps`, `attitude_sigma_rad` | 1-sigma of the filter's position (E N U), velocity (E N U) and attitude error (body x y z), the square roots of the covariance diagonal (nav.md section 2); 0 until the filter has aligned (nav.md section 10.2) |
  | `accel_bias_est_mps2`, `gyro_bias_est_radps` | the filter's estimated accelerometer and gyro biases, body axes; 0 until it has aligned |
  | `gnss_pos_accepted` … `nav_resets` | the filter's 11 counters since boot (nav.md section 6.4): updates accepted and rejected by the gate per sensor and for the zero-velocity update, measurements dropped as late (`gnss_late`, `altimeter_late`: no buffered epoch at their measurement time, or replaced), and GNSS resets |
  | `target_pad_id` | pad of the last accepted `LAND_AT`, kept after landing until the next `LAUNCH` (section 9); 0 when none |
  | `guidance_status` | `GuidanceStatus` of the latest divert solve; `NONE` outside `DIVERT` and `TERMINAL_DESCENT`, and in `DIVERT` while the first plan is being computed |
  | `guidance_plan_id`, `time_to_go_s` | plan being flown (matches `GuidancePlan.plan_id`), time to touchdown; 0 while `guidance_status` is `NONE` |
  | `predicted_touchdown_valid`, `predicted_touchdown_m` | predicted touchdown of the base center, E N: the end of the plan being flown; false and 0 without one |

* In as-fast-as-possible mode telemetry still carries simulated-time stamps;
  the ground records everything and can replay it at real speed.
* `TruthState` (sim → ground, 50 Hz, optional) is ground truth for the dashboard
  and post-run scoring. It MUST NOT be sent to fsw.

### 7.1 Event codes

`TelemetryEvent.value` carries the detail listed here (0 where none is given).

**INFO codes** (`InfoCode`, field `code`; `NONE` for every other event kind):

| Code | Name | Severity | Sent when | `value` |
|---|---|---|---|---|
| 0 | `NONE` | | the event is not `INFO` | |
| 1 | `BOOT_COMPLETE` | INFO | fsw finished initialization (with BOOT → IDLE) | command-sequence entries loaded |
| 2 | `LOCKSTEP_GAP` | WARNING | `SensorFrame` ticks were skipped | missing ticks |
| 3 | `TOUCHDOWN` | INFO | touchdown confirmed within the `vehicle.toml` limits; the engine is cut. Never on the height estimate alone: one debounced closed leg switch with the first condition below, or two with the second; or the second alone when fewer than two leg sensors are available or the legs have disagreed with the estimate (`TOUCHDOWN_DISAGREE`; fdir.md section 3.8). Confirmed in a descending mode (`DESCENT`, `TERMINAL_DESCENT`, `ABORT`) when either holds: the estimated base height below fsw's `touchdown.height_m` with \|vz\| below `touchdown.speed_mps` for `touchdown.confirm_cycles` cycles; or a stalled descent: the estimated base height below `touchdown.stall_height_m` (1.5 m), \|vz\| below `touchdown.speed_mps` the guidance height reference more than `touchdown.stall_ref_below_m` (0.5 m) below the estimate (in `TERMINAL_DESCENT` the terminal profile's reference, which runs on below the ground), all for `touchdown.stall_time_s` (1 s) at least, over a window in which the thrust measured from the chamber pressure has fallen short of the estimated weight by `touchdown.stall_thrust_margin` × g0 × `touchdown.stall_time_s` (0.59 m/s) of velocity (the integral of g0 − thrust/mass). The second is the ground holding up a vehicle whose height estimate is biased high. It rests on one assumption: in the air the vehicle follows its reference down, and to stop a descent in the air the engine must carry the weight; in the air the integrated deficit is the sink the vehicle gains, and 0.59 m/s is more than the 2 × `touchdown.speed_mps` the speed window allows, however long the window (fsw refuses a configuration where it would not be). An engine that cannot throttle below the weight (at the throttle floor, below about 815 kg of vehicle mass, past the propellant reserve) therefore cannot confirm in the air either. On a light vehicle (below about 868 kg, 68 kg of propellant, where the floor's 8 kN is over 0.94 of the weight) the deficit at the floor gathers over a longer window: 1.7 s with 49 kg, 2.5 s with the 40 kg reserve, 3.8 s with 35 kg. Below about 37 kg of propellant at contact (closed loop; 34 kg at the floor from the contact on) the floor's burn brings the weight down to the floor's thrust first and the second condition cannot confirm: the engine burns on until the floor lifts the vehicle, which falls back when the propellant runs out (fdir.md section 3.8). The deficit trusts the chamber pressure and the mass estimate: a pressure reading biased low weakens it in the air (the more, the longer the window), and one biased high turns the second condition off on the ground; either needs a second fault besides the height bias | vertical speed estimate [m/s] |
| 4 | `ENGINE_CUTOFF` | INFO | engine commanded off after touchdown | base height [m] |
| 5 | `STALE_SENSOR_FRAME` | | reserved, not sent: fsw drops a stale frame and counts it | |
| 6 | `HOVER_START` | INFO | the hover timer starts (ASCENT → HOVER) | hover duration [s] |
| 7 | `PROPELLANT_DESCENT` | WARNING | descent starts early on low propellant | propellant remaining [kg] |
| 8 | `HARD_IMPACT` | CRITICAL | out-of-limits impact while descending: the peak sink rate below 1 m, the horizontal speed at contact, or the tilt at touchdown confirmation over the `vehicle.toml` limits (tilt only while the IMU is valid); ground contact faster than `max_touchdown_speed_mps` (the estimated base height below `touchdown.height_m` or a leg switch closed); tip-over (3 consecutive GNSS fixes with the antenna 2.5 m below its upright height, each counted only while the other sensors agree that the vehicle is lying over: no altimeter return, and the estimated tilt over `max_touchdown_tilt_rad` or the IMU lost; one sensor alone never cuts the engine; while the legs are in use, only after a leg contact, fdir.md section 3.8); or, after a leg contact, a tilt over `max_touchdown_tilt_rad` for 0.3 s without a touchdown (while the IMU is valid). Contact is a cycle with the estimated base height below 1 m in which the descent is arrested: \|vz\| below fsw's `touchdown.speed_mps` with the lowest foot (the lowest of the `vehicle.toml` legs, `leg_count` on the `leg_footprint_radius_m` circle from `first_leg_azimuth_rad`, on the base plane, rotated by the estimated attitude; the feet are taken at the base height while the IMU is invalid) below `touchdown.height_m`, so a landing on one leg counts; no contact is taken on a cycle on which the estimate source changed (filter to backup or back, section 9.1), whose height and vertical speed step. All of these use the estimate fsw flies on that cycle, after the source selection. The horizontal speed at contact is the largest estimated horizontal speed of the CoM over the contact cycle and the 5 cycles before it (50 ms: on the navigation filter the descent is arrested 1-4 cycles after the first foot touches, docs/sil.md). It stays frozen while the vehicle is on its feet, so rocking or pivoting about a planted foot afterwards is judged only by the tilt and tip-over checks; the contact is released, and the next one judged, when the lowest foot rises more than 0.10 m above `touchdown.height_m` or the base leaves the 1 m zone. A released contact's horizontal speed is kept: the judged value is the largest over every contact this descent, so a soft re-contact after a hop does not hide a harder first one (an estimate glitch's brief contact is kept too, which errs toward reporting). The sink rate is the largest estimated sink rate below 1 m this descent, never frozen. Engine off, the mode stays ABORT and never becomes LANDED. Followed by one `IMPACT_*` event (codes 12-15) per criterion that fired, in code order. At touchdown confirmation all four criteria are evaluated; ground contact faster than the limit before confirmation emits only `IMPACT_SINK_RATE` (12), a tip-over before confirmation only `IMPACT_TIP_OVER` (15), and the tilt on the legs only `IMPACT_TILT` (14) (each that fires in the same cycle) | peak sink rate below 1 m [m/s] |
| 9 | `IMU_DEGRADED` | CRITICAL | IMU lost in flight (`IMU_INVALID` while airborne): fsw aborts and flies the fallback descent of section 9.1 without the IMU | base height when IMU_INVALID was raised [m] |
| 10 | `DIVERT_ABANDONED` | WARNING | `DIVERT` gave up on the target pad, so fsw descends vertically where it is (DIVERT → DESCENT, section 9): the first full plan was infeasible, failed or not ready in time, the gate above the pad was not reached, `nav_status` became `DEGRADED`, or the IMU or GNSS was down to one usable unit | reason code: 1 first plan infeasible, 2 first plan's solver failed or its input was invalid, 3 `nav_status` `DEGRADED`, 4 gate not reached within fsw's limit after the plan ended, 5 first plan not ready at its handoff cycle (real-time pacing: `PLANNER_OVERRUN`, section 6.5), 6 the IMU or GNSS down to one usable unit, or to none with one isolated (`SENSOR_REDUNDANCY_LOW`, fdir.md section 3.6; stage 3: only with measurement management on, `management.enabled` in nav.toml) |
| 11 | `NAV_RESET` | WARNING | the navigation filter reset its position and velocity from a GNSS fix (nav.md section 7.4). Rate-limited: sent for the first reset of an `INVALID` episode (a reset makes the filter `INVALID`; the episode ends when `nav_status` leaves `INVALID`), then for a later reset of the same episode only if the last `NAV_RESET` is at least 1 s of MET old. `nav_resets` counts every reset | magnitude of the position change of the reset that sent it [m]; the reset takes the estimated receiver bias off the fix (nav.md section 7.4), so the change includes it |
| 12 | `IMPACT_SINK_RATE` | CRITICAL | after `HARD_IMPACT`: the peak sink rate below 1 m was over `max_touchdown_speed_mps` (at touchdown confirmation, or ground contact faster than it) | peak sink rate [m/s] |
| 13 | `IMPACT_HORIZONTAL_SPEED` | CRITICAL | after `HARD_IMPACT`: the horizontal speed at contact (the largest over every contact this descent) was over `max_touchdown_lateral_mps` | horizontal speed at contact [m/s] |
| 14 | `IMPACT_TILT` | CRITICAL | after `HARD_IMPACT`: the tilt at touchdown confirmation was over `max_touchdown_tilt_rad`, or it stayed over it for 0.3 s after a leg contact | tilt [rad] |
| 15 | `IMPACT_TIP_OVER` | CRITICAL | after `HARD_IMPACT`: the vehicle tipped over (GNSS antenna check, with the altimeter and the IMU agreeing, event 8) | consecutive low GNSS fixes |
| 16 | `SENSOR_ISOLATED` | WARNING | measurement management isolated a sensor unit for the rest of the flight (nav.md section 12.2) | `reason × 100 + kind × 10 + unit`: reason an `IsolationReason`, kind 1 IMU, 2 GNSS, 3 altimeter, 4 leg, unit 0..3 (A = 0) |
| 17 | `GNSS_CALIBRATED` | INFO | the receivers' relative calibration on the pad is complete (nav.md section 12.5) | largest calibration offset component [m] |
| 18 | `NAV_MONITOR_CHANGE` | WARNING if a flag is set, else INFO | `SensorHealth.monitor_flags` changed (nav.md section 12.8) | the new flags |
| 19 | `LEG_CONTACT` | INFO | first debounced leg contact of a descent inside the touchdown zone (fdir.md section 3.8) | legs closed |
| 20 | `CHANNEL_REJOINED` | INFO | triplex: a restarted channel caught up by replay and rejoined the vote (fdir.md section 5.8) | channel (A = 0) |

Codes 16 to 20 belong to stage 3: the fsw of this protocol sends none of
them, because measurement management is off and triplex is not built yet
(fdir.md section 9).

**NACK reasons** (`NackReason`, field `nack_reason` of `CMD_NACK`):

| Code | Name | Sent when |
|---|---|---|
| 0 | `NONE` | the event is not `CMD_NACK` |
| 1 | `INVALID_IN_MODE` | the opcode is not valid in the current mode (section 8.1) |
| 2 | `BAD_ARGUMENT` | an argument is out of range, or an argument the opcode does not use is not zero |
| 3 | `STALE_SEQUENCE` | `cmd_seq` is lower than the last processed one (section 8.2) |
| 4 | `QUEUE_FULL` | the command queue is full |
| 5 | `UNKNOWN_OPCODE` | the opcode is not defined in this fsw build (section 8.2); `cmd_opcode` echoes the raw value |
| 6 | `NOT_IMPLEMENTED` | the command is valid but this fsw build cannot carry it out (no opcode since stage 2; it answered `LAND_AT` before guidance existed) |
| 7 | `UNKNOWN_PAD` | `LAND_AT`: `pad_id` is not a pad of `config/site.toml` |
| 8 | `TARGET_UNREACHABLE` | `LAND_AT`: the pad fails guidance's acceptance checks (section 8.1: glide slope, time of flight, thrust floor, propellant). `value`: the reasons, bits of fsw's `PdgReason` (docs/fsw/guidance.md): 0x01 invalid input, 0x02 unreachable, 0x04 glide slope, 0x08 propellant, 0x10 solver failure, 0x20 constraint check, 0x40 ceiling |
| 9 | `NAV_NOT_READY` | `LAUNCH` or `LAND_AT`: `nav_status` is not `NOMINAL` (still aligning, `DEGRADED` or `INVALID`); or for `LAUNCH`, the position estimate is not on a pad (section 8.1; `value`: horizontal distance to the nearest pad center [m]) |
| 10 | `FAULT_ACTIVE` | `LAUNCH` or `LAND_AT`: a fault is active. `value`: `TelemetryState.active_faults` |
| 11 | `SENSORS_NOT_READY` | `LAUNCH`: the sensor set is not ready to fly (fdir.md section 3.7). `value`: the first failed check, 1 a sensor kind is not TRIPLEX, 2 the GNSS calibration is not complete, 3 a leg sensor does not read closed or is disqualified. Only with measurement management on, checked after `NAV_NOT_READY` |

fsw checks in this order and nacks with the first failure: `QUEUE_FULL` (on
arrival), `UNKNOWN_OPCODE` (on arrival, see section 8.2), `STALE_SEQUENCE`,
`BAD_ARGUMENT`, `INVALID_IN_MODE`, then for `LAUNCH` and `LAND_AT`
`FAULT_ACTIVE`, then for `LAUNCH` `NAV_NOT_READY` and `SENSORS_NOT_READY`, and for `LAND_AT`
`UNKNOWN_PAD`, `NAV_NOT_READY` and `TARGET_UNREACHABLE`. A duplicate `cmd_seq`
re-emits the original outcome, `value` included, before any check (section
8.2). `value` is 0 for every other ack and nack.

**Fault codes** (`FaultCode`, field `fault` of `FAULT_RAISED` and
`FAULT_CLEARED`; bit `code − 1` of `TelemetryState.active_faults`). Detection
thresholds and responses belong to fsw (`docs/fsw/README.md`, FDIR). The
Severity and `value` columns describe `FAULT_RAISED`. `FAULT_CLEARED` is
always severity INFO, and its `value` is the same quantity at the moment the
fault cleared:

| Code | Name | Severity | Raised when | `value` |
|---|---|---|---|---|
| 1 | `IMU_INVALID` | CRITICAL | `imu_valid` false or non-finite for `imu_persist_cycles` consecutive cycles | consecutive bad cycles |
| 2 | `GNSS_LOST` | ERROR | no new GNSS fix for longer than the allowed gap | seconds since the last fix |
| 3 | `ALTIMETER_INVALID` | WARNING | altimeter invalid while airborne below its check height | base height [m] |
| 4 | `ENGINE_PRESSURE` | CRITICAL | chamber pressure inconsistent with the commanded throttle | measured throttle [1] |
| 5 | `ATTITUDE_LIMIT` | CRITICAL | tilt from vertical beyond the safety limit while airborne and the IMU is valid (without the IMU the tilt is not observable; `IMU_INVALID` covers it) | tilt [rad] |
| 6 | `LOOP_OVERRUN` | WARNING | the previous GNC cycle exceeded its time budget. Simplex only: a triplex replica never raises it, since a host measurement must not enter the voted state; the voter judges overruns per channel (`VoterStatus.loop_overrun_mask`, fdir.md section 5.3) | |
| 7 | `LOCKSTEP_LOST` | CRITICAL | no packet from the sim for 2 s (section 6.3, `lockstep_timeout_s`) | seconds without a packet |
| 8 | `PROPELLANT_LOW` | WARNING | propellant below what a landing from here needs | propellant remaining [kg] |
| 9 | `NAV_INVALID` | CRITICAL | `nav_status` is `INVALID` (nav.md section 7.4, or an estimate that is not finite: section 9.1); raised in the cycle it becomes `INVALID`, cleared in the cycle it leaves it. Response in section 9.1 | consecutive cycles `INVALID` |
| 10 | `PLANNER_OVERRUN` | WARNING | real-time pacing only (never as fast as possible, where the loop waits): in `DIVERT`, the divert plan posted at cycle N was not ready at its handoff cycle N + K (K = 25 for the first plan, 10 for a re-plan; section 6.5; docs/fsw/guidance.md, "Planner thread and handoff", rule 6, which with this row and `DIVERT_ABANDONED` is the definition of this fault). fsw abandons the request (the planner thread stops within one unit of work) and never takes it. Response, in that handoff cycle: a first plan's overrun ends DIVERT with `DIVERT_ABANDONED` reason 5 and fsw descends where it is (DIVERT → DESCENT; not a failed solve, which is reason 2); a re-plan's is dropped, the active plan is kept and flown, and the next re-plan is posted on its usual 2 s schedule. Raised in the cycle after that handoff, cleared 1 s after the last overrun. No other mode plans, so no other mode raises it. Not an abort, and it blocks no command | 1 the first plan, 2 a re-plan |

Codes are never reused (section 10); a new code is a new enum value and changes
the schema hash.

## 8. Commanding (ground → fsw)

### 8.1 Commands

| Opcode | Valid in | Effect | Arguments |
|---|---|---|---|
| `NOOP` | any | none, always acked | — |
| `ARM` | `IDLE` | → `ARMED` | — |
| `DISARM` | `ARMED` | → `IDLE` | — |
| `LAUNCH` | `ARMED` | → `ASCENT`, only if no flight-blocking fault is active (else `FAULT_ACTIVE`, below), `nav_status` is `NOMINAL` and the position estimate is on a pad (else `NAV_NOT_READY`) | `target_altitude_m` in [1, 50] (altitude of the base center above the pad, section 1; not the CoM height), `hover_duration_s` in [0, 60] |
| `ABORT` | `ASCENT`, `HOVER`, `DESCENT`, `DIVERT`, `TERMINAL_DESCENT` | → `ABORT` | — |
| `LAND_AT` | `ASCENT`, `HOVER` | → `DIVERT`: fly to pad `pad_id` and land on it (section 9) | `pad_id` in [1, 255], a pad of `config/site.toml` |

Arguments an opcode does not use MUST be zero; `pad_id` is used only by
`LAND_AT`. A command outside its valid modes is nacked with
`INVALID_IN_MODE`, never silently ignored. `LAND_AT` in `DIVERT` or
`TERMINAL_DESCENT` is `INVALID_IN_MODE`: a divert cannot be retargeted.

`LAUNCH` and `LAND_AT` are refused with `FAULT_ACTIVE` while a
**flight-blocking fault** is active: the abort set of section 9
(`IMU_INVALID`, `GNSS_LOST`, `ENGINE_PRESSURE`, `ATTITUDE_LIMIT`,
`NAV_INVALID`) plus `PROPELLANT_LOW` (`kCommandBlockingFaultMask` in fsw's
`fault_monitor.hpp`).
Other faults are warnings and do not block: `LOOP_OVERRUN` after one slow
cycle, `ALTIMETER_INVALID` (GNSS still gives height) and `LOCKSTEP_LOST`. The
nack's `value` carries the whole `active_faults` mask, warnings included.

`LAND_AT` is accepted (`CMD_ACK`, mode → `DIVERT` in the same cycle) only if
the pad exists (`UNKNOWN_PAD`), `nav_status` is `NOMINAL` (`NAV_NOT_READY`)
and the target passes guidance's **necessary checks** in that cycle
(`TARGET_UNREACHABLE`); otherwise it is nacked and the vehicle carries on in its
current mode. LAND_AT names the launch pad too: returning to it is a divert
like any other.

* **The ack means the target passed the necessary checks**, not that a full
  plan exists. The checks are bounds that every feasible trajectory meets
  (time of flight within guidance's limit, thrust able to descend, propellant
  above the final-mass floor; fsw documents them in docs/fsw/guidance.md), so a
  target they refuse is certainly unreachable, and a target they pass may
  still turn out infeasible.
* **The vehicle must be inside the glide-slope cone over the target.** The
  cone has its apex at the terminal gate (fsw: 8 m above the pad) and a 10°
  half-angle above the horizontal: the vehicle's height above the gate must be
  at least tan 10° times its horizontal distance from it, less 0.05 m. A start
  below the cone is nacked `TARGET_UNREACHABLE` with the glide-slope bit
  (0x04); fsw's planner refuses the same start, so the ack and the plan agree.
  From a 20 m hover this limits `LAND_AT` to pads within about 68 m.
* **The vehicle must be heavy enough to plan with.** The plan must end at the
  gate with the propellant for the terminal descent and the reserve: final
  mass at least (dry + reserve) / (1 − t / Isp), t the terminal profile's time
  from the gate plus a margin (about 10 s), 875 kg for the shipped vehicle. A
  lighter start is nacked with the propellant bit (0x08), together with the
  glide-slope bit when it is also below the cone. Inside
  the cone, a divert from rest plans at every start down to 950 kg; below
  that some starts are refused by the plan after the ack (docs/fsw/guidance.md).
* **The plan stays below the highest point `LAUNCH` may reach**: 50 m base
  height (53 m CoM), or the start or gate height if higher. A target that
  cannot be reached under it is refused with the ceiling bit (0x40).
* **DIVERT holds the hover until the first full plan is ready.** The vehicle
  holds its position where `LAND_AT` was accepted; `guidance_status` is
  `NONE` and no `GuidancePlan` is sent meanwhile; `time_to_go_s` counts down
  to the plan's start. fsw's planning latency is fixed (0.25 s with the
  shipped settings: the first plan's handoff, section 6.5).
* **An infeasible plan leaves DIVERT for DESCENT** with a `DIVERT_ABANDONED`
  event whose `value` gives the reason (section 7.1); `guidance_status` shows
  `INFEASIBLE` or `FAILED` in that cycle. The vehicle then lands vertically
  where it is.

`LAUNCH` requires `NOMINAL` so that the vehicle never leaves the pad on an
estimate that is still aligning or that the filter does not trust. With the
default alignment (100 frames from the first IMU sample) the filter is
`NOMINAL` 1 s after the sim starts; the hover sequence launches at 2 s.

`LAUNCH` also requires the **position estimate on a pad**: its horizontal
distance from some pad's center at most that pad's `landing_zone_radius_m`
plus **1.0 m** (fsw's `[divert] launch_pad_margin_m`; 4.0 m for the pads of
the shipped `config/site.toml`); otherwise `NAV_NOT_READY` with the distance to
the nearest pad center in `value`. The vehicle only launches from a pad, so an
estimate elsewhere means a GNSS position offset that was already present when
the filter aligned on the pad, which the filter cannot detect (docs/nav.md
section 7.4). Any pad qualifies, so the vehicle can launch again from the pad
it diverted to.

### 8.2 Sequence numbers, acks and retries

* Each `Command` carries `cmd_seq` (u32). The ground station starts a session
  at `TelemetryState.last_cmd_seq + 1` (from the first telemetry it receives)
  and increments by one for each new command.
* fsw processes queued commands at the start of the next GNC cycle, in arrival
  order, from a bounded queue of 8 (`QUEUE_FULL` nack on overflow).
* For each command fsw emits exactly one `TelemetryEvent`: `CMD_ACK` (accepted,
  effect applied this cycle) or `CMD_NACK` with a `nack_reason`, echoing
  `cmd_seq`, `cmd_opcode` and `cmd_source`.
* Duplicates: if `cmd_seq` equals the last processed sequence number, fsw does
  not execute it again and re-emits the original ack or nack (retransmissions
  are safe). If `cmd_seq` is lower, fsw nacks with `STALE_SEQUENCE`.
* Ground timeout: if no ack/nack arrives within **500 ms** wall time, the ground
  retransmits the identical packet (same `cmd_seq`), up to 3 times, then reports
  the command as timed out to the operator. `TelemetryState.last_cmd_seq` lets
  the operator confirm the outcome if an event was lost.
* Commands that fail decoding (bad CRC etc.) are dropped without a nack, since
  their sequence number cannot be trusted; the ground's retry covers them.
* **Unknown opcode.** A `Command` from a newer ground station may carry an
  opcode this fsw does not define. `Command` decodes strictly (section 7), so
  the packet fails with `BadEnum`. Framing and CRC are good and the opcode
  is `Command`'s only enum, so fsw nacks it with `UNKNOWN_OPCODE`, echoing
  `cmd_seq`, the raw opcode in `cmd_opcode` and `cmd_source` (`UPLINK`),
  without executing anything or recording `cmd_seq` as processed (a retry
  with a known opcode and the same `cmd_seq` then runs). The ground MUST NOT
  send an opcode it does not know fsw supports, so this is a version-skew
  diagnostic, not a feature.

### 8.3 Deterministic command injection (CI)

CI runs have no operator. They use an **fsw command sequence file**:

```sh
hs-fsw --sequence config/sequences/hover_demo.toml &
hs-sim --pacing afap
```

```toml
[[command]]
met_us = 1_000_000   # inject at the first fsw cycle with MET >= 1.0 s
cmd_seq = 1
opcode = "ARM"

[[command]]
met_us = 2_000_000
cmd_seq = 2
opcode = "LAUNCH"
target_altitude_m = 20.0
hover_duration_s = 10.0
```

* Keys: `met_us`, `cmd_seq`, `opcode` (required), `target_altitude_m`,
  `hover_duration_s` (`LAUNCH`) and `pad_id` (`LAND_AT`, an integer). Absent
  arguments are 0. For example a divert to the target pad:
  `opcode = "LAND_AT"`, `pad_id = 2`.
* `wait_nav_nominal` (optional boolean, default false): the entry also waits
  until `nav_status` was `NOMINAL` in the previous cycle, and the entries after
  it wait with it, keeping their order. A `LAUNCH` entry sets it so that it
  never runs while the filter is still aligning (section 8.1); with the
  default alignment it changes nothing for a `LAUNCH` at T+2 s. With
  measurement management on (stage 3) the entry also waits for the receivers'
  calibration on the pad to be complete (`SensorHealth.gnss_calibrated`,
  fdir.md section 3.7), which takes 20 stationary epochs after the filter
  has aligned. It waits only while the calibration can complete: once the
  receivers are no longer TRIPLEX (one isolated or silent on the pad) the
  entry runs, and the `LAUNCH` is refused `SENSORS_NOT_READY` (value 1)
  rather than waited for.
* fsw loads and validates the file at init (sorted by `met_us`, `cmd_seq`
  strictly increasing, opcodes and arguments valid); any error is exit code 2.
  Whether a `LAND_AT` pad exists is checked when the command runs
  (`UNKNOWN_PAD`), as for an uplinked command.
* At the start of each GNC cycle, every entry with `met_us <=` the cycle's MET
  that has not run yet is pushed into the *same* command handler as uplinked
  commands, with `cmd_source = SEQUENCE`. Validation, mode checks, acks and
  nacks are identical. Sequence and uplink commands have separate sequence
  number spaces.
* Because injection is keyed to simulated time inside fsw, the run is
  deterministic regardless of pacing, host load or whether a ground station is
  running. The ground station still receives and records the resulting events.
* Live uplink stays enabled during a sequence run (an operator can still send
  `ABORT`).

Alternatives considered: a ground-station script mode keyed to MET cannot be
deterministic in as-fast-as-possible mode, because the command's arrival tick
depends on host scheduling. The ground station MAY offer a script mode for
live demos; CI does not depend on it.

## 9. Flight modes

```
BOOT → IDLE ⇄ ARMED → ASCENT → HOVER → DESCENT ─────────────→ LANDED → IDLE
                         │        │       ↑                     ↑
                         └─LAND_AT┴→ DIVERT → TERMINAL_DESCENT ─┘
             ASCENT, HOVER, DESCENT, DIVERT, TERMINAL_DESCENT ──→ ABORT → LANDED
```

| Mode | Value | Meaning |
|---|---|---|
| `BOOT` | 0 | initializing |
| `IDLE` | 1 | on the ground, engine off |
| `ARMED` | 2 | ready to launch |
| `ASCENT` | 3 | climbing to `target_altitude_m` over the launch pad |
| `HOVER` | 4 | holding altitude for `hover_duration_s` |
| `DESCENT` | 5 | vertical descent to land where the vehicle is |
| `LANDED` | 6 | touchdown confirmed, engine off; → `IDLE` after `landed_settle_s` |
| `ABORT` | 7 | fast vertical descent after an abort command or fault |
| `DIVERT` | 8 | flying the guidance plan toward the target pad of `LAND_AT` (stage 2) |
| `TERMINAL_DESCENT` | 9 | final, near-vertical descent onto the target pad (stage 2) |

| From | To | When |
|---|---|---|
| `BOOT` | `IDLE` | initialization completes |
| `IDLE` | `ARMED` | `ARM` |
| `ARMED` | `IDLE` | `DISARM` |
| `ARMED` | `ASCENT` | `LAUNCH` |
| `ASCENT` | `HOVER` | at `target_altitude_m` (fsw capture thresholds); `HOVER_START` event, the hover timer starts |
| `HOVER` | `DESCENT` | the hover timer (`hover_duration_s`) expires |
| `ASCENT`, `HOVER` | `DESCENT` | `PROPELLANT_LOW` (`PROPELLANT_DESCENT` event) |
| `ASCENT`, `HOVER` | `DIVERT` | `LAND_AT` accepted (section 8.1) |
| `DIVERT` | `TERMINAL_DESCENT` | the vehicle reaches the terminal gate above the target pad (gate thresholds belong to fsw) |
| `DIVERT` | `DESCENT` | `PROPELLANT_LOW` (`PROPELLANT_DESCENT` event; in `DIVERT` it is evaluated against what the divert still needs: reserve + the active plan's propellant left + the terminal descent from the gate, docs/fsw/guidance.md); the first full plan infeasible or failed, or not ready at its handoff cycle in real time (`PLANNER_OVERRUN`), the gate not reached within fsw's limit, `nav_status` `DEGRADED`, or (stage 3, management on) the IMU or GNSS down to one usable unit, or to none with one isolated (`SENSOR_REDUNDANCY_LOW`, reason 6) (`DIVERT_ABANDONED` event, reason in `value`, section 7.1); the vehicle lands where it is. A re-plan not ready at its handoff cycle is dropped and the active plan kept: no mode change |
| `DESCENT`, `TERMINAL_DESCENT`, `ABORT` | `LANDED` | touchdown confirmed within the `vehicle.toml` limits |
| `ASCENT`, `HOVER`, `DESCENT`, `DIVERT`, `TERMINAL_DESCENT` | `ABORT` | `ABORT` command, or a fault that requires an abort: `IMU_INVALID`, `GNSS_LOST`, `ENGINE_PRESSURE`, `ATTITUDE_LIMIT`, `NAV_INVALID` |
| `LANDED` | `IDLE` | `landed_settle_s` (5 s) after entering `LANDED`, on a timer: fsw does not check that the vehicle has settled |

Events that cause **no** transition, so that every case is decided:

* `PROPELLANT_LOW` in `TERMINAL_DESCENT`: the vehicle is already landing; the
  fault is raised and nothing else changes, the descent onto the target pad goes
  on. fsw evaluates it there against reserve + the terminal profile's propellant
  from the current height and sink rate, the same profile the plan's final-mass
  floor pays for (docs/fsw/guidance.md), so a divert that keeps the reserve does
  not raise it.
* `PROPELLANT_LOW` in `DESCENT` or `ABORT`: not evaluated there. A fault raised
  before stays active (fsw latches it for the rest of the run, and it blocks
  `LAUNCH` and `LAND_AT`, section 8.1); nothing else changes.
* `nav_status` `DEGRADED` in `ASCENT`, `HOVER`, `DESCENT`, `TERMINAL_DESCENT`
  or `ABORT`: flight continues on the drifting estimate (nav.md section 7.3).
  Only `DIVERT`, which has the furthest to fly on it, gives up the target.
  If GNSS stops altogether, `GNSS_LOST` aborts in every airborne mode.
* IMU loss (`IMU_INVALID`) in `DIVERT` or `TERMINAL_DESCENT` is no different
  from `HOVER`: abort, plan dropped, the fallback descent of section 9.1.

**The arrest.** `DESCENT` and `ABORT` land where the vehicle is. Entered
from a moving state, they first stop it: on every entry into either mode
(and on the `ABORT` restart when the fallback descent begins, section 9.1)
with the estimated horizontal speed over fsw's
`abort.arrest_enter_speed_mps` (0.5 m/s), fsw flies a horizontal velocity
null before it holds a position. This covers every way in: `NAV_INVALID`,
`GNSS_LOST`, IMU loss, the `ABORT` command, `ENGINE_PRESSURE`,
`ATTITUDE_LIMIT`, a divert abandoned (`DIVERT → DESCENT`) and
`PROPELLANT_LOW`. A hover that ends on its timer is not moving and is not
arrested.

* The horizontal command is -`abort.arrest_gain_per_s` x the estimated
  horizontal velocity, limited to `abort.arrest_accel_limit_mps2` (2.5
  m/s²), with the tilt command limited to `abort.arrest_max_tilt_rad` (0.28
  rad, 16°) instead of the hover hold's.
* Meanwhile the descent is limited to `abort.arrest_descent_speed_mps` (1
  m/s), reached at `abort.arrest_descent_accel_mps2` (2 m/s²), and the
  horizontal hold point follows the vehicle.
* With the IMU lost, or `ENGINE_PRESSURE` or `ATTITUDE_LIMIT` active, the
  arrest asks no more than the hover hold: the tilt and the lateral
  acceleration stay within the hover hold's tilt limit (0.15 rad,
  g0·tan 0.15 ≈ 1.5 m/s²), and the descent reference changes at the
  mode's own rate (1 m/s²). Without the IMU the attitude is not measured;
  an engine that cannot be trusted, or an attitude already over its limit,
  gets no larger demand. Once limited, the arrest stays limited until it
  ends.
* The arrest nulls the velocity of the estimate fsw flies. After a GNSS
  fault that is the backup's, which lags the truth by up to 0.5 m/s while
  manoeuvring (docs/fsw/README.md, "Limits of stage 2"); that lag uses part
  of the lateral touchdown margin.
* The arrest ends when the horizontal speed falls below
  `abort.arrest_exit_speed_mps` (0.2 m/s) or after `abort.arrest_timeout_s`
  (10 s). The vehicle then holds the position where it ended and descends
  as the mode does. It also ends on touchdown. On `DESCENT → ABORT` the
  arrest is decided again: above the entry speed a new arrest starts;
  between the exit and the entry speed a running arrest goes on with its
  start time kept, and none starts if none was running.
* A touchdown during the arrest is judged as any other (event 8).

Without it, a vehicle that aborted at divert speed (up to 7.6 m/s) held
the position where the abort began on the hover hold's slow position loop
and tilt: it overshot that point by up to 27 m while descending at the
mode's speed and touched down on the swing back, at up to 2.3 m/s
lateral. The arrest's parameters are fsw's (the
`[abort]` table of fsw.toml); fsw refuses a configuration in which the
arrest's tilt is below the hover hold's or reaches the `ATTITUDE_LIMIT`
fault's threshold, or its descent is faster than the mode's.

### 9.1 Response to the navigation status

| `nav_status` | On the ground (`BOOT`, `IDLE`, `ARMED`, `LANDED`) | Airborne |
|---|---|---|
| `UNINITIALIZED`, `ALIGNING` | `LAUNCH` nacked (`NAV_NOT_READY`) | cannot happen: the filter initializes once, on the pad |
| `NOMINAL` | normal | normal |
| `DEGRADED` | `LAUNCH` nacked (`NAV_NOT_READY`) | `LAND_AT` nacked; `DIVERT → DESCENT` (section 9); otherwise flight continues |
| `INVALID` | `LAUNCH` nacked (`FAULT_ACTIVE`: `NAV_INVALID` is flight-blocking, section 8.1); `NAV_INVALID` raised | `NAV_INVALID` raised; abort (→ `ABORT`, plan dropped), then the fallback descent until touchdown |

**An estimate that is not finite** is `INVALID`, whatever status the filter
reports: while any number of the estimate guidance and control fly on
(position, velocity, attitude, body rate, acceleration) or any bias estimate is
NaN or infinite, `nav_status` is `INVALID`, `NAV_INVALID` is raised, and fsw
responds as in the table. A finite but absurd IMU sample does this: a rate of
1e300 rad/s passes the IMU checks and turns the filter's attitude, then its
covariance, into NaN. The filter's own status stays `NOMINAL` until it has
rejected enough GNSS fixes to reset (about 0.5 s), and in a GNSS outage for
good: with a NaN tilt the altimeter is skipped, so nothing is rejected.
Telemetry shows the case as `nav_status` `INVALID` from the cycle the
estimate stops being finite, with `NAV_INVALID` raised in that cycle; the
filter's sigmas and bias estimates show what it computes, NaN included. The
backup takes the same sample (docs/fsw/README.md, "Limits of the
fallback").

**The fallback descent** is the ABORT descent flown on fsw's backup
estimator, the stage-1 cascaded estimator (docs/fsw/README.md), instead of
the filter. The backup steps on every frame next to the filter and takes
nothing from it. Attitude control and the horizontal hold stay active: the
vehicle holds the horizontal position where the fallback began, as estimated
by the backup, after the arrest of section 9 if it is moving. Once
begun, the fallback descent lasts until touchdown.

* The backup integrates the IMU and tests each GNSS position and altimeter
  sample against its own variances with chi-square gates (fsw's
  `estimator.gnss_gate_chi2` and `estimator.altimeter_gate_chi2`). The gates
  run unless `IMU_INVALID` is active: in nominal flight too, and through an
  IMU dropout shorter than the `IMU_INVALID` persistence, which the backup
  coasts through on the actuator model. They are set so that they reject
  nothing in nominal flight, and they keep a GNSS jump or an altimeter
  offset, the faults that make the filter `INVALID`, out of the fallback. A
  receiver that drifts slowly is not caught: the backup follows the drift
  while each fix stays inside its gate (docs/fsw/README.md, "Limits of the
  fallback").
* With `IMU_INVALID` active, the backup dead-reckons on the actuator model
  (chamber pressure and gimbal resolver) and corrects the attitude from the
  GNSS-derived acceleration. Its gates are off: it has no IMU to coast on.

The cases:

* `NAV_INVALID` alone (GNSS divergence, an altimeter fault, IMU fine): the
  vehicle aborts and flies the fallback descent to touchdown. No
  `IMU_DEGRADED` event is sent: that event means the IMU was lost.
* IMU loss: with the default `recovery.max_imu_hold_frames` = 10, equal to
  fsw's `imu_persist_cycles`, `IMU_INVALID` and `NAV_INVALID` are raised in
  the same cycle. There is one abort and one fallback descent, with one
  `IMU_DEGRADED` event; the two faults are reported separately.
* Recovery: the filter keeps running in the fallback descent.
  `NAV_INVALID` clears when it is valid again (a GNSS reset confirmed, nav.md
  section 7.4), and `NAV_RESET` and `nav_resets` report its resets (section
  7.1), but the vehicle stays on the backup and in `ABORT` until touchdown.
  A filter that recovers onto a slowly drifting receiver is confirmed again
  and again; going back to it each time would switch the source back and
  forth in one descent.
* `NAV_INVALID` in an `ABORT` already flying on the filter (an `ABORT`
  command, `GNSS_LOST`): the fallback descent starts there, and the ABORT
  profile restarts from the backup's estimate as on entry, bumplessly,
  holding the horizontal position where the fallback began. So the source
  changes at most once in an `ABORT`.
* Touchdown zone: a descent that is on the backup when its base height is
  below 1 m stays on the backup until touchdown, even if `NAV_INVALID` clears.
  Below the altimeter's `min_range_m` (nav.md section 7.4) only GNSS can
  refuse a reset of the filter, so a receiver that stays offset gets its
  reset confirmed there; switching to it would put the vehicle on the ground
  while the estimate is metres above it.
* Touchdown in the fallback descent is assessed as in any descent, on the
  backup's estimate (tilt only while the IMU is valid; `HARD_IMPACT` as in
  section 7.1).
* Telemetry: `position_est_m`, `velocity_est_mps`, `attitude_est_q` and
  `body_rate_est_radps` carry the estimate fsw flies on: the backup's while
  the filter is not usable (before it has aligned, while `INVALID`) and in
  the fallback descent, the filter's otherwise. The navigation fields of
  section 7 are always the filter's, except `nav_status`, which is `INVALID`
  while the filter's estimate is not finite (above).

Guidance and FDIR MUST NOT use the yaw estimate's sigma
(`attitude_sigma_rad[2]`) in any of these decisions: yaw is not observable
(nav.md section 7.5).

**LAND_AT and LAUNCH's hover timer.** `LAUNCH` sets `target_altitude_m` and
`hover_duration_s`. An accepted `LAND_AT` ends that profile:

* in `HOVER`, the hover timer is cancelled. No `HOVER → DESCENT` transition
  follows, whatever time was left.
* in `ASCENT`, the climb is abandoned where it is: `HOVER` is never entered,
  no `HOVER_START` event is sent and the hover timer never starts. The divert
  guidance decides the altitude profile from the current state.
* `TelemetryState.target_altitude_m` keeps the `LAUNCH` value for display;
  it no longer drives guidance.
* A nacked `LAND_AT` (any reason) changes
  nothing: the climb or hover and its timer carry on.

After landing on the target pad, `LANDED → IDLE` as usual and
`target_pad_id` stays set until the next `LAUNCH`. The vehicle can be armed
and launched again from the target pad; `LAUNCH` always climbs above the
current position.

The guidance and fault-response logic behind each transition belongs to fsw
and is documented in `fsw/README.md`; only the mode values, the transitions
above and the command rules are part of this interface.

## 10. Compatibility and change control

1. Edit `interface/messages.toml`, run `cargo run -p msggen` (or
   `scripts/msggen.sh`), commit the regenerated files with the change. CI's
   `msggen-drift` job fails if they are stale.
2. Any change to the wire layout changes `SCHEMA_HASH` (FNV-1a 64 over the
   canonical layout; doc-only edits do not change it). Mismatched binaries
   refuse to start the lockstep (section 6.1).
3. Incompatible changes (removing or reordering fields, changing types) also
   bump `meta.protocol_version`.
4. Golden vectors (`interface/golden/vectors.toml`) are produced by msggen's
   independent reference encoder and checked byte-for-byte by both the C++
   GoogleTest and the Rust tests, so both codecs provably agree.
5. A change to the keys of `config/vehicle.toml` or `config/site.toml` bumps
   its `schema_version`, and every reader (crates/hs-site, sim/src/config.rs,
   fsw/src/config.cpp) is updated in the same change. `vehicle.toml` is at
   schema 4 (stage 3 made the IMU, GNSS and altimeter sections per unit and
   added the leg sensors, one per leg of the `[geometry]` layout, fdir.md
   section 3; schema 3 moved the leg layout into `[geometry]`; schema 2,
   stage 2, added the altimeter's `rate_hz`, `max_incidence_rad` and
   `dropout_probability`).
   `config/nav.toml` follows the same rule (nav.md section 9.1).

## 11. Site configuration

### 11.1 File

[`config/site.toml`](../config/site.toml) lists the landing pads:

```toml
[site]
name = "range-a"
schema_version = 1
launch_pad_id = 1

[[pad]]
id = 1
name = "LP-1"
position_m = [0.0, 0.0, 0.0]
landing_zone_radius_m = 3.0

[[pad]]
id = 2
name = "TP-1"
position_m = [40.0, 30.0, 0.0]
landing_zone_radius_m = 3.0
```

| Key | Meaning |
|---|---|
| `site.name` | Site name, shown by the ground station. |
| `site.schema_version` | 1. |
| `site.launch_pad_id` | The pad the vehicle starts on. |
| `pad.id` | 1..255, the value of `Command.pad_id`, `TelemetryState.target_pad_id` and `GuidancePlan.target_pad_id`. 0 means "no pad" on the wire and is not a valid id. |
| `pad.name` | Display name. |
| `pad.position_m` | ENU position of the pad center [m]. |
| `pad.landing_zone_radius_m` | A touchdown of the base center within this horizontal distance of the pad center lands on the pad [m]. |

Readers: hs-sim (`--site`, default `config/site.toml`), hs-fsw (`--site`,
default `site.toml` in the directory of `--vehicle`) and hs-ground
(`--site-config`; by default `config/site.toml` relative to the working
directory, like hs-sim, with a warning if it differs from the copy built into
hs-ground, and the built-in copy only when there is no such file). All three
print the site and refuse to start on an invalid file (exit code 2).

### 11.2 Checks

Every reader applies all of these, so they can never disagree on a pad:

1. Every key above is present with the right type, and there are no others.
2. `schema_version` is 1; `name` follows the **name rule**: 1 to 32
   characters, all printable ASCII (0x20–0x7E), not all spaces.
3. 1 to 16 pads. Pad ids are in 1..255 and unique; pad names follow the name
   rule and are unique.
4. `position_m` is finite, east and north within ±1000 m, and up exactly 0
   (the flat ground plane).
5. `landing_zone_radius_m` is in (0, 50].
6. Landing zones do not overlap: the horizontal distance between any two pad
   centers is greater than the sum of their radii.
7. `launch_pad_id` names a pad, and that pad is at exactly `[0, 0, 0]` (the
   world origin, section 1).

### 11.3 Configuration hash

Sensor replay logs and nav output files (nav.md section 10) identify the
configuration they were made with by a **configuration hash**: FNV-1a 64
(offset basis `0xCBF29CE484222325`, prime `0x100000001B3`) over the file's
bytes after replacing every CR LF with LF. Comments and formatting are part of
the hash, so any edit to the file changes it; a reader that finds a different
hash warns that the file is not the one the log was made with.
`hs_sensorlog::config_hash` implements it.
