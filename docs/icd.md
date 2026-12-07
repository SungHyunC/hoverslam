# hoverslam Interface Control Document

| | |
|---|---|
| Status | Baseline for stage 1 (hover demo) |
| Protocol version | 2 (`meta.protocol_version` in `interface/messages.toml`); 2 made `TelemetryEvent.code` the `InfoCode` enum and the downlink messages decode enums open (section 7) |
| Packet definitions | [`interface/messages.toml`](../interface/messages.toml) (normative), [messages.md](messages.md) (generated field tables) |
| Parties | `hs-sim` (simulator, Rust), `hs-fsw` (flight software, C++), `hs-ground` (ground station, Rust + web dashboard) |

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
| Altimeter | Slant range along body −z from the sensor mount to the ground plane. |
| Altitude | Height of the base center (center of the landing-gear plane) above the pad, **not** the CoM height: `h = p_com.z + (R_body_to_world · (0, 0, −com_height_above_base_m)).z`, with `geometry.com_height_above_base_m` from `config/vehicle.toml` (3.0 m). It reads 0 when the vehicle sits on the pad. This definition applies to `Command.target_altitude_m`, `TelemetryState.target_altitude_m`, every altitude shown to an operator, and run-summary altitude statistics. Position and velocity fields (`position_m`, `position_est_m`, `gnss_position_m`, velocities) remain CoM (or antenna) quantities. |
| Throttle | Fraction of `engine.max_thrust_n`, 0..1. While the engine runs, the plant clamps it to `[throttle_min, throttle_max]` = [0.4, 1.0]. |

Vehicle parameters (mass, inertia, engine, sensors, limits) come from
[`config/vehicle.toml`](../config/vehicle.toml), the single source read by both
sim and fsw.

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
| 47200 | +100 | ground | `TelemetryState`, `TelemetryEvent` | fsw |
| 47201 | +101 | fsw | `Command` | ground |
| 47210 | +110 | ground | `TruthState` (optional) | sim |
| 47280 (TCP) | +180 | ground | HTTP + WebSocket for the web dashboard | browser |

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
| `0x100` | `TelemetryState` | TM | fsw → ground | 50 Hz |
| `0x101` | `TelemetryEvent` | TM | fsw → ground | on event |
| `0x180` | `Command` | TC | ground → fsw | on operator action |

APID ranges: `0x010–0x02F` lockstep, `0x030–0x0FF` simulator outputs,
`0x100–0x17F` fsw downlink, `0x180–0x1FF` uplink, `0x7FF` reserved (idle).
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
   stale data.
2. fsw runs exactly one GNC cycle on it and answers `ActuatorCommand` with
   header `tick = n`, then sends any telemetry due in this cycle (section 7).
3. sim MUST NOT integrate past tick `n` until `ActuatorCommand(n)` arrives.
   The command takes effect for the physics steps `n → n+10` (zero-order
   hold), passed through the actuator models (throttle lag, ignition delay,
   gimbal servo lag, rate and angle limits) from `config/vehicle.toml`. The sim
   MAY add a configurable transport delay in whole ticks; default 0.
4. The sim clamps out-of-range commands (throttle, gimbal) to the physical
   limits and counts them; it never rejects a command.

This makes a run a pure function of (`messages.toml`, `vehicle.toml`, scenario,
seed, command sequence): the same inputs give bit-identical trajectories in
both pacing modes.

### 6.3 Timeouts and loss handling

| Situation | Behavior |
|---|---|
| sim: no `ActuatorCommand(n)` within 20 ms (wall) | Retransmit the identical `SensorFrame(n)` (same bytes, same sequence count). Up to 5 retransmissions. |
| sim: still nothing after the last retransmission (~120 ms total) | Declare fsw dead: send `SimShutdown(FSW_TIMEOUT)`, exit code 4. |
| fsw: receives `SensorFrame(n)` it already answered | Re-send the cached `ActuatorCommand(n)` without running GNC again (cycles are idempotent). |
| fsw: receives `SensorFrame(m)` with `m` < last tick | Drop and count as stale. |
| fsw: receives `SensorFrame(m)` with `m` > last + 10 | Process it, and raise a lockstep-gap warning event (frames were skipped; should not happen on loopback). |
| sim: receives `ActuatorCommand` whose tick is not the outstanding `n` | Drop and count. |
| fsw: no packet from sim for 2 s after the handshake | Raise `LOCKSTEP_LOST`, command engine off in its last output, send a fault event, exit code 4. |
| Real-time mode: `ActuatorCommand(n)` arrives after the 10 ms frame deadline | Still used (lockstep is never broken); the sim counts a deadline miss. fsw independently counts overruns against its 10 ms budget. |

### 6.4 Shutdown

1. The sim ends a run when the scenario completes (duration reached, or
   vehicle landed and settled for 2 s), on operator Ctrl-C, on fsw timeout, or
   when the vehicle is lost (crash per `[landing]` limits or out of bounds).
2. It sends `SimShutdown(reason, final_tick)` every 100 ms, at most 10 times,
   until `FswShutdownAck` arrives.
3. fsw answers with `FswShutdownAck` (cycles completed, worst execution time,
   overruns), flushes pending telemetry and exits 0.
4. The sim prints a run summary and exits 0 for `COMPLETE` / `OPERATOR`, 4 for
   `FSW_TIMEOUT`, 6 for `VEHICLE_LOST`, 1 for `SIM_ERROR`.

### 6.5 Pacing

| Mode | Flag | Behavior | Use |
|---|---|---|---|
| Real time | `hs-sim --pacing realtime` (default) | Before sending `SensorFrame(n)` the sim sleeps until `wall_start + n ms`. | Live demos with the ground station and dashboard |
| As fast as possible | `hs-sim --pacing afap` | No sleeping; the rate is set by the lockstep round trip. | CI, Monte Carlo |

Pacing lives only in the sim. fsw is purely reactive and behaves identically in
both modes.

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

## 7. Telemetry (fsw → ground)

* `TelemetryState` is sent on every second fsw cycle, i.e. when
  `(tick / 10) % 2 == 0`, giving **50 Hz** of simulated time.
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
  * `open`: `TelemetryState` and `TelemetryEvent`, the downlink the ground
    only displays. A decoder keeps an enum value the schema does not define
    (for example an `InfoCode` added by a newer fsw), decodes the rest of the
    packet and re-encodes it unchanged; framing, CRC and bool checks still
    apply. hs-ground shows the value as `UNKNOWN(n)`, with `n` the decimal
    wire value, in its log, CSV export and dashboard, and counts it as a
    decode warning (`warnings` in the link statistics), never as a rejected
    packet.
  * `strict` (the default): `Command` and every sim ↔ fsw lockstep message,
    whose values drive behaviour. A packet with an undefined value is
    rejected (`BadEnum`) like a CRC error and counted as a decode error. fsw
    drops such a `Command` without a nack (section 8.2); in lockstep the
    retransmission and timeout rules of section 6.3 apply, so a persistent
    mismatch ends the run. msggen refuses `open` on a telecommand.

  `TruthState` has no enum fields. Changing a message's `enum_decode`
  changes the schema hash.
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
| 3 | `TOUCHDOWN` | INFO | touchdown confirmed within the `vehicle.toml` limits | vertical speed estimate [m/s] |
| 4 | `ENGINE_CUTOFF` | INFO | engine commanded off after touchdown | base height [m] |
| 5 | `STALE_SENSOR_FRAME` | | reserved, not sent: fsw drops a stale frame and counts it | |
| 6 | `HOVER_START` | INFO | the hover timer starts (ASCENT → HOVER) | hover duration [s] |
| 7 | `PROPELLANT_DESCENT` | WARNING | descent starts early on low propellant | propellant remaining [kg] |
| 8 | `HARD_IMPACT` | CRITICAL | out-of-limits impact while descending: sink rate or lateral speed in the last metre, or tilt at touchdown, over the `vehicle.toml` limits (tilt only while the IMU is valid); ground contact faster than `max_touchdown_speed_mps`; or tip-over (3 consecutive GNSS fixes with the antenna 2.5 m below its upright height). Engine off, the mode stays ABORT and never becomes LANDED | peak sink rate in the last metre [m/s] |
| 9 | `IMU_DEGRADED` | CRITICAL | IMU lost in flight: gimbal centred, vertical-only descent on the actuator model | base height when IMU_INVALID was raised [m] |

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
| 6 | `LOOP_OVERRUN` | WARNING | the previous GNC cycle exceeded its time budget | |
| 7 | `LOCKSTEP_LOST` | CRITICAL | no packet from the sim for 2 s (section 6.3, `lockstep_timeout_s`) | seconds without a packet |
| 8 | `PROPELLANT_LOW` | WARNING | propellant below what a landing from here needs | propellant remaining [kg] |

Codes are never reused (section 10); a new code is a new enum value and changes
the schema hash.

## 8. Commanding (ground → fsw)

### 8.1 Commands

| Opcode | Valid in | Effect | Arguments |
|---|---|---|---|
| `NOOP` | any | none, always acked | — |
| `ARM` | `IDLE` | → `ARMED` | — |
| `DISARM` | `ARMED` | → `IDLE` | — |
| `LAUNCH` | `ARMED` | → `ASCENT` | `target_altitude_m` in [1, 50] (altitude of the base center above the pad, section 1; not the CoM height), `hover_duration_s` in [0, 60] |
| `ABORT` | `ASCENT`, `HOVER`, `DESCENT` | → `ABORT` | — |

Arguments an opcode does not use MUST be zero. A command outside its valid modes
is nacked with `INVALID_IN_MODE`, never silently ignored.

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

* fsw loads and validates the file at init (sorted by `met_us`, `cmd_seq`
  strictly increasing, opcodes and arguments valid); any error is exit code 2.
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
BOOT → IDLE ⇄ ARMED → ASCENT → HOVER → DESCENT → LANDED
                         └────────┴───────┴──→ ABORT → LANDED
```

`BOOT → IDLE` happens once initialization completes. The guidance and
fault-response logic behind each transition belongs to fsw and is documented
in `fsw/README.md`; only the mode values and the command rules above are part
of this interface.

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
