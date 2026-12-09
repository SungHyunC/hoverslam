# ground: hoverslam ground station

`hs-ground` is the operator side of the hoverslam SIL setup: it receives the
CCSDS telemetry from flight software, measures the link, records every raw
packet, uplinks commands with sequence numbers, acks and retries, and serves a
live dashboard. Everything on the wire follows [`docs/icd.md`](../docs/icd.md);
packet codecs come from the generated `hs-msgs` crate.

![Dashboard against the fake vehicle: hover to 20 m, link statistics with
injected loss and reordering, ARM acked after one dropped uplink](../docs/ground/dashboard-fake-vehicle.jpg)

## Quick start (no flight software needed)

Three terminals in WSL or Linux, from the repository root:

```sh
# 1. dashboard (once, from Windows or Linux Node 24)
cd ground/web && npm ci && npm run build && cd -

# 2. ground station: UDP :47200/:47210 in, commands to :47201, dashboard on :47280
cargo run --release -p hs-ground -- live

# 3. synthetic vehicle, with 1 % loss, some reordering and one dropped uplink
cargo run --release -p hs-ground -- fake-vehicle --loss 0.01 --reorder 0.005 --drop-commands 1
```

Open <http://localhost:47280/> (WSL forwards localhost to Windows), then press
**ARM** and **LAUNCH** (20 m, 10 s), or from a fourth terminal:

```sh
cargo run --release -p hs-ground -- cmd arm
cargo run --release -p hs-ground -- cmd launch --target-altitude 20 --hover-duration 10
```

`fake-vehicle --script` flies the hover demo by itself (ARM at MET 1 s, LAUNCH
20 m / 10 s at 2 s, source `SEQUENCE`), like `hs-fsw --sequence
config/sequences/hover_demo.toml`.

For the stage-2 views (divert map, navigation error, LAND_AT), run the fake
with `--stage2` and divert during the hover:

```sh
cargo run --release -p hs-ground -- fake-vehicle --stage2 --nav-invalid-at 40
cargo run --release -p hs-ground -- cmd arm
cargo run --release -p hs-ground -- cmd launch --target-altitude 20 --hover-duration 30
cargo run --release -p hs-ground -- cmd land_at --pad 2     # or LAND AT on the dashboard
```

For the stage-3 views (Sensors, Voter), run the fake with `--stage3`
(measurement management on) and `--triplex` (the voter's `VoterStatus`);
the fault flags isolate GNSS receiver C and replica channel B:

```sh
cargo run --release -p hs-ground -- fake-vehicle --script --stage2 --stage3 --triplex \
    --sensor-fault-at 8 --channel-fault-at 12
```

With the real processes, `scripts/demo.sh` starts `hs-ground`, `hs-fsw` and
`hs-sim` together ([`docs/demo.md`](../docs/demo.md)); `hs-ground` needs no changes.

## Modes

| Command | What it does |
|---|---|
| `hs-ground live` | Telemetry + truth receive, command uplink, dashboard. Records to `runs/hs-ground-<unix>.hsrec` and logs every command state change to `runs/hs-ground-<unix>-commands.jsonl` (`--record-dir`, `--no-record`). |
| `hs-ground record --out f.hsrec [--duration s]` | Headless recording, no uplink, no dashboard (CI). |
| `hs-ground replay f.hsrec [--speed 1\|4x\|max] [--exit-at-end] [--start-delay S]` | Replays a recording to the dashboard through the same decoder and link accounting; uplink disabled. `--start-delay` serves the dashboard S seconds before the first record plays (screen captures from T+0). |
| `hs-ground export-csv f.hsrec --out-dir dir` | Writes `state.csv`, `events.csv`, `truth.csv`, `uplink.csv`, `plans.csv`, `nav_error.csv`, `sensor_health.csv`, `voter.csv`. Warns if the recording's schema hash differs from this build's, with the command that finds the matching build. |
| `hs-ground cmd <noop\|arm\|disarm\|launch\|abort\|land_at> [--target-altitude m] [--hover-duration s] [--pad id]` | Sends a command through a running `live` station and waits for the outcome. Exit code 0 acked, 3 nacked, 4 timed out, 5 superseded or unknown, 2 refused before uplink (including busy). |
| `hs-ground fake-vehicle [--script] [--stage2] [--nav-invalid-at s] [--stage3] [--triplex] [--sensor-fault-at s] [--channel-fault-at s] [--loss p] [--reorder p] [--drop-commands n] [--drop-acks n] [--seed n]` | Synthetic telemetry source, see below. |

All modes take `--port-base` (default 47100); ports are the ICD offsets
(+100 telemetry, +101 fsw commands, +110 truth, +180 dashboard).
`--vehicle-config` (default: the `config/vehicle.toml` built in) supplies
`com_height_above_base_m` for the altitude. `--site-config` supplies the
landing pads (ICD §11); by default the station reads `config/site.toml` of the
working directory, warns if it differs from the copy built in, and falls back
to that copy when the file is absent. It validates the file like the sim and
fsw do and logs the pads at start.

Altitude everywhere (dashboard, `altitude_m` in the JSON and CSV) is the base
height above the pad as the ICD defines it, h = p_com,z −
com_height_above_base_m · (1 − 2(q_x² + q_y²)), so it reads 0 on the pad. The
CoM position is kept as `position_m` (JSON) and `com_x_m`..`com_z_m` (CSV).

The dashboard and `POST /api/command` only accept browser requests whose
`Origin` is the dashboard's own (same host and port as the request); any other
page the operator has open would otherwise be able to command the vehicle.
`--allow-origin http://localhost:5173` (repeatable) permits another origin,
such as the Vite dev server. Requests without an `Origin` (CLI, curl) are
allowed.

The `Origin` check alone does not stop DNS rebinding: a hostile page whose
name later resolves to 127.0.0.1 is then same-origin with the station. So
every request (WebSocket, API including `/api/status`, static files) must
also carry a `Host` the station knows, or it gets 403 before any routing:
`localhost`, `127.0.0.1` and `[::1]` on any port; the `--http-host`
address unless it is `0.0.0.0` or `::`; the hosts of `--allow-origin`;
and `--allow-host name` (repeatable), for a name or address the station is
reached by on a network (needed with `--http-host 0.0.0.0`).

`index.html` and the single-page fallback are served `Cache-Control:
no-cache` (a browser always revalidates, so a new build is picked up);
the content-hashed files under `assets/` are `immutable`.

## What the dashboard shows

* **Header**: station mode (live / replay), WebSocket state, downlink AOS/LOS,
  flight mode, MET, altitude, vertical speed, throttle, tilt, mass, GNC
  execution time (last / max), active faults.
* **Altitude** (base above the pad, with the guidance target; the header also
  shows CoM z) and **vertical speed**; sim
  truth is overlaid when `hs-sim` sends `TruthState`.
* **Attitude**: tilt about world x and y and total tilt from vertical, derived
  from the estimated quaternion, plus a two-view attitude indicator with the
  gimbaled thrust line.
* **Throttle and gimbal** (commanded).
* **Flight-mode timeline** along MET, with a legend for every mode including
  `DIVERT` and `TERMINAL_DESCENT`. The header also shows the navigation
  status badge, the target pad with the guidance status, and time to go.
* **Divert map** (top down, east right, north up, equal scales): the site's
  pads with their landing-zone circles (from `--site-config`, sent in the
  WebSocket `hello`), the target pad highlighted, the vehicle's base-center
  track from navigation and from sim truth, the newest `GuidancePlan` and the
  predicted touchdown. It fits itself to everything drawn, keeps a track point
  only after 5 cm of motion (bounded at 20 000 points) and redraws only when
  something changed.

  ![Fake vehicle: divert map during a LAND_AT to pad 2, with the navigation filter panel](../docs/img/dashboard-stage2-divert.jpg)
* **Navigation filter**: status, GNSS resets, the filter's sigmas, the
  accelerometer and gyro bias estimates, and per sensor (GNSS position, GNSS
  velocity, altimeter, ZUPT) the accepted count, the innovation-gate
  rejections and the late (timing) drops in separate columns, each with its
  increase over the last 10 s. `INVALID` turns the badge red and puts a
  pulsing banner, the last line of the sticky header, over the page. An
  episode can last only one GNSS reset, so the station latches it: the
  episode list (MET span, and whether an fsw restart ended it) is kept by
  `hs-ground`, sent in `hello` and in a `nav_episodes` message whenever it
  changes, and survives a reload, a reconnect long after the 120 s backlog,
  a second browser and an fsw restart (MET reset). Only **acknowledge**
  (`POST /api/nav-ack`, same `Origin` and `Host` checks as commands) clears
  the ended episodes, and writes a `nav_ack` line to `commands.jsonl`. A
  restart of the station itself forgets them; the recording keeps every
  `NAV_INVALID` event. `DEGRADED` shows an amber banner.

  ![Fake vehicle: a NAV_INVALID episode on the pad, latched after it ended](../docs/img/dashboard-stage2-nav-invalid-latched.jpg)
* **Navigation error** (needs sim truth): estimate − truth for position,
  velocity and attitude (nine charts) against the filter's ±3σ; every sample
  is plotted. Each card shows the share of the last 30 s inside ±3σ and the
  mean (error/σ)². The verdict is the NEES pooled over the eight judged
  components: the mean (error/σ)² over the last 30 s of samples taken while
  nav was `NOMINAL` or `DEGRADED` (≈ 1 for a consistent filter):
  consistent up to 1.6, marginal up to 3, inconsistent above; it needs 10 s of
  samples, a worse verdict shows only after it has held 2.5 s, and leaving
  `INVALID` or a `NAV_RESET` starts it over. Telemetry carries per-axis
  sigmas only, so this is the diagonal NEES: it ignores the cross-correlations
  the full-covariance NEES of `tools/nav/check_flight.py` uses. Per-component
  "share inside ±3σ" verdicts were dropped: the errors are correlated over
  seconds, and the worst of eight such verdicts flagged a consistent filter
  much of the time. On the ten healthy SIL runs (seeds 1-10) this verdict
  never leaves consistent; with every sigma 0.7x too small it flags 35 % of
  the samples (47 % of those with a verdict; most of the rest are the first
  10 s). Yaw is drawn grey with its sigma but not
  judged and not counted in the verdict: it is unobservable
  ([`docs/nav.md`](../docs/nav.md) §7.5), so its sigma stays at the
  alignment prior. Sigmas fsw does not provide (0, as stage-1 fsw sends) show
  "not provided" and no bound, and nothing is judged.
* **Events**: mode changes, faults, command acks and nacks, and INFO events by
  name (`HOVER_START`, `TOUCHDOWN`, `HARD_IMPACT`, ...; the codes are the
  `InfoCode` enum, [`docs/icd.md`](../docs/icd.md) §7.1), by severity. The JSON
  and `events.csv` carry the name in `code`. Kind-specific fields appear only
  for their kind: `code` for INFO, `mode_from`/`mode_to` for MODE_CHANGE,
  `fault` for FAULT_*, `cmd_seq`/`cmd_opcode`/`cmd_source` for CMD_ACK and
  CMD_NACK, `nack_reason` for CMD_NACK (absent in the JSON, empty in the CSV).
  An enum value this build does not define (a newer fsw) is shown as
  `UNKNOWN(n)` and counted as a decode warning; the packet is kept (ICD §7).
  Stage-3 events carry their value decoded after a colon (JSON `detail`):
  `SENSOR_ISOLATED` names the kind, unit and reason (value = reason × 100 +
  kind × 10 + unit), `GNSS_CALIBRATED` the largest offset,
  `NAV_MONITOR_CHANGE` the monitor flags, `LEG_CONTACT` the closed legs,
  `CHANNEL_REJOINED` the channel; the faults 11 to 18 and `PLANNER_OVERRUN`
  (10) name the worst kind, monitors, legs or channels their value encodes.
  A `CMD_NACK` value says why the command was refused, for the reasons
  that carry one: `TARGET_UNREACHABLE` (the planner's reason bits),
  `NAV_NOT_READY` (the estimate's distance from the nearest pad),
  `FAULT_ACTIVE` (the active faults) and `SENSORS_NOT_READY` (the first
  failed check); the command history and `hs-ground cmd` show it after the
  reason.

  ![Events of a SIL flight with named INFO events (events panel expanded to show all 12) and the link panel with the decode-warning count](../docs/img/dashboard-event-names.jpg)
* **Sensors** (`SensorHealth`, 10 Hz): per kind (IMU, GNSS receiver,
  altimeter) the set status (`TRIPLEX`, `DUPLEX`, `SIMPLEX`, `NONE`, or
  `NOT_MANAGED` with management off); per unit the health, the isolation
  reason, the test statistic as a bar against its threshold (1 = threshold),
  the excluded count and, for the receivers, the calibration offset
  (E/N/U). The legs show raw contact and disqualification per leg, and the
  debounced closed count of the qualified legs (`[geometry] leg_count` of
  the vehicle file; a leg fsw flags beyond it is still shown). With
  management off (stage-2 fsw, `management.enabled = false`) a note says so;
  legs, biases and trim stay live. A sample more than 1 s older than the
  station clock (the newest telemetry or the 4 Hz statistics, so also
  during LOS) is marked stale.

  ![SIL hover on the pad after landing: Sensors view with management off and the four legs' raw contact](../docs/img/dashboard-stage3-sil-sensors.jpg)

  Stage-2 fsw sends raw contact only, so the debounced count reads 0 in the
  SIL until fsw FDIR fills it; the fake shows it after landing:

  ![Fake vehicle after landing: test statistics against their threshold, receiver C isolated, the four legs debounced closed](../docs/img/dashboard-stage3-fake-landed.jpg)

  With management on, fsw FDIR fills every field: a SIL precision landing
  (seed 1) with GNSS receiver C 15 m off from 0.5 s into HOVER (fault case
  S5), after landing. Receiver C is isolated by the cross-comparison and the
  set is DUPLEX; the legs' debounced count waits for the legs-only touchdown:

  ![SIL precision landing with management on and fault case S5: receiver C isolated by CROSS_COMPARE, the GNSS set DUPLEX, each receiver's calibration](../docs/img/dashboard-stage3-sil-sensors-managed.jpg)
* **Navigation** (extended): the GNSS bias `b_p` and the altimeter bias
  `b_h` with their sigmas, the active monitor flags (GNSS and altimeter
  bias and innovation monitors) and the gimbal trim, from `SensorHealth`.

  ![SIL hover after landing: Navigation filter panel with the biases, monitors and gimbal trim](../docs/img/dashboard-stage3-sil-navigation.jpg)
* **Voter** (triplex only; hidden until a `VoterStatus` arrives): per
  channel the state, reason and isolation tick (the tick as sent: the
  ground assumes no tick rate); miscompares, omissions,
  retransmissions and rejoins; lag, maximum answer time, last stamp acked,
  loop overruns and maximum planner wait (answer time over 100 ms and
  planner wait over 1 s, the FDIR-18 bounds, are marked); the relayed
  channel, the last vote and the vote counts, host overruns and the pacing.

  ![Fake vehicle (--stage3 --triplex): receiver C isolated by cross-comparison, channel B isolated (EXITED), the vote DUPLEX_AGREE, and the decoded events](../docs/img/dashboard-stage3-fake-voter.jpg)

  `SensorHealth` and `VoterStatus` are snapshots: the station keeps the
  newest of each and sends it on connect instead of a backlog, and drops
  both when fsw restarts (MET back by more than 1 s), so a simplex run
  after a triplex one shows no Voter view. Changes of the set status,
  isolations and channel states are also logged.
* **Link**: AOS/LOS counts, time since the last packet, loss %, rejected
  datagrams by reason (CRC, size, header, enum/bool, unknown or misrouted
  APID), decode warnings (accepted packets with `UNKNOWN(n)` enum values), lost events (`event_id` gaps) and events fsw dropped onboard, and per
  APID the rate, received, lost, reordered and duplicate counts.
* **Commands**: ARM, DISARM, LAUNCH (target altitude, hover duration), LAND AT
  (a pad from the site file, launch pad last; two clicks, the first naming the pad), NOOP and a two-click ABORT. Buttons valid in the current flight mode are highlighted;
  the others can still be sent and fsw nacks them. The history shows each
  `cmd_seq`, status, transmissions, round-trip latency and nack reason. One
  command is outstanding at a time (others are refused as busy); ABORT
  pre-empts it, and the pre-empted command shows `SUPERSEDED`. LAND_AT rows
  name the pad. A pad not in the site file is refused by the station before
  uplink (`BadArgument`); fsw answers one it does not know with `UNKNOWN_PAD`.

  ![Fake vehicle: navigation error charts with yaw not judged, events of a NAV_INVALID episode, and LAND_AT in the command history](../docs/img/dashboard-stage2-errors-commands.jpg)

The dashboard redraws at display rate (not telemetry rate) and gets the last
120 s of telemetry on connect, so a browser opened mid-flight is complete.

## Design

```
UDP :47200 ─┐                                   ┌─ WebSocket /ws ── dashboard(s)
UDP :47210 ─┼─► receivers ─► station core ──────┼─ GET /api/status
            │   (rx time)    Processor          └─ POST /api/command
replay ─────┘                CommandManager ──► UDP :47201 (fsw)
                             RecordWriter ────► .hsrec
                             history ─────────► commands.jsonl
```

The protocol logic is sans-IO and unit tested without sockets or clocks:

| Module | Role |
|---|---|
| `telemetry::Processor` | Decode via `hs_msgs::decode_any` (enum policy per message, ICD §7; undefined values of the open downlink counted as warnings), port/APID check, per-APID sequence tracking, event-id gaps, link monitors. Takes `(source, rx time, bytes)`, returns updates. |
| `seq::SequenceTracker` | 14-bit sequence accounting with wrap: gaps count as lost; a missing count that arrives later moves from lost to reordered; repeats are duplicates; a jump far backwards resyncs (sender restart). |
| `link::LinkMonitor` | AOS on the first valid packet; LOS when nothing valid arrives for 500 ms (25 frames at 50 Hz). |
| `command::CommandManager` | First `cmd_seq` = `last_cmd_seq + 1` from the first telemetry; ICD argument checks before uplink; matches `CMD_ACK`/`CMD_NACK` (source `UPLINK`) by `cmd_seq`; retransmits the identical bytes after 500 ms, 3 times, then reports `TIMED_OUT`; marks a timed-out command as processed only if `last_cmd_seq` later equals its `cmd_seq`. One command is outstanding at a time, so a lost ack is answered by fsw's re-ack of the same `cmd_seq`; others are refused with `BUSY` until it completes, except ABORT, which pre-empts it (`SUPERSEDED`). A `STALE_SEQUENCE` answer to a retransmission means the outcome is lost (`UNKNOWN`). |
| `recording` | `.hsrec` format 2: 32-byte header (magic, version, schema hash, start time) and records of `sync u32 (0x1ACFFC1D), rx_offset_ns u64, source u8, len u16, bytes, crc u16`. Raw datagrams, valid or not, plus the uplinked commands. A damaged record (bad sync, source, length or CRC) is skipped: the reader resyncs on the next sync marker that starts a record with a valid CRC, and `replay`/`export-csv` warn with the number of stretches and bytes skipped. A truncated tail (crash: a record that starts with the sync marker and whose declared length runs past the end of the file) reads cleanly; anything else at the end (a bad CRC on the last record, garbage, a lost sync marker) is reported as damage. Format 1 files (no sync, no CRC) still read; damage there ends the readable part with a warning instead of an error. Reading streams through a 64 KiB buffer. |
| `replay` | Feeds records to the same core stamped with the recorded times, so a replay reproduces the live updates exactly; speed only changes delivery time. |
| `station` | One tokio task owns all state and consumes an input channel (datagrams, operator commands, 20 ms ticks, shutdown); no locks on the hot path. Shutdown (Ctrl-C included) closes the recording and command log before exit. |
| `filesink` | The recording and the command log are written by two threads, flushed once a second and synced at shutdown, so a slow disk never stalls ingest or the retry timers. The recording goes over a bounded queue (65 536 writes, minutes of telemetry): if it fills, records are dropped and counted. The command history goes over its own unbounded queue and is never dropped. The close-out log reports records written and dropped and history lines written and lost separately. |
| `server` | axum: static dashboard, WebSocket, JSON API; `Host` allow-list on every route, `Origin` check on the WebSocket and `POST`s, `Cache-Control`. A client that falls behind the broadcast channel (`Lagged`) gets every command record and the latest stats again, so a missed final `command` message cannot leave a command PENDING on its screen; telemetry it missed is only a gap in the plots. |
| `vehicle` | `com_height_above_base_m` and mass properties from `config/vehicle.toml`; base altitude and base-center position. |
| `naverr` | Pairs each `TelemetryState` with `TruthState` at the same tick (interpolated when the exact tick was lost, never across more than 100 ms) and computes estimate − truth; attitude error is Log(q_true⁻¹ ⊗ q_est) in body axes. Sigmas of 0 are "not provided". Bounded buffers; a truth restart clears them. |
| `fake` | `FakeVehicle`, see below. |

The ICD puts deterministic CI commanding in fsw (`hs-fsw --sequence`, keyed to
simulated MET), so the ground station has no script mode; it records the
resulting `SEQUENCE` acks like any other event.

### Fake vehicle

`hs-ground fake-vehicle` stands in for `hs-fsw` + `hs-sim` so the ground
station can be developed, tested and demoed alone. It runs a 100 Hz cycle with
a vertical point-mass model (vehicle mass and thrust from
`config/vehicle.toml`), a proportional speed controller, gust-driven attitude
wobble damped by the gimbal, and the ICD command rules: mode checks, LAUNCH
argument ranges, `QUEUE_FULL` beyond 8, re-ack of a repeated `cmd_seq`,
`STALE_SEQUENCE` below it, and no nack for undecodable commands. It sends
`TelemetryState` on even cycles (50 Hz) and events as they happen, with correct
ticks, MET and per-APID sequence counts. It is a test double, not guidance:
the profile only needs to look plausible.

`--stage2` adds what a stage-2 fsw and sim send: `TruthState` (to the truth
port), a synthetic navigation filter whose errors are drawn consistently with
the sigmas it reports (so the error view reads "consistent"), converging bias
estimates, the eleven counters with occasional gate rejections and late GNSS
fixes, `UNINITIALIZED` → `ALIGNING` → `NOMINAL`, and `LAND_AT`: a smooth
divert to a gate 5 m above the pad (`DIVERT`), then 1 m/s down
(`TERMINAL_DESCENT`), with a `GuidancePlan` at 2 Hz that replans from the
current state and the predicted touchdown. Unknown pads are nacked
`UNKNOWN_PAD`. `--nav-invalid-at s` injects a 3 s `INVALID` episode
(`NAV_INVALID` raised and cleared, `NAV_RESET`, ABORT if airborne). Without
`--stage2` it behaves as before: no truth, sigmas 0, no plans. `--stage3`
adds `SensorHealth` with measurement management on: every set `TRIPLEX`,
test statistics below threshold with occasional exclusions (per pair, each
unit showing the largest pair it belongs to, as `SensorHealth` defines
them), the receivers calibrated 20 fixes after boot (`GNSS_CALIBRATED`),
legs that close below 6 cm and count after a 5-cycle debounce
(`LEG_CONTACT`, before LANDED as in fsw).
`--sensor-fault-at s` steps receiver C off: the A-C and B-C statistics
climb past 1, so all three receivers read above 1 while C is `SUSPECT` for
3 epochs; then C is isolated (`CROSS_COMPARE`, `SENSOR_ISOLATED`, GNSS
`DUPLEX`) and only A-B is compared. `--triplex`
adds `VoterStatus` at 10 Hz and on every channel change; with
`--channel-fault-at s` channel B crashes and is isolated (`EXITED`,
`CHANNEL_ISOLATED`, vote `DUPLEX_AGREE`). Its
`BOOT_COMPLETE` event says it is the fake (value −1), so the events panel
and every recording of it read "FAKE VEHICLE".

## Format changes

* Recording format 2: every record starts with a sync marker and ends with a
  CRC-16, so a damaged record is skipped instead of ending the file. This
  build still reads format 1; older builds refuse format 2 files with a
  version error.

* Protocol 4 (stage 3 contract, docs/fdir.md): the telemetry source accepts
  `SensorHealth` (fsw, 10 Hz) and `VoterStatus` (hs-voter, triplex only) and
  counts them in the link statistics. `TelemetryEvent` names the new info
  codes. The ground PR of docs/fdir.md section 9.2 adds the Sensors and
  Voter views, the decoded event and nack values (`detail` in the JSON
  `event` message, `nack_detail` in the command record and
  `commands.jsonl`), the `sensor_health` and `voter` WebSocket messages,
  and two CSV files: `sensor_health.csv` (one row per packet: set status
  per kind; health, isolation, test statistic and excluded count per unit;
  calibration; raw contact and disqualification of legs 0 to 7;
  `legs_closed`; monitor flags; biases with sigmas; gimbal trim) and
  `voter.csv` (one row per packet: the twelve per-channel fields for A, B
  and C, then the relayed channel, the vote, the counts, pacing, the loop
  overrun mask and host overruns). Enum columns hold names, `UNKNOWN(n)`
  for undefined values.
  Compatibility: the text of a `CMD_NACK` event (log, dashboard,
  `events.csv` `text`) now ends with the decoded value for
  `TARGET_UNREACHABLE`, `NAV_NOT_READY`, `FAULT_ACTIVE` and
  `SENSORS_NOT_READY`, also when a stage-2 recording is exported, e.g.
  `...: FAULT_ACTIVE: active: NAV_INVALID`. Nothing in the repository
  parses that text; scripts that do should read `nack_reason` and `value`.
  INFO, fault and mode-change text is unchanged.

* Protocol 3 (stage 2): `state.csv` gains 29 columns after `events_dropped`
  (`nav_status`, the navigation sigmas and bias estimates, the six
  accept/reject counters, `target_pad_id`, `guidance_status`,
  `guidance_plan_id`, `time_to_go_s` and the predicted touchdown point);
  `uplink.csv` gains `pad_id`; the new `plans.csv` has one row per point of
  each `GuidancePlan`. The JSON `state` message carries the same values in
  `nav` and `guidance` objects, and a `plan` message carries each new plan.
  `state` and `truth` messages gain `base_position_m`, a new `nav_error`
  message carries estimate − truth with the sigmas (null when not provided),
  and `hello` carries the site (pads). The new `nav_error.csv` has one row
  per paired state (`err_*` = estimate − truth, the opposite sign of the δx in
  `docs/nav.md` §2 that `check_flight.py` uses; `pos_sigma_*_m`,
  `vel_sigma_*_mps`, `att_sigma_*_rad` empty when not provided,
  `truth_offset_ticks`). `LAND_AT` can be sent with
  `hs-ground cmd land_at --pad 2` or the dashboard; the command record and
  `commands.jsonl` carry `pad_id`.

* Protocol 2 (`InfoCode`): the `events.csv` `code` column holds names
  (`BOOT_COMPLETE`, `HARD_IMPACT`, ...) instead of the integers protocol 1
  wrote, and is empty for events other than INFO; the other kind-specific
  columns are likewise empty where they do not apply. Scripts that read the
  numbers can map them with the table in [`docs/icd.md`](../docs/icd.md) §7.1.
  A protocol 1 recording still exports (the wire layout did not change, so
  its codes get the same names), with the schema-mismatch warning.

## Tests

`cargo test -p hs-ground` (133 tests, about 8 s):

| Area | Tests |
|---|---|
| Golden packets | Every packet in `interface/golden/vectors.toml` that ground handles decodes through the processor with the right fields; every single-bit flip of every golden packet is rejected (CRC or header), as are truncated and padded datagrams. |
| Loss and reorder | In order, gaps, wrap at 16383, late arrivals across the wrap, duplicates, sender restart, bounded memory on huge gaps, a 2000-packet drop-and-swap permutation whose totals must add up; per-APID independence; event-id gaps, a reordered event pair (10, 12, 11, 13) counts nothing lost, late ids across the u32 wrap, fsw restart detected by the event tick going back. |
| Link | AOS, LOS exactly after the timeout, re-acquisition, LOS discovered at the next packet in a replay. |
| Commands | Session start from `last_cmd_seq`, increasing `cmd_seq` and CCSDS count, ack with latency, nack reason, duplicate acks ignored, `SEQUENCE` acks ignored, 3 retransmissions of identical bytes at 500/1000/1500 ms then timeout at 2000 ms, ack after a retry, re-ack of a retransmission after a lost ack, `STALE_SEQUENCE` to a retransmission is `UNKNOWN`, ABORT pre-empts an outstanding command (late answers update the superseded record), confirmation via telemetry only on an exact `last_cmd_seq`, argument validation (a LAND_AT pad outside the site is refused before uplink), JSON parsing (unknown fields named), a NACK with an undefined reason shown as `UNKNOWN(n)`. |
| Altitude and origin | Base altitude 0 on the pad and raised by tilt; built-in vehicle config matches the repository file; Origin allowed for same origin, no Origin and the allow list, refused for other sites, other ports, `null` and `file://`; the `Host` allow-list (loopback names on any port, `--http-host` unless unspecified, `--allow-origin` hosts, `--allow-host`). |
| Event names | INFO events are described by their `InfoCode` name (all ten); an undefined code (11, 255) with a valid CRC is kept, shown as `UNKNOWN(n)` in the JSON, text and CSV, re-encodes to the same bytes and counts as a decode warning, not a rejection; an undefined event kind shows every field; each kind-specific field appears only for its kind; undefined fault bits are named `UNKNOWN(code)`; the recording schema-mismatch notice names both hashes and how to find the matching build. |
| Recording and replay | Round trip, truncated tails, bad headers; a damaged source tag, length, payload byte or sync marker skips exactly that record and reading resumes; garbage with a false sync marker between records; a bad CRC on the last record, a lost sync marker on the last records, garbage after the file and a cut record after the file are reported as damage, not taken for a crash tail; format 1 files read, and damage in one keeps the records before it; a 5000-record file through several buffer refills; a stalled disk never blocks the core (records beyond the queue are dropped and counted, the rest written in order) and never drops a history line; processing a 30 s recording with loss, reordering, a corrupt packet and a 1.5 s outage twice gives identical updates; replaying it through the station core unpaced and at 20x gives the same updates as offline processing; CSV export row and column counts. |
| End to end (UDP loopback) | Fake vehicle + station + WebSocket: NACK `INVALID_IN_MODE`, ARM ack, LAUNCH ack and climb, local refusal of bad arguments, recovery after two dropped uplinks (acked on the third transmission), timeout after four transmissions, dashboard command round trip and `command_error`, uplink refused in replay, lost ack recovered by retransmission (with a second command refused as busy meanwhile), ABORT pre-empting an outstanding command, WebSocket `Origin` check (403 cross-site), DNS rebinding (`Host: evil.test:48580` with a matching `Origin` gets 403 on `/api/command`, `/api/nav-ack`, `/api/status`, static files and `/ws`, and nothing is uplinked), `Cache-Control` on `index.html`, the SPA fallback and hashed assets, a NAV_INVALID episode still in `hello` after a reconnect more than 120 s later and after an fsw restart, cleared only by a same-origin `POST /api/nav-ack` (which writes a `nav_ack` history line), Ctrl-C-equivalent shutdown flushing every received record to the recording; a WebSocket client that lags behind a burst still receives the final state of a command. |
| Navigation error | Error zero when estimate equals truth; pairing in either arrival order; interpolation across a lost truth sample (and none across a long gap); attitude error sign and axes (nav − truth, body frame); sigmas of 0 become null in the JSON and empty in `nav_error.csv`; bounded buffers; base-center position under tilt. |
| Stage-2 fake | A LAND_AT divert lands within 1 m of pad 2 (40, 30) through `DIVERT` and `TERMINAL_DESCENT`; plans have increasing ids and end on the pad; every state pairs with truth and ≥ 98 % of the nine error components fall inside ±3σ; unknown pads are nacked `UNKNOWN_PAD`; an injected INVALID raises and clears `NAV_INVALID`, emits `NAV_RESET`, aborts when airborne and recovers; without `--stage2` nothing new is sent. |
| Stage 3 | `SensorHealth` and `VoterStatus` views from a 40 s fake stream (sensor fault at 6 s, channel fault at 9 s): set status, isolation with reason and excluded count, calibration, legs debounced on the pad and open in flight, biases and trim, channel isolation with tick, vote and counts; deterministic processing and both CSV files; undefined enum values in each message (set status, health, isolation reason, channel state, channel fault, relayed channel, vote, pacing) shown as `UNKNOWN(n)` and counted as decode warnings, not rejections; the golden packets produce views. Every column of `sensor_health.csv` and `voter.csv` read back by its header name from a packet with a distinct value in every field. The fake's statistics follow the pair definition (all three receivers above 1 while C is suspect, A and B equal and C 0 once it is isolated) and `LEG_CONTACT` precedes LANDED. A fsw restart drops the station's `SensorHealth` and `VoterStatus` snapshots. Every stage-3 event value and nack value is decoded (a non-finite `NAV_NOT_READY` value reads undecodable); stage-2 INFO and fault event text is unchanged, and `CMD_NACK` text gains the decoded value where its reason carries one. |
| Fake vehicle | Scripted hover profile on base altitude (mode sequence, overshoot < 1.5 m, ±0.5 m hover, CoM 3 m above it, lands at 0 m, 10 s of hover, lands), 50 Hz state with tick/MET, command rules, queue overflow, determinism per seed. |

The web dashboard is type-checked (`strict`) and built in CI (`npm run build`); `npm test` (Node 24) checks the `UNKNOWN(n)` name and color fallbacks in `src/names.ts`; `src/mapmath.ts` (tracks keep only moved points, report whether a redraw is needed and stay bounded, ignore non-finite values; the fit is north up with equal scales and a minimum span; grid steps); `src/navcheck.ts` (a consistent Gauss-Markov filter never flagged in 20 min and a 0.7x optimistic one flagged most of the time; "no data" before 10 s and "no sigma" for stage-1 fsw; yaw never judged; INVALID samples not counted and leaving INVALID starts over; a worse verdict only after 2.5 s; the 30 s window; 10 s counter deltas across an fsw restart); and `src/metclock.ts`: chart time stays monotonic (backlog overlap and reordered states are skipped) and a MET step back of more than 1 s (fsw/sim restarted under a running station) clears the charts and the mode timeline instead of garbling them; and `src/stage3.ts`: the Sensors view (set status, health, isolation, the statistic bar with the threshold at 1, excluded count, each receiver's calibration on its own row, legs, the management-off note), the Navigation bias, monitor and trim block (a NaN trim shows "-"), and the Voter view (per-channel fields, vote summary, answer time and planner wait over the FDIR-18 bounds marked), each with undefined enum values shown as received in a neutral tone, and HTML escaping.

## Measured (WSL 2, Ubuntu 24.04, release build, loopback)

| Quantity | Value |
|---|---|
| Command round trip (`cmd noop`, 30 samples) | min 3.3 ms, median 6.3 ms, p90 8.3 ms, max 10.4 ms. The spread is the fake vehicle's 10 ms cycle: commands wait for the next cycle, as in fsw. |
| ARM with the first uplink dropped | acked after 512 ms on the second transmission (500 ms ack timeout) |
| Replay of an 81 s live session (4019 records) unpaced | under 10 ms including dashboard startup |
| Recording size | about 6.5 KiB/s at 50 Hz state plus events |
| Dashboard bundle | 93 kB JS (38 kB gzip), uPlot for charts |

## Layout

```
ground/
  src/
    bin/hs-ground.rs   CLI
    telemetry.rs seq.rs link.rs view.rs     ingest and accounting
    command.rs                               uplink, ack, retry
    recording.rs replay.rs csv.rs            files
    station.rs server.rs                     runtime and dashboard server
    naverr.rs                                estimate minus truth
    fake.rs fake_stage2.rs fake_stage3.rs   synthetic vehicle
    vehicle.rs                               vehicle config
  tests/               golden, replay, live (UDP end to end)
  web/                 dashboard (Vite, TypeScript strict, uPlot)
```

## Not yet

* Scoring of landing accuracy against truth (touchdown distance from the pad
  centre is visible on the map but not computed).
* Authentication on the dashboard: it binds to 127.0.0.1 by default
  (`--http-host` changes that); do not expose it.
