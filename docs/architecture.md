# Architecture

hoverslam flies a small propulsive-landing rocket ("hopper") entirely in
software: flight software, a physics simulator and a ground station run as three
separate Linux processes that talk over UDP, exactly as they would over a real
vehicle bus and radio link. The interface contract is [icd.md](icd.md).

## Processes

```mermaid
flowchart LR
    subgraph SIL["Software-in-the-loop host (Linux / WSL)"]
        direction LR
        SIM["<b>hs-sim</b> (Rust)<br/>6-DOF rigid body, RK4 @ 1 kHz<br/>engine + gimbal dynamics, mass depletion<br/>wind, ground contact<br/>IMU / GNSS / altimeter models (seeded)<br/><i>clock master</i>"]
        FSW["<b>hs-fsw</b> (C++20)<br/>100 Hz GNC loop<br/>estimation, guidance, control<br/>mode state machine, FDIR<br/>telemetry + command handling<br/><i>no heap after init</i>"]
        GND["<b>hs-ground</b> (Rust, tokio)<br/>decode, record, replay<br/>command uplink + ack tracking<br/>WebSocket server"]
        WEB["<b>dashboard</b> (TypeScript, Vite)<br/>live plots, mode, faults, commands"]
    end

    SIM -- "SensorFrame 100 Hz<br/>UDP :47100" --> FSW
    FSW -- "ActuatorCommand 100 Hz<br/>UDP :47101" --> SIM
    FSW -- "TelemetryState 50 Hz<br/>TelemetryEvent<br/>UDP :47200" --> GND
    GND -- "Command<br/>UDP :47201" --> FSW
    SIM -. "TruthState 50 Hz<br/>UDP :47210" .-> GND
    GND -- "WebSocket :47280" --> WEB
```

| Process | Language | Role | Code |
|---|---|---|---|
| `hs-fsw` | C++20, CMake | The flight software under test. Purely reactive in SIL: one GNC cycle per `SensorFrame`. | [`fsw/`](../fsw) |
| `hs-sim` | Rust | The world: vehicle dynamics, actuators, sensors, environment. Owns simulated time and paces the run. | [`sim/`](../sim) |
| `hs-ground` | Rust + TypeScript | Operator side: telemetry display, recording/replay, command uplink. | [`ground/`](../ground) |

## Data flows

### Lockstep (sim ↔ fsw)

```mermaid
sequenceDiagram
    participant S as hs-sim (clock master)
    participant F as hs-fsw
    participant G as hs-ground
    S->>F: SimHello (protocol, schema hash, rates, seed)
    F->>S: FswHelloAck (OK)
    loop every 10 physics ticks (100 Hz)
        S->>F: SensorFrame(tick n)
        Note over F: one GNC cycle<br/>(commands, estimate, guide, control)
        F->>S: ActuatorCommand(tick n)
        F-->>G: TelemetryState (every 2nd cycle), TelemetryEvent
        Note over S: integrate ticks n..n+10<br/>with the held command
    end
    S->>F: SimShutdown(reason)
    F->>S: FswShutdownAck(stats)
```

The simulator never advances past tick `n` until fsw has answered for tick `n`,
so a run is deterministic and identical in real-time and as-fast-as-possible
pacing.

### Commanding (ground → fsw)

The operator issues `ARM`, `LAUNCH(target_altitude_m, hover_duration_s)`,
`ABORT` and so on from the dashboard. `hs-ground` sends a `Command` with a
sequence number, fsw executes it at the start of its next cycle and replies
with a `CMD_ACK` or `CMD_NACK` event; the ground retries on timeout. In CI the
same commands come from a sequence file loaded by fsw and keyed to mission
elapsed time ([icd.md §8.3](icd.md#83-deterministic-command-injection-ci)).

## Single sources of truth

```mermaid
flowchart TB
    TOML["interface/messages.toml"] --> GEN["tools/msggen (Rust)"]
    GEN --> CPP["fsw/include/hoverslam/msgs/*.hpp<br/>header-only C++20"]
    GEN --> RS["crates/hs-msgs/src/generated.rs<br/>no_std Rust"]
    GEN --> GOLD["golden vectors<br/>(reference encoder)"]
    GEN --> MD["docs/messages.md"]
    GOLD --> T1["GoogleTest (fsw)"]
    GOLD --> T2["cargo test (hs-msgs)"]
    CPP --> T1
    RS --> T2
    VEH["config/vehicle.toml"] --> FSWC["fsw (toml++)"]
    VEH --> SIMC["sim (toml crate)"]
    SITE["config/site.toml"] --> FSWC
    SITE --> SIMC
    SITE --> GNDC["ground (crates/hs-site)"]
```

* **Packets**: `interface/messages.toml` defines every packet. Generated code is
  committed and CI fails if it drifts. The schema hash is exchanged in the
  lockstep handshake, so binaries built from different definitions refuse to
  fly together.
* **Vehicle**: `config/vehicle.toml` is read by both the simulator (truth model)
  and flight software (its own model of the vehicle). Stage 3 will perturb the
  simulator's copy for Monte Carlo dispersions while fsw keeps the nominal one.
* **Site**: `config/site.toml` lists the landing pads (ICD §11). sim, fsw and
  ground read it with the same checks, so a pad id means the same place to all
  three.
* **Navigation**: [nav.md](nav.md) specifies the stage-2 filter precisely
  enough for the C++ (fsw) and Rust (replay) implementations to agree to 1e-9,
  and the stage-3 measurement management of the redundant sensors in front
  of it (section 12).
* **Fault tolerance**: [fdir.md](fdir.md) is the stage-3 contract: the fault
  model and requirements, the redundant sensors, the triplex fsw behind
  hs-voter, the fault catalogue and the Monte Carlo acceptance.
  `hs-sim --record-sensors` records the `SensorFrame` stream fsw received;
  each implementation replays it (the Python reference, `hs-nav-replay` for
  the Rust filter in `crates/hs-nav`, `hs-fsw-nav-replay` for fsw's C++
  filter, the one that flies) and CI's nav cross-check compares their
  outputs frame by frame (nav.md section 10.3).

## Repository layout

```
interface/           messages.toml (packet definitions), golden/ (generated vectors),
                     nav/reference_vector.json (navigation conformance vector)
tools/msggen/        code generator (Rust CLI)
crates/hs-msgs/      generated Rust packet codecs (no_std) + framing
fsw/                 flight software (C++20, CMake, GoogleTest)
  include/hoverslam/msgs/   generated C++ packet codecs (header-only)
sim/                 simulator (Rust lib + hs-sim binary)
ground/              ground station (Rust lib + hs-ground binary)
  web/               dashboard (TypeScript, Vite)
config/              vehicle.toml, site.toml, nav.toml, command sequences
crates/hs-site/      site.toml reader (sim, ground)
crates/hs-sensorlog/ sensor replay log and nav output file formats
crates/hs-nav/       navigation filter of nav.md in Rust (replay and cross-check)
tools/nav/           Python reference navigation filter, reference vector,
                     flight check, Python replay and the cross-check driver
  testdata/          cross-check conformance logs and variant configuration
tools/nav-replay/    hs-nav-replay and hs-nav-compare (nav cross-check)
scripts/             build/test entry points used locally and in CI
docs/                ICD, architecture, message reference, dev setup
```

## Design rules

* **Module boundaries follow process boundaries.** The only coupling between
  `fsw/`, `sim/` and `ground/` is the packet interface, `vehicle.toml` and `site.toml`; each
  has its own CI job and can be changed independently.
* **Real-time discipline in fsw**: fixed-size buffers, no heap allocation and no
  exceptions inside the GNC loop after init; execution time is measured every
  cycle and reported in telemetry.
* **Determinism**: simulated time only, seeded noise, lockstep, sequence-file
  commanding. A CI run is reproducible bit for bit on the same target and
  toolchain (the platform math library can change the last bits elsewhere).
* **Fail loudly at the edges**: strict decoding (size, header, CRC, enum and bool
  ranges), schema hash in the handshake, explicit exit codes.

## Roadmap hooks

| Stage | What changes | Where it plugs in |
|---|---|---|
| 1. Hover demo | Ascend, hover, descend, land on the pad | this baseline |
| 2. Precision landing | Divert to an offset pad, terminal guidance | fsw guidance; sim wind/terrain; `TruthState` scoring |
| 3. Monte Carlo SIL in CI, fault injection, triple-redundant fsw with voting | Many parallel runs; three units of each sensor; three fsw replicas | `--port-base` per run, seeded dispersions, the per-unit `SensorFrame` and `SensorHealth`, `FaultCode`s, hs-voter between the sim and three fsw replicas ([fdir.md](fdir.md)) |
| 4. Sensor node on a microcontroller | IMU node in `no_std` Rust | `hs-msgs` is already `no_std` |
