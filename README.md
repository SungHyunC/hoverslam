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
[docs/messages.md](docs/messages.md) (generated field tables).

## Roadmap

| Stage | Goal | Status |
|---|---|---|
| 0 | Repository, interface contract, code generator, CI | done |
| 1 | Hover demo: arm, launch to a target altitude, hover, descend, land | in progress |
| 2 | Precision landing on an offset pad with wind | planned |
| 3 | Monte Carlo SIL in CI with fault injection; triple-redundant fsw with voting | planned |
| 4 | (optional) Sensor node on a microcontroller in `no_std` Rust | planned |

## Repository layout

| Path | Contents |
|---|---|
| [`fsw/`](fsw) | Flight software, C++20, CMake, GoogleTest |
| [`sim/`](sim) | Vehicle simulator, Rust (`hs-sim`) |
| [`ground/`](ground) | Ground station, Rust (`hs-ground`), and the web dashboard in `ground/web` |
| [`interface/`](interface) | `messages.toml` and generated golden vectors |
| [`tools/msggen/`](tools/msggen) | C++/Rust code generator |
| [`crates/hs-msgs/`](crates/hs-msgs) | Generated Rust packet codecs |
| [`config/`](config) | `vehicle.toml` (shared by sim and fsw), command sequences |
| [`scripts/`](scripts) | Build and test entry points (used by CI too) |
| [`docs/`](docs) | Architecture, ICD, message reference, dev setup |

## Build and test (Linux or WSL)

Prerequisites: g++ ≥ 13, CMake ≥ 3.25, Ninja, Rust stable (rustup), Node 24 for
the dashboard. Full instructions, including WSL tips: [docs/dev-setup.md](docs/dev-setup.md).

```sh
scripts/check-all.sh          # msggen drift check, Rust fmt/clippy/test, fsw debug + ASan/UBSan

scripts/msggen.sh             # regenerate code after editing interface/messages.toml
scripts/rust.sh               # cargo fmt --check, clippy -D warnings, cargo test
scripts/fsw.sh debug          # or: release | asan
(cd ground/web && npm ci && npm run build)
```

Build outputs go to `~/.cache/hoverslam/` (override with `HS_BUILD_ROOT`).

## Run

Stage 1 is under construction; the binaries currently start, print their
configuration and exit.

```sh
~/.cache/hoverslam/fsw-debug/hs-fsw --help
cargo run -p hs-sim -- --help
cargo run -p hs-ground -- --help
```

The intended CI flight, once the processes are implemented:

```sh
hs-fsw --sequence config/sequences/hover_demo.toml &
hs-sim --pacing afap
```

## Notice

This is an independent project, not affiliated with any launch provider.
