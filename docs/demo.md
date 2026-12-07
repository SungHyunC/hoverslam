# Live demo: fly the hopper from the dashboard

`scripts/demo.sh` runs the complete stage-1 system on one Linux (or WSL) host:

| Process | Role in the demo |
|---|---|
| `hs-sim --pacing realtime` | 6-DOF world, clock master, one physics tick per wall-clock millisecond; sends `TruthState` to the ground station so the dashboard overlays truth on the estimate |
| `hs-fsw` (no `--sequence`) | flight software, waits on the pad in IDLE for operator commands |
| `hs-ground live` | receives telemetry and truth, uplinks the operator's commands with ack tracking, serves the dashboard, records the session to `runs/` |

![Dashboard after an operator-commanded SIL flight: ARM, LAUNCH 20 m / 10 s, climb, hover, descent and landing, with the mode timeline](img/dashboard-sil-flight.jpg)

## Run it

In WSL (Ubuntu 24.04) or Linux, from the repository root, after the one-time setup in
[dev-setup.md](dev-setup.md):

```sh
(cd ground/web && npm ci && npm run build)   # once; Node 24 on Windows works on the same checkout
scripts/demo.sh                              # builds hs-fsw, hs-sim, hs-ground (release), starts all three
```

Then, in a browser on Windows or Linux:

1. Open <http://localhost:47280/>. WSL forwards localhost to Windows. The header shows
   `LIVE`, `CONNECTED`, `LINK AOS` and mode `IDLE`. The vehicle sits on the pad at
   altitude 0.0 m.
2. Press **ARM**. The command history shows `ARM` `ACKED`, and the timeline turns to `ARMED`.
3. Leave the defaults (target 20 m, hover 10 s) and press **LAUNCH**. After `ACKED` the
   vehicle goes through ASCENT, HOVER (about 10 s at 20.0 m), DESCENT and LANDED. Truth
   (`alt truth`, `vz truth`) appears in the chart legends next to the estimate.
4. About 2 s after touchdown `hs-sim` ends the run and `hs-fsw` exits after the shutdown
   handshake. The dashboard shows `LINK LOS` and keeps the whole flight on screen.
   Ctrl-C in the terminal stops `hs-ground`.

If a component cannot start (most often a port already in use by another demo or SIL
campaign), `demo.sh` stops at once and prints that component's error, for example
`hs-ground: bind telemetry port 47200: Address already in use`; pick another
`--port-base`. Ctrl-C, `kill` and a closed terminal stop all three processes within a
second.

`ABORT` (two clicks) works in any airborne mode and gives a controlled descent to the pad.
Commands that are not valid in the current mode are nacked by fsw with `INVALID_IN_MODE`.

![Events, link statistics and command history of the same flight](img/dashboard-sil-events-commands.jpg)

A short recording of the operator flow (12 frames: ARM, LAUNCH, hover, landing):
[img/dashboard-operator-flow.gif](img/dashboard-operator-flow.gif).

## Options

| Option | Default | Meaning |
|---|---|---|
| `--auto` | off | fsw flies `config/sequences/hover_demo.toml` (ARM at T+1 s, LAUNCH at T+2 s) without the operator |
| `--seed N` | 1 | `hs-sim` seed (wind gusts, sensor noise) |
| `--duration-s S` | 600 | simulated time limit, so the time on the pad waiting for the operator plus the flight |
| `--port-base P` | 47100 | ports per [icd.md](icd.md) §2; dashboard at P + 180 |
| `--no-build` | off | skip the builds |

Logs go to `out/demo/{ground,fsw,sim}.log`. The sim's `summary.json` and `truth.csv` go to
`out/demo/sim/`, and the ground recording and command log to `runs/`. A recording can be
replayed into the dashboard later with `hs-ground replay runs/<file>.hsrec`.

## Measured during the flight in the screenshots

Seed 1, operator commands, WSL 2 on the development PC. Source: `out/demo/sim/summary.json`
and the `hs-fsw` exit summary in `out/demo/fsw.log`.

| Quantity | Value |
|---|---|
| Command round trip, ARM / LAUNCH (dashboard → fsw ack → dashboard) | 7.2 ms / 1.8 ms, each acked on the first transmission |
| Hover altitude error, settled (max / RMS) | 0.048 m / 0.015 m |
| Touchdown vertical / lateral speed, distance from pad | 0.51 m/s / 0.01 m/s, 0.07 m |
| Sim verdict | PASS (vehicle intact, touchdown, landing position, hover) |
| Real-time pacing | 89.43 s simulated in 89.42 s wall, 0 deadline misses |
| Lockstep | 8,943 frames, 0 retransmissions, round trip mean 89 µs, max 298 µs |
| fsw cycle time | mean 32 µs, p99 ≤ 57 µs, max 237 µs, 0 overruns |
| Telemetry at the ground | 4,472 TelemetryState + 4,472 TruthState, 12 events, 0 lost, 0 rejected |
