# ground: ground station (Rust) and dashboard (TypeScript)

Status: placeholder. `hs-ground --help` shows the planned modes (`live`,
`record`, `replay`). The ground station will decode and record telemetry,
uplink commands with sequence numbers and ack tracking (`docs/icd.md`,
section 8), and serve the dashboard in `web/` over WebSocket.
