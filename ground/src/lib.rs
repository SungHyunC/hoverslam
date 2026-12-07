//! hoverslam ground station (placeholder).
//!
//! Receives `TelemetryState` / `TelemetryEvent` from flight software, records
//! and replays them, uplinks `Command` packets and serves the web dashboard
//! (see `docs/icd.md`). This crate currently only exposes the link constants.

/// Default UDP port the ground station listens on for fsw telemetry.
pub const DEFAULT_TELEMETRY_PORT: u16 = 47200;
/// Default UDP port flight software listens on for commands.
pub const DEFAULT_FSW_COMMAND_PORT: u16 = 47201;
/// Default UDP port the ground station listens on for sim `TruthState`.
pub const DEFAULT_TRUTH_PORT: u16 = 47210;
/// Default TCP port of the dashboard HTTP/WebSocket server.
pub const DEFAULT_DASHBOARD_PORT: u16 = 47280;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ports_are_distinct() {
        let ports = [
            DEFAULT_TELEMETRY_PORT,
            DEFAULT_FSW_COMMAND_PORT,
            DEFAULT_TRUTH_PORT,
            DEFAULT_DASHBOARD_PORT,
        ];
        for (i, a) in ports.iter().enumerate() {
            assert!(ports[i + 1..].iter().all(|b| a != b));
        }
    }
}
