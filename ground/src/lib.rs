//! hoverslam ground station.
//!
//! Receives `TelemetryState` / `TelemetryEvent` from flight software (and
//! optionally `TruthState` from the simulator), measures the link, records raw
//! packets, uplinks `Command` packets with sequence numbers and ack/retry
//! tracking, and serves a web dashboard over HTTP and WebSocket. All wire
//! formats follow `docs/icd.md`; packet codecs come from `hs-msgs`.
//!
//! The protocol logic is sans-IO so it can be tested without sockets or
//! clocks: [`telemetry::Processor`] (decode and link accounting),
//! [`command::CommandManager`] (uplink, ack, retry) and
//! [`fake::FakeVehicle`] (synthetic telemetry source). [`station`] wires them
//! to tokio sockets and timers; [`server`] exposes the dashboard.

pub mod command;
pub mod csv;
pub mod fake;
pub mod filesink;
pub mod link;
pub mod naverr;
pub mod navlatch;
pub mod ports;
pub mod recording;
pub mod replay;
pub mod seq;
pub mod server;
pub mod station;
pub mod telemetry;
pub mod vehicle;
pub mod view;

pub use ports::Ports;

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

    #[test]
    fn default_base_gives_default_ports() {
        let p = Ports::from_base(ports::DEFAULT_PORT_BASE).unwrap();
        assert_eq!(p.telemetry, DEFAULT_TELEMETRY_PORT);
        assert_eq!(p.fsw_command, DEFAULT_FSW_COMMAND_PORT);
        assert_eq!(p.truth, DEFAULT_TRUTH_PORT);
        assert_eq!(p.dashboard, DEFAULT_DASHBOARD_PORT);
    }
}
