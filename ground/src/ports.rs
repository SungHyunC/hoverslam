//! Port assignment from `--port-base` (docs/icd.md, section 2).

/// Default `--port-base`.
pub const DEFAULT_PORT_BASE: u16 = 47100;

/// Every port the ground station uses, derived from one base.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ports {
    /// UDP, bound by ground: `TelemetryState`, `TelemetryEvent` from fsw (+100).
    pub telemetry: u16,
    /// UDP, bound by fsw: `Command` from ground (+101).
    pub fsw_command: u16,
    /// UDP, bound by ground: `TruthState` from sim (+110).
    pub truth: u16,
    /// TCP, bound by ground: HTTP + WebSocket dashboard (+180).
    pub dashboard: u16,
}

impl Ports {
    /// Ports for a base, or `None` if any offset overflows `u16`.
    pub fn from_base(base: u16) -> Option<Self> {
        Some(Self {
            telemetry: base.checked_add(100)?,
            fsw_command: base.checked_add(101)?,
            truth: base.checked_add(110)?,
            dashboard: base.checked_add(180)?,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn overflow_is_rejected() {
        assert!(Ports::from_base(65_400).is_none());
        assert!(Ports::from_base(65_355).is_some());
    }
}
