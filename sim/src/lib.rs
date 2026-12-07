//! hoverslam vehicle simulator (placeholder).
//!
//! The simulator is the clock master of the software-in-the-loop setup: it
//! integrates the 6-DOF vehicle at 1 kHz and exchanges `SensorFrame` /
//! `ActuatorCommand` packets with flight software in lockstep at 100 Hz
//! (see `docs/icd.md`). This crate currently only exposes the link constants.

/// Physics tick rate in Hz.
pub const PHYSICS_RATE_HZ: u32 = 1000;
/// A `SensorFrame` is sent every this many physics ticks (100 Hz fsw rate).
pub const FSW_RATE_DIVIDER: u32 = 10;
/// Default UDP port the simulator binds for the lockstep link.
pub const DEFAULT_SIM_PORT: u16 = 47101;
/// Default UDP port flight software listens on for the lockstep link.
pub const DEFAULT_FSW_LOCKSTEP_PORT: u16 = 47100;
/// Default UDP port the ground station listens on for `TruthState`.
pub const DEFAULT_TRUTH_PORT: u16 = 47210;

/// Mission elapsed time in microseconds for a physics tick.
pub const fn met_us(tick: u64) -> u64 {
    tick * 1_000_000 / PHYSICS_RATE_HZ as u64
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn met_from_tick() {
        assert_eq!(met_us(0), 0);
        assert_eq!(met_us(1), 1_000);
        assert_eq!(met_us(10_000), 10_000_000);
    }

    #[test]
    fn fsw_rate_is_100_hz() {
        assert_eq!(PHYSICS_RATE_HZ / FSW_RATE_DIVIDER, 100);
    }
}
