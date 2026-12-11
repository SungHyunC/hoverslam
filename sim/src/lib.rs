//! hoverslam vehicle simulator.
//!
//! The simulator is the clock master of the software-in-the-loop setup: it
//! integrates the 6-DOF vehicle at 1 kHz (RK4) and exchanges `SensorFrame` /
//! `ActuatorCommand` packets with flight software in lockstep at 100 Hz
//! (see `docs/icd.md`). It can also fly standalone with a built-in
//! controller or a scripted actuator profile.
//!
//! | Module | Content |
//! |---|---|
//! | [`math`] | `Vec3`, Hamilton quaternion |
//! | [`rng`] | seeded xoshiro256++ streams |
//! | [`config`] | `config/vehicle.toml` reader |
//! | [`scenario`] | scenario TOML reader |
//! | [`dispersion`] | per-seed vehicle, engine and sensor dispersions |
//! | [`dynamics`] | forces, moments, ground contact, RK4 |
//! | [`engine`] | ignition, throttle lag, gimbal servo and limits |
//! | [`wind`] | steady wind, Gauss-Markov gusts, Dryden turbulence |
//! | [`sensors`] | IMU, GNSS, altimeter (three units each), leg switches, chamber pressure, gimbal resolver |
//! | [`faults`] | per-unit sensor faults, leg-switch faults, common GNSS drift |
//! | [`monitor`] | liftoff, touchdown, crash detection, flight statistics |
//! | [`sim`] | one simulated run, stepped tick by tick |
//! | [`control`] | `FlightComputer` trait, built-in controller, scripted profile |
//! | [`lockstep`] | UDP lockstep link to fsw, `TruthState` sender |
//! | [`runner`] | the run loop, truth CSV, run summary |
//! | [`render_export`] | opt-in render export: forces, leg compressions, the run's geometry |
//!
//! There is no global state: a [`sim::Simulation`] owns everything it uses,
//! so many runs can execute in parallel in one process.

pub mod config;
pub mod control;
pub mod dispersion;
pub mod dynamics;
pub mod engine;
pub mod faults;
pub mod lockstep;
pub mod math;
pub mod monitor;
pub mod render_export;
pub mod rng;
pub mod runner;
pub mod scenario;
pub mod sensors;
pub mod sim;
pub mod wind;

/// Physics tick rate in Hz.
pub const PHYSICS_RATE_HZ: u32 = 1000;
/// A `SensorFrame` is sent every this many physics ticks (100 Hz fsw rate).
pub const FSW_RATE_DIVIDER: u32 = 10;
/// Default base UDP port (docs/icd.md, section 2).
pub const DEFAULT_PORT_BASE: u16 = 47100;
/// Largest port offset from the base in docs/icd.md section 2 (the ground
/// station's HTTP port, +180).
pub const MAX_PORT_OFFSET: u16 = 180;
/// Largest `--port-base` for which every ICD port fits in 16 bits.
pub const MAX_PORT_BASE: u16 = u16::MAX - MAX_PORT_OFFSET;

/// `port_base + offset`, or an `InvalidInput` error if it does not fit in a port number.
pub fn port(port_base: u16, offset: u16) -> std::io::Result<u16> {
    port_base.checked_add(offset).ok_or_else(|| {
        std::io::Error::new(
            std::io::ErrorKind::InvalidInput,
            format!("port base {port_base} + {offset} exceeds 65535 (largest port base {MAX_PORT_BASE})"),
        )
    })
}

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
