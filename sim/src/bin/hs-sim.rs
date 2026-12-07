//! `hs-sim`: vehicle simulator entry point (placeholder).

use std::path::PathBuf;

use clap::{Parser, ValueEnum};

/// Wall-clock pacing of the simulation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
enum Pacing {
    /// Tick n is not simulated before wall start + n ms (live demos).
    Realtime,
    /// No sleeping, lockstep only (CI).
    Afap,
}

/// hoverslam 6-DOF vehicle simulator and lockstep clock master.
#[derive(Debug, Parser)]
#[command(name = "hs-sim", version, about, long_about = None)]
struct Cli {
    /// Vehicle parameters shared with flight software.
    #[arg(long, default_value = "config/vehicle.toml")]
    vehicle: PathBuf,
    /// Wall-clock pacing.
    #[arg(long, value_enum, default_value_t = Pacing::Realtime)]
    pacing: Pacing,
    /// Scenario RNG seed (sensor noise, wind).
    #[arg(long, default_value_t = 1)]
    seed: u64,
    /// Simulated duration limit in seconds.
    #[arg(long, default_value_t = 120.0)]
    duration_s: f64,
    /// Base UDP port; the other ports are fixed offsets from it (docs/icd.md).
    #[arg(long, default_value_t = 47100)]
    port_base: u16,
}

fn main() -> anyhow::Result<()> {
    let cli = Cli::parse();
    println!(
        "hs-sim {} (placeholder): physics {} Hz, fsw every {} ticks, schema 0x{:016X}",
        env!("CARGO_PKG_VERSION"),
        hs_sim::PHYSICS_RATE_HZ,
        hs_sim::FSW_RATE_DIVIDER,
        hs_msgs::SCHEMA_HASH
    );
    println!("{cli:?}");
    println!("simulation not implemented yet");
    Ok(())
}
