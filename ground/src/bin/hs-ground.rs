//! `hs-ground`: ground station entry point (placeholder).

use std::path::PathBuf;

use clap::{Parser, Subcommand};

/// hoverslam ground station: telemetry, commanding, recording and dashboard.
#[derive(Debug, Parser)]
#[command(name = "hs-ground", version, about, long_about = None)]
struct Cli {
    /// Base UDP port; the other ports are fixed offsets from it (docs/icd.md).
    #[arg(long, default_value_t = 47100, global = true)]
    port_base: u16,
    #[command(subcommand)]
    command: Option<Mode>,
}

#[derive(Debug, Subcommand)]
enum Mode {
    /// Live telemetry, command uplink and dashboard server.
    Live,
    /// Record telemetry to a file without a dashboard (headless, CI).
    Record {
        /// Output recording path.
        #[arg(long)]
        out: PathBuf,
    },
    /// Replay a recording to the dashboard.
    Replay {
        /// Recording to replay.
        file: PathBuf,
    },
}

fn main() -> anyhow::Result<()> {
    let cli = Cli::parse();
    println!(
        "hs-ground {} (placeholder): telemetry port {}, schema 0x{:016X}",
        env!("CARGO_PKG_VERSION"),
        hs_ground::DEFAULT_TELEMETRY_PORT,
        hs_msgs::SCHEMA_HASH
    );
    println!("{cli:?}");
    println!("ground station not implemented yet");
    Ok(())
}
