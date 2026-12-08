//! `hs-nav-replay`: runs the Rust navigation filter over a sensor replay log
//! and writes its nav output file (docs/nav.md section 10).
//!
//! ```text
//! hs-nav-replay out/sil/seed-0001/sim/sensors.hssens out/nav/seed-0001.rust.hsnav
//! hs-nav-replay --nav my-nav.toml --stats stats.json LOG OUTPUT
//! ```
//!
//! Exit codes: 0 written; 1 the log could not be read or the output written;
//! 2 usage or configuration error (including the checks of docs/nav.md
//! section 9.2).

use std::path::PathBuf;
use std::process::ExitCode;

use anyhow::Context;
use clap::Parser;
use hs_nav_replay::{replay_file, require_file, status_name, Config};

/// Runs the Rust navigation filter (docs/nav.md) over a sensor replay log
/// and writes a nav output file (implementation 2).
#[derive(Debug, Parser)]
#[command(name = "hs-nav-replay", version, about, long_about = None)]
struct Cli {
    /// Sensor replay log (.hssens) to read.
    log: PathBuf,
    /// Nav output file (.hsnav) to write.
    output: PathBuf,
    /// Vehicle parameters (sensor specifications).
    #[arg(long, default_value = "config/vehicle.toml")]
    vehicle: PathBuf,
    /// Landing pads (the launch pad).
    #[arg(long, default_value = "config/site.toml")]
    site: PathBuf,
    /// Navigation filter tuning.
    #[arg(long, default_value = "config/nav.toml")]
    nav: PathBuf,
    /// Also write the replay's timing and final state as JSON here.
    #[arg(long, value_name = "PATH")]
    stats: Option<PathBuf>,
    /// Print only errors and warnings.
    #[arg(long, short)]
    quiet: bool,
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    let config = match Config::load(&cli.vehicle, &cli.site, &cli.nav) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("hs-nav-replay: {e:#}");
            return ExitCode::from(2);
        }
    };
    if let Err(e) = require_file(&cli.log, "sensor log") {
        eprintln!("hs-nav-replay: {e:#}");
        return ExitCode::from(2);
    }
    let stats = match replay_file(&cli.log, &config, &cli.output) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("hs-nav-replay: {e:#}");
            return ExitCode::from(1);
        }
    };
    for w in &stats.warnings {
        eprintln!("hs-nav-replay: warning: {w}");
    }
    if let Some(path) = &cli.stats {
        let text = format!("{:#}\n", stats.to_json());
        if let Err(e) =
            std::fs::write(path, text).with_context(|| format!("writing {}", path.display()))
        {
            eprintln!("hs-nav-replay: {e:#}");
            return ExitCode::from(1);
        }
    }
    if !cli.quiet {
        let us = |d: std::time::Duration| d.as_secs_f64() * 1e6;
        eprintln!(
            "hs-nav-replay: {} frames ({} ignored) -> {} in {:.3} s ({:.0} frames/s); \
             filter step mean {:.1} us, p99 {:.1} us, max {:.1} us; final status {}, counts {:?}",
            stats.frames,
            stats.ignored,
            cli.output.display(),
            stats.elapsed.as_secs_f64(),
            stats.throughput_fps(),
            us(stats.step_mean()),
            us(stats.step_quantile(0.99)),
            us(stats.step_quantile(1.0)),
            status_name(stats.last.nav_status),
            stats.last.counts,
        );
    }
    ExitCode::SUCCESS
}
