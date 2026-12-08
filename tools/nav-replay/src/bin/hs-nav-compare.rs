//! `hs-nav-compare`: the agreement test of docs/nav.md section 8.3 on two
//! nav output files made from the same sensor log and configuration.
//!
//! ```text
//! hs-nav-compare seed-0001.python.hsnav seed-0001.rust.hsnav
//! hs-nav-compare --json report.json REFERENCE CANDIDATE
//! ```
//!
//! The first file is the reference (`b` in section 8.3: its values and
//! sigmas scale the tolerances), the second the implementation under test.
//! Exit codes: 0 the files agree; 1 they differ; 2 usage error, unreadable
//! file, or files refused because their headers name different sensor logs
//! or configuration files, or the same implementation: an implementation
//! compared with itself cross-checks nothing. `--same-implementation`
//! compares such files anyway, as a regression test.

use std::path::PathBuf;
use std::process::ExitCode;

use clap::Parser;
use hs_nav::compare::{Tolerance, STATE_NAMES};
use hs_nav_replay::{compare_files, implementation_name, CompareError, CompareOptions};

/// Compares two nav output files (docs/nav.md section 8.3).
#[derive(Debug, Parser)]
#[command(name = "hs-nav-compare", version, about, long_about = None)]
struct Cli {
    /// Reference nav output file (b in section 8.3).
    reference: PathBuf,
    /// Nav output file under test (a in section 8.3).
    candidate: PathBuf,
    /// Write the comparison as JSON here.
    #[arg(long, value_name = "PATH")]
    json: Option<PathBuf>,
    /// Tolerance for every quantity (section 8.3: 1e-9).
    #[arg(long, default_value_t = 1e-9)]
    tolerance: f64,
    /// Compare two outputs of the same implementation instead of refusing
    /// them (a regression test, not a cross-check).
    #[arg(long)]
    same_implementation: bool,
    /// Print only the verdict line.
    #[arg(long, short)]
    quiet: bool,
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    if !(cli.tolerance.is_finite() && cli.tolerance >= 0.0) {
        eprintln!("hs-nav-compare: --tolerance must be finite and >= 0");
        return ExitCode::from(2);
    }
    let tolerance = Tolerance {
        state_relative: cli.tolerance,
        quaternion_absolute: cli.tolerance,
        covariance_relative: cli.tolerance,
    };
    let options = CompareOptions {
        tolerance,
        same_implementation: cli.same_implementation,
    };
    let outcome = match compare_files(&cli.reference, &cli.candidate, options) {
        Ok(o) => o,
        Err(e @ (CompareError::Refused(_) | CompareError::SameImplementation(_))) => {
            let hint = match e {
                CompareError::SameImplementation(_) => {
                    " (--same-implementation compares them anyway)"
                }
                _ => "",
            };
            eprintln!(
                "hs-nav-compare: {} vs {}: {e}{hint}",
                cli.reference.display(),
                cli.candidate.display()
            );
            return ExitCode::from(2);
        }
        Err(e) => {
            eprintln!("hs-nav-compare: {e}");
            return ExitCode::from(2);
        }
    };
    for w in &outcome.warnings {
        eprintln!("hs-nav-compare: warning: {w}");
    }
    if let Some(path) = &cli.json {
        let text = format!("{:#}\n", outcome.to_json(&cli.reference, &cli.candidate));
        if let Err(e) = std::fs::write(path, text) {
            eprintln!("hs-nav-compare: writing {}: {e}", path.display());
            return ExitCode::from(2);
        }
    }
    let c = &outcome.comparison;
    let (state, q) = c.worst_state();
    let names = format!(
        "{} ({}) vs {} ({})",
        cli.candidate.display(),
        implementation_name(outcome.candidate.implementation),
        cli.reference.display(),
        implementation_name(outcome.reference.implementation),
    );
    let verdict = if outcome.agree() { "AGREE" } else { "DIFFER" };
    println!(
        "{verdict}: {names}: {} records; largest normalized differences: state {:.3e}, \
         quaternion {:.3e}, covariance {:.3e} (limit {:e})",
        outcome.reference_records.max(outcome.candidate_records),
        state.normalized,
        q.normalized,
        c.covariance.normalized,
        cli.tolerance,
    );
    if let Some(first) = outcome.first_difference() {
        println!(
            "  first difference: {first} ({} of {} compared records differ)",
            c.differing_frames, c.frames
        );
    }
    if !cli.quiet {
        println!("  largest normalized difference per quantity (frame, tick):");
        for (i, w) in c.state.iter().enumerate() {
            println!(
                "    {:<6} {:.3e}  ({}, {})",
                STATE_NAMES[i], w.normalized, w.frame, w.tick
            );
        }
        let (ci, cj) = c.covariance.element;
        println!(
            "    {:<6} {:.3e}  ({}, {}) at P[{ci}][{cj}]",
            "P", c.covariance.normalized, c.covariance.frame, c.covariance.tick
        );
    }
    if outcome.agree() {
        ExitCode::SUCCESS
    } else {
        ExitCode::from(1)
    }
}
