//! `hs-sim`: hoverslam 6-DOF vehicle simulator and lockstep clock master.
//!
//! ```text
//! hs-sim --scenario sim/scenarios/hover.toml --seed 7 --standalone      # no fsw
//! hs-sim --scenario sim/scenarios/hover.toml --pacing afap               # with hs-fsw
//! hs-sim --pacing afap --record-sensors out/run.hssens                   # plus a sensor replay log
//! hs-sim --pacing afap --render-export out/render                       # plus the 3D render export
//! hs-sim --scenario sim/scenarios/precision_landing.toml \
//!        --faults sim/scenarios/faults/s05_receiver_offset.toml          # plus a fault table
//! ```
//!
//! Exit codes follow docs/icd.md section 6.6.

use std::fs::File;
use std::io::BufWriter;
use std::path::PathBuf;
use std::process::ExitCode;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::Duration;

use anyhow::{Context, Result};
use clap::{Parser, ValueEnum};
use hs_sensorlog::{config_hash, SensorLogHeader, SensorLogWriter};
use hs_sim::config::VehicleConfig;
use hs_sim::control::{BuiltinController, FlightComputer, ScriptedProfile};
use hs_sim::lockstep::{HandshakeError, LinkConfig, LockstepLink, Pacing, TruthSender};
use hs_sim::runner::{run, summarize, RunOptions, SensorSink, Summary};
use hs_sim::scenario::{Scenario, StandaloneController};

/// Exit code for usage and configuration errors.
const EXIT_USAGE: u8 = 2;

/// Wall-clock pacing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
enum PacingArg {
    /// Tick n is not simulated before wall start + n ms (live demos).
    Realtime,
    /// No sleeping (CI, Monte Carlo).
    Afap,
}

/// hoverslam 6-DOF vehicle simulator and lockstep clock master.
#[derive(Debug, Parser)]
#[command(name = "hs-sim", version, about, long_about = None)]
struct Cli {
    /// Scenario file.
    #[arg(long, default_value = "sim/scenarios/hover.toml")]
    scenario: PathBuf,
    /// RNG seed for sensor noise and wind (default: the scenario's seed).
    #[arg(long)]
    seed: Option<u64>,
    /// Fly without flight software, using the scenario's [standalone] controller.
    #[arg(long)]
    standalone: bool,
    /// Wall-clock pacing. Default: realtime with fsw (ICD), afap standalone.
    #[arg(long, value_enum)]
    pacing: Option<PacingArg>,
    /// Shorthand for --pacing realtime.
    #[arg(long, conflicts_with = "pacing")]
    realtime: bool,
    /// Vehicle parameters shared with flight software.
    #[arg(long, default_value = "config/vehicle.toml")]
    vehicle: PathBuf,
    /// Landing pads shared with flight software and the ground station.
    #[arg(long, default_value = "config/site.toml")]
    site: PathBuf,
    /// Navigation filter tuning: the scenario must stay within its GNSS
    /// latency bound and, on the pad, start at its initial yaw (docs/nav.md
    /// section 9.2).
    #[arg(long, default_value = "config/nav.toml")]
    nav: PathBuf,
    /// Write every SensorFrame sent to fsw to this sensor replay log
    /// (docs/nav.md section 10.1).
    #[arg(long, value_name = "PATH")]
    record_sensors: Option<PathBuf>,
    /// Also write render.csv and render_geometry.json to this directory: the
    /// forces, leg compressions and dispersed geometry a 3D render of the
    /// flight needs (media/blender). Read-only: truth.csv and summary.json
    /// are the same with or without it.
    #[arg(long, value_name = "DIR")]
    render_export: Option<PathBuf>,
    /// Append the `[[faults]]` of this file to the scenario's fault table
    /// (repeatable; docs/sim/models.md, "Sensor faults").
    #[arg(long, value_name = "PATH")]
    faults: Vec<PathBuf>,
    /// Re-seed the sensor noise only (`[sensors] noise_salt`; 0 changes
    /// nothing): dispersions and wind stay as the seed draws them.
    #[arg(long, value_name = "SALT")]
    sensor_noise_salt: Option<u64>,
    /// Override the scenario's simulated duration limit [s].
    #[arg(long)]
    duration_s: Option<f64>,
    /// Base UDP port; the other ports are fixed offsets from it, up to +180
    /// (docs/icd.md), so it must be at most 65355.
    #[arg(
        long,
        default_value_t = hs_sim::DEFAULT_PORT_BASE,
        value_parser = clap::value_parser!(u16).range(1..=i64::from(hs_sim::MAX_PORT_BASE))
    )]
    port_base: u16,
    /// Output directory for truth.csv and summary.json
    /// (default: out/sim/<scenario>-seed<seed>).
    #[arg(long)]
    out_dir: Option<PathBuf>,
    /// Do not send TruthState to the ground station.
    #[arg(long)]
    no_truth_udp: bool,
    /// Handshake timeout [s] (ICD: 10).
    #[arg(long, default_value_t = 10.0)]
    handshake_timeout_s: f64,
    /// SensorFrame retransmissions (20 ms apart) before fsw is declared dead
    /// (default: 5 in real time, 99 as fast as possible). The triplex runner
    /// sets 749 as fast as possible, about 15 s, so hs-sim never gives up
    /// before the voter's 5 s omission timeout decides (docs/fdir.md 5.4).
    #[arg(long, value_name = "N")]
    max_retransmits: Option<u32>,
    /// Print only errors.
    #[arg(long, short)]
    quiet: bool,
}

struct Setup {
    vehicle: VehicleConfig,
    vehicle_hash: u64,
    site_hash: u64,
    scenario_hash: u64,
    scenario: Scenario,
    seed: u64,
    pacing: Pacing,
    out_dir: PathBuf,
}

fn setup(cli: &Cli) -> Result<Setup> {
    let vehicle = VehicleConfig::load(&cli.vehicle)?;
    let vehicle_bytes = std::fs::read(&cli.vehicle)
        .with_context(|| format!("reading vehicle file {}", cli.vehicle.display()))?;
    // Checked as in fsw and ground; the mission lands on one of its pads.
    let site = hs_site::SiteConfig::load(&cli.site)?;
    let site_bytes = std::fs::read(&cli.site)
        .with_context(|| format!("reading site file {}", cli.site.display()))?;
    let mut scenario = Scenario::load(&cli.scenario)?
        .with_site(site)
        .with_context(|| format!("in scenario {}", cli.scenario.display()))?;
    let mut scenario_bytes = std::fs::read(&cli.scenario)
        .with_context(|| format!("reading scenario file {}", cli.scenario.display()))?;
    for path in &cli.faults {
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("reading fault table {}", path.display()))?;
        let table: hs_sim::faults::FaultTable =
            toml::from_str(&text).with_context(|| format!("in fault table {}", path.display()))?;
        scenario.faults.extend(table.faults);
        // The run's configuration includes the faults (sensor log header).
        scenario_bytes.extend_from_slice(b"\n");
        scenario_bytes.extend_from_slice(text.as_bytes());
    }
    if !cli.faults.is_empty() {
        scenario.validate().context("--faults")?;
    }
    scenario
        .check_vehicle(&vehicle)
        .with_context(|| format!("scenario {} vs the vehicle file", cli.scenario.display()))?;
    let nav = hs_navcfg::NavConfig::load(&cli.nav)?;
    check_scenario_against_nav(&scenario, &vehicle, &nav).with_context(|| {
        format!(
            "scenario {} vs nav file {}",
            cli.scenario.display(),
            cli.nav.display()
        )
    })?;
    if let Some(salt) = cli.sensor_noise_salt {
        scenario.sensors.noise_salt = salt;
    }
    if let Some(d) = cli.duration_s {
        scenario.scenario.duration_s = d;
        scenario.validate().context("--duration-s")?;
    }
    anyhow::ensure!(
        cli.handshake_timeout_s > 0.0 && cli.handshake_timeout_s.is_finite(),
        "--handshake-timeout-s must be > 0"
    );
    let seed = cli.seed.unwrap_or(scenario.scenario.seed);
    let pacing = match (cli.realtime, cli.pacing) {
        (true, _) | (false, Some(PacingArg::Realtime)) => Pacing::Realtime,
        (false, Some(PacingArg::Afap)) => Pacing::Afap,
        (false, None) if cli.standalone => Pacing::Afap,
        (false, None) => Pacing::Realtime,
    };
    let out_dir = cli
        .out_dir
        .clone()
        .unwrap_or_else(|| PathBuf::from(format!("out/sim/{}-seed{seed}", scenario.scenario.name)));
    Ok(Setup {
        vehicle,
        vehicle_hash: config_hash(&vehicle_bytes),
        site_hash: config_hash(&site_bytes),
        scenario_hash: config_hash(&scenario_bytes),
        scenario,
        seed,
        pacing,
        out_dir,
    })
}

/// The sim-side checks of docs/nav.md section 9.2: the navigation filter is
/// only built for GNSS fixes that fit in its fixed lag, and it takes its
/// heading from `alignment.initial_yaw_rad` (yaw is unobservable on the pad).
fn check_scenario_against_nav(
    scenario: &Scenario,
    vehicle: &VehicleConfig,
    nav: &hs_navcfg::NavConfig,
) -> Result<()> {
    let max_us = hs_navcfg::seconds_to_us(nav.fusion.max_gnss_latency_s);
    for unit in 0..hs_sim::config::SENSOR_UNITS {
        let latency = hs_sim::sensors::gnss_latency_s(vehicle, &scenario.sensors, unit);
        anyhow::ensure!(
            hs_navcfg::seconds_to_us(latency) <= max_us,
            "the GNSS latency of receiver {} ({latency} s, sensors.gnss.latency_s) exceeds the nav \
             filter's fusion.max_gnss_latency_s = {} s",
            ["A", "B", "C"][unit],
            nav.fusion.max_gnss_latency_s
        );
    }
    if scenario.initial.on_pad {
        let yaw = hs_sim::scenario::initial_yaw_rad(&scenario.initial);
        let want = nav.alignment.initial_yaw_rad;
        let d = (yaw - want + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU)
            - std::f64::consts::PI;
        anyhow::ensure!(
            d.abs() <= 1e-9,
            "the vehicle starts on the pad with yaw {yaw} rad but alignment.initial_yaw_rad is \
             {want} rad"
        );
    }
    Ok(())
}

fn print_summary(s: &Summary) {
    let td = s.touchdown.map_or_else(
        || "no touchdown".to_owned(),
        |t| {
            let line = format!(
                "touchdown {:.2} m/s down, {:.2} m/s lateral, tilt {:.2} deg, {:.2} m from pad {}",
                t.vertical_speed_mps,
                t.lateral_speed_mps,
                t.tilt_rad.to_degrees(),
                t.position_error_m,
                s.landing.target_pad_name
            );
            match s.touchdown_envelope {
                Some(e) if s.touchdown_count > 1 => format!(
                    "{line} (latest of {}; largest {:.2} m/s down, {:.2} m/s lateral, \
                     tilt {:.2} deg)",
                    s.touchdown_count,
                    e.vertical_speed_mps,
                    e.lateral_speed_mps,
                    e.tilt_rad.to_degrees()
                ),
                _ => line,
            }
        },
    );
    let h = &s.flight.hover_error_settled;
    let hover = if h.samples == 0 {
        "no hover".to_owned()
    } else {
        format!(
            "hover error mean {:+.3} m rms {:.3} m max {:.3} m",
            h.mean_m, h.rms_m, h.max_abs_m
        )
    };
    eprintln!(
        "hs-sim: {} ({}, {}) after {:.2} s simulated in {:.3} s wall ({:.0}x real time)\n\
         hs-sim: max altitude {:.2} m, {hover}, propellant used {:.1} kg\n\
         hs-sim: {td}\nhs-sim: {}",
        serde_json::to_string(&s.end).unwrap_or_default(),
        s.mode,
        s.controller,
        s.sim_time_s,
        s.wall_time_s,
        s.speed_factor,
        s.flight.max_altitude_m,
        s.propellant_used_kg,
        if s.pass.pass { "PASS" } else { "FAIL" }
    );
}

fn real_main(cli: &Cli) -> Result<u8, (u8, anyhow::Error)> {
    let su = setup(cli).map_err(|e| (EXIT_USAGE, e))?;
    std::fs::create_dir_all(&su.out_dir)
        .with_context(|| format!("creating {}", su.out_dir.display()))
        .map_err(|e| (1, e))?;
    let csv_path = su.out_dir.join("truth.csv");
    let summary_path = su.out_dir.join("summary.json");

    let stop = Arc::new(AtomicBool::new(false));
    {
        let stop = Arc::clone(&stop);
        // The handler replaces SIGINT handling for the whole process: every
        // Ctrl-C only sets the flag. The handshake polls it every hello
        // interval (100 ms), the run loop every fsw cycle; the run then ends
        // as OPERATOR (exit 0) after the bounded SimShutdown exchange.
        let _ = ctrlc::set_handler(move || stop.store(true, Ordering::Relaxed));
    }

    let mut truth_udp = if cli.no_truth_udp {
        None
    } else {
        Some(
            TruthSender::new(cli.port_base)
                .context("TruthState socket")
                .map_err(|e| (1, e))?,
        )
    };

    let mut link = None;
    let mut builtin;
    let mut script;
    let (fc, mode, loop_pacing): (&mut dyn FlightComputer, &str, Pacing) = if cli.standalone {
        match su.scenario.standalone.controller {
            StandaloneController::Builtin => {
                builtin = BuiltinController::new(&su.vehicle, &su.scenario.mission);
                (&mut builtin, "standalone-builtin", su.pacing)
            }
            StandaloneController::Script => {
                script = ScriptedProfile::new(&su.scenario.standalone.script);
                (&mut script, "standalone-script", su.pacing)
            }
        }
    } else {
        let mut cfg = LinkConfig::new(cli.port_base, su.pacing, su.seed);
        cfg.handshake_timeout = Duration::from_secs_f64(cli.handshake_timeout_s);
        if let Some(n) = cli.max_retransmits {
            cfg.max_retransmits = n;
        }
        cfg.stop = Some(Arc::clone(&stop));
        if !cli.quiet {
            eprintln!(
                "hs-sim: waiting for fsw on 127.0.0.1:{} (handshake timeout {:?})",
                cli.port_base, cfg.handshake_timeout
            );
        }
        match LockstepLink::connect(cfg) {
            Ok(l) => link = Some(l),
            Err(HandshakeError::Stopped) => {
                if !cli.quiet {
                    eprintln!("hs-sim: stopped by the operator before fsw answered the handshake");
                }
                return Ok(0);
            }
            Err(e) => {
                let code = match e {
                    HandshakeError::Stopped => 0,
                    HandshakeError::Timeout(_) => 3,
                    HandshakeError::Mismatch(_) => 5,
                    HandshakeError::Io(_) => 1,
                };
                return Err((code, anyhow::Error::new(e)));
            }
        }
        // The link paces frames itself.
        (
            link.as_mut().expect("just connected"),
            "lockstep",
            Pacing::Afap,
        )
    };

    let mut sensor_log = match &cli.record_sensors {
        None => None,
        Some(path) => {
            let header = SensorLogHeader {
                protocol_version: hs_msgs::PROTOCOL_VERSION,
                schema_hash: hs_msgs::SCHEMA_HASH,
                vehicle_hash: su.vehicle_hash,
                site_hash: su.site_hash,
                scenario_hash: su.scenario_hash,
                seed: su.seed,
                physics_rate_hz: hs_sim::PHYSICS_RATE_HZ,
                fsw_rate_divider: hs_sim::FSW_RATE_DIVIDER,
            };
            let file = File::create(path)
                .with_context(|| format!("creating {}", path.display()))
                .map_err(|e| (1, e))?;
            Some(
                SensorLogWriter::new(BufWriter::with_capacity(1 << 20, file), &header)
                    .with_context(|| format!("writing {}", path.display()))
                    .map_err(|e| (1, e))?,
            )
        }
    };

    let file = File::create(&csv_path)
        .with_context(|| format!("creating {}", csv_path.display()))
        .map_err(|e| (1, e))?;
    let mut csv = BufWriter::with_capacity(1 << 20, file);
    let mut render_csv = match &cli.render_export {
        None => None,
        Some(dir) => {
            std::fs::create_dir_all(dir)
                .with_context(|| format!("creating {}", dir.display()))
                .map_err(|e| (1, e))?;
            let path = dir.join("render.csv");
            let file = File::create(&path)
                .with_context(|| format!("creating {}", path.display()))
                .map_err(|e| (1, e))?;
            Some(BufWriter::with_capacity(1 << 20, file))
        }
    };
    let out = run(
        &su.vehicle,
        &su.scenario,
        fc,
        RunOptions {
            seed: su.seed,
            pacing: loop_pacing,
            truth_log: Some(&mut csv),
            truth_udp: truth_udp.as_mut(),
            stop: Some(&stop),
            sensor_log: sensor_log.as_mut().map(|w| w as &mut dyn SensorSink),
            render_log: render_csv.as_mut().map(|w| w as &mut dyn std::io::Write),
        },
    );
    drop(csv);
    drop(render_csv);
    if let Some(dir) = &cli.render_export {
        let geometry = hs_sim::render_export::Geometry::of(
            &out.sim,
            &su.scenario.contact,
            su.scenario.output.truth_log_hz,
        );
        let path = dir.join("render_geometry.json");
        let json = serde_json::to_string_pretty(&geometry).map_err(|e| (1, e.into()))?;
        std::fs::write(
            &path,
            format!(
                "{json}
"
            ),
        )
        .with_context(|| format!("writing {}", path.display()))
        .map_err(|e| (1, e))?;
    }
    if let (Some(w), Some(path)) = (sensor_log, &cli.record_sensors) {
        let records = w.records();
        w.finish()
            .with_context(|| format!("writing {}", path.display()))
            .map_err(|e| (1, e))?;
        if !cli.quiet {
            eprintln!("hs-sim: wrote {records} SensorFrames to {}", path.display());
        }
    }

    let (link_stats, fsw_report) = match link.as_mut() {
        Some(l) => {
            let report = l.shutdown(out.end.shutdown_reason(), out.sim.tick());
            if report.is_none() && !cli.quiet {
                eprintln!("hs-sim: fsw did not acknowledge SimShutdown");
            }
            (Some(l.stats), report)
        }
        None => (None, None),
    };
    let summary = summarize(
        &su.scenario,
        &out,
        su.seed,
        mode,
        su.pacing,
        link_stats,
        fsw_report,
    );
    let json = serde_json::to_string_pretty(&summary).map_err(|e| (1, e.into()))?;
    std::fs::write(&summary_path, format!("{json}\n"))
        .with_context(|| format!("writing {}", summary_path.display()))
        .map_err(|e| (1, e))?;
    if !cli.quiet {
        print_summary(&summary);
        eprintln!(
            "hs-sim: wrote {} and {}",
            csv_path.display(),
            summary_path.display()
        );
    }
    if let hs_sim::runner::EndReason::FswTimeout { .. }
    | hs_sim::runner::EndReason::HostStall { .. }
    | hs_sim::runner::EndReason::VehicleLost { .. }
    | hs_sim::runner::EndReason::SimError { .. } = &summary.end
    {
        eprintln!(
            "hs-sim: error: {}",
            serde_json::to_string(&summary.end).unwrap_or_default()
        );
    }
    Ok(u8::try_from(summary.exit_code).unwrap_or(1))
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    match real_main(&cli) {
        Ok(code) => ExitCode::from(code),
        Err((code, e)) => {
            eprintln!("hs-sim: error: {e:#}");
            ExitCode::from(code)
        }
    }
}
