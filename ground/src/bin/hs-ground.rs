//! `hs-ground`: hoverslam ground station.
//!
//! See `ground/README.md` for what each mode does.

use std::net::{IpAddr, Ipv4Addr, SocketAddr};
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::Arc;
use std::time::Duration;

use anyhow::{bail, Context};
use clap::{Parser, Subcommand};
use futures_util::{SinkExt, StreamExt};
use hs_ground::command::{parse_opcode, CommandRequest};
use hs_ground::fake::{self, FakeVehicle, Impairments};
use hs_ground::recording::{RecordReader, RecordWriter};
use hs_ground::replay::{self, Speed};
use hs_ground::station::{self, CoreConfig, StationHandle, StationMode};
use hs_ground::telemetry::Source;
use hs_ground::vehicle::VehicleConfig;
use hs_ground::{server, Ports};
use hs_msgs::CommandOpcode;
use tokio::net::UdpSocket;
use tokio_tungstenite::tungstenite::Message as WsMessage;

const LOCALHOST: IpAddr = IpAddr::V4(Ipv4Addr::LOCALHOST);

/// hoverslam ground station: telemetry, commanding, recording and dashboard.
#[derive(Debug, Parser)]
#[command(name = "hs-ground", version, about, long_about = None)]
struct Cli {
    /// Base port; the others are fixed offsets from it (docs/icd.md, section 2).
    #[arg(long, default_value_t = hs_ground::ports::DEFAULT_PORT_BASE, global = true)]
    port_base: u16,
    /// Vehicle file for the altitude definition and the fake vehicle
    /// (default: the config/vehicle.toml this binary was built with).
    #[arg(long, global = true)]
    vehicle_config: Option<PathBuf>,
    /// Site file with the landing pads (docs/icd.md, section 11)
    /// (default: config/site.toml in the working directory if it exists, so
    /// the map follows a site edit like fsw and hs-sim do; otherwise the copy
    /// this binary was built with).
    #[arg(long, global = true)]
    site_config: Option<PathBuf>,
    #[command(subcommand)]
    mode: Mode,
}

#[derive(Debug, Subcommand)]
enum Mode {
    /// Live telemetry, command uplink and dashboard server (records by default).
    Live {
        #[command(flatten)]
        rec: RecordArgs,
        #[command(flatten)]
        web: WebArgs,
    },
    /// Record telemetry headless (no dashboard, no uplink), for CI.
    Record {
        /// Output recording path (.hsrec).
        #[arg(long)]
        out: PathBuf,
        /// Stop after this many seconds (default: until Ctrl-C).
        #[arg(long)]
        duration: Option<f64>,
    },
    /// Replay a recording to the dashboard.
    Replay {
        /// Recording to replay (.hsrec).
        file: PathBuf,
        /// Speed: a factor of real time (1, 4x, 0.5) or "max".
        #[arg(long, default_value = "1", value_parser = Speed::parse)]
        speed: Speed,
        /// Exit when the replay ends instead of keeping the dashboard up.
        #[arg(long)]
        exit_at_end: bool,
        /// Seconds to serve the dashboard before the first record plays, so a
        /// browser (or a screen capture) can load it and see the replay from T+0.
        #[arg(long, value_name = "SECONDS")]
        start_delay: Option<f64>,
        #[command(flatten)]
        web: WebArgs,
    },
    /// Export a recording to CSV files (state, events, truth, uplink, plans,
    /// nav errors, sensor health, voter).
    ExportCsv {
        /// Recording (.hsrec).
        file: PathBuf,
        /// Output directory.
        #[arg(long)]
        out_dir: PathBuf,
    },
    /// Send a command through a running `hs-ground live` and wait for the outcome.
    ///
    /// Exit code: 0 acked, 3 nacked, 4 timed out, 2 refused before uplink.
    Cmd {
        /// NOOP, ARM, DISARM, LAUNCH, ABORT or LAND_AT.
        #[arg(value_parser = parse_opcode_arg)]
        opcode: CommandOpcode,
        /// LAUNCH: hover altitude in m (1..50).
        #[arg(long, default_value_t = 20.0)]
        target_altitude: f32,
        /// LAUNCH: hover duration in s (0..60).
        #[arg(long, default_value_t = 10.0)]
        hover_duration: f32,
        /// LAND_AT: id of the target pad in the site file (1..255).
        #[arg(long, default_value_t = 0)]
        pad: u8,
        /// Station host (the dashboard port comes from --port-base).
        #[arg(long, default_value = "127.0.0.1")]
        host: String,
    },
    /// Synthetic vehicle: ICD-valid telemetry for a scripted hover; answers commands.
    FakeVehicle {
        /// Fly the hover demo by itself (ARM at 1 s, LAUNCH 20 m / 10 s at 2 s,
        /// source SEQUENCE). Without it the vehicle waits for commands.
        #[arg(long)]
        script: bool,
        /// Probability of dropping each telemetry datagram.
        #[arg(long, default_value_t = 0.0)]
        loss: f64,
        /// Probability of swapping a telemetry datagram with the next one.
        #[arg(long, default_value_t = 0.0)]
        reorder: f64,
        /// Ignore the first N command datagrams (to see the ground retry).
        #[arg(long, default_value_t = 0)]
        drop_commands: u32,
        /// Execute but drop the answers to the first N uplinked commands (to see
        /// a retransmission re-acked).
        #[arg(long, default_value_t = 0)]
        drop_acks: u32,
        /// Seed for sensor noise and impairments.
        #[arg(long, default_value_t = 1)]
        seed: u64,
        /// Stop after this many seconds.
        #[arg(long)]
        duration: Option<f64>,
        /// Stage-2 synthetic data: TruthState to the truth port, a synthetic
        /// navigation filter (sigmas, biases, counters) and a LAND_AT divert
        /// to a pad of the site file with GuidancePlan at 2 Hz.
        #[arg(long)]
        stage2: bool,
        /// With --stage2: make the navigation filter diverge (NAV_INVALID)
        /// for 3 s at this MET, then recover with a GNSS reset.
        #[arg(long, requires = "stage2")]
        nav_invalid_at: Option<f64>,
        /// Stage-3 synthetic data: SensorHealth with measurement management
        /// on (calibration, legs, test statistics, bias estimates).
        #[arg(long)]
        stage3: bool,
        /// With --stage3: send the voter's VoterStatus (triplex).
        #[arg(long, requires = "stage3")]
        triplex: bool,
        /// With --stage3: receiver C steps off at this MET and is isolated
        /// (CROSS_COMPARE).
        #[arg(long, requires = "stage3")]
        sensor_fault_at: Option<f64>,
        /// With --triplex: channel B crashes at this MET and is isolated
        /// (EXITED).
        #[arg(long, requires = "triplex")]
        channel_fault_at: Option<f64>,
    },
}

#[derive(Debug, clap::Args)]
struct RecordArgs {
    /// Directory for the recording and command history of this session.
    #[arg(long, default_value = "runs")]
    record_dir: PathBuf,
    /// Do not record.
    #[arg(long)]
    no_record: bool,
}

#[derive(Debug, clap::Args)]
struct WebArgs {
    /// Built dashboard directory (default: ground/web/dist of this checkout).
    #[arg(long)]
    web_dir: Option<PathBuf>,
    /// Address the dashboard listens on.
    #[arg(long, default_value = "127.0.0.1")]
    http_host: IpAddr,
    /// Extra browser origin allowed to send commands, for example the Vite
    /// dev server `http://localhost:5173`. Repeatable. The dashboard served by
    /// hs-ground itself is always allowed.
    #[arg(long = "allow-origin")]
    allow_origins: Vec<String>,
    /// Extra host name the dashboard may be reached by (the Host header), for
    /// example a LAN name when --http-host is 0.0.0.0. Repeatable. Loopback
    /// names, the --http-host address and the --allow-origin hosts are always
    /// accepted; any other Host gets 403 (DNS rebinding).
    #[arg(long = "allow-host")]
    allow_hosts: Vec<String>,
}

fn parse_opcode_arg(s: &str) -> Result<CommandOpcode, String> {
    parse_opcode(s).ok_or_else(|| format!("unknown opcode {s:?}"))
}

fn secs(v: Option<f64>) -> anyhow::Result<Option<Duration>> {
    v.map(|s| Duration::try_from_secs_f64(s).context("invalid duration"))
        .transpose()
}

#[tokio::main]
async fn main() -> ExitCode {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env().unwrap_or_else(|_| "info".into()),
        )
        .with_target(false)
        .init();
    let cli = Cli::parse();
    match run(cli).await {
        Ok(code) => code,
        Err(e) => {
            eprintln!("hs-ground: {e:#}");
            ExitCode::FAILURE
        }
    }
}

/// `config/site.toml` of the working directory if present, warning when it
/// differs from the built-in copy; the built-in copy otherwise.
fn default_site() -> anyhow::Result<hs_site::SiteConfig> {
    let path = std::path::Path::new(DEFAULT_SITE_PATH);
    let builtin = hs_site::SiteConfig::baseline();
    if !path.exists() {
        tracing::info!("no {DEFAULT_SITE_PATH} here: using the built-in site file");
        return Ok(builtin);
    }
    let site = hs_site::SiteConfig::load(path)?;
    if site != builtin {
        tracing::warn!(
            "{DEFAULT_SITE_PATH} differs from the site file this hs-ground was built with; \
             using {DEFAULT_SITE_PATH} (pass --site-config to choose explicitly)"
        );
    }
    Ok(site)
}

/// Site file read by default, relative to the working directory.
const DEFAULT_SITE_PATH: &str = "config/site.toml";

async fn run(cli: Cli) -> anyhow::Result<ExitCode> {
    let Some(ports) = Ports::from_base(cli.port_base) else {
        bail!("--port-base {} too high", cli.port_base);
    };
    let vehicle = match &cli.vehicle_config {
        Some(p) => VehicleConfig::load(p)?,
        None => VehicleConfig::builtin(),
    };
    let site = match &cli.site_config {
        Some(p) => hs_site::SiteConfig::load(p)?,
        None => default_site()?,
    };
    let pads: Vec<String> = site
        .pads
        .iter()
        .map(|p| {
            format!(
                "{} {} at E {} N {} (zone {} m)",
                p.id, p.name, p.position_m[0], p.position_m[1], p.landing_zone_radius_m
            )
        })
        .collect();
    tracing::info!(
        "site {}: launch pad {}; pads {}",
        site.site.name,
        site.site.launch_pad_id,
        pads.join(", ")
    );
    match cli.mode {
        Mode::Live { rec, web } => live(ports, rec, web, vehicle, site).await,
        Mode::Record { out, duration } => record(ports, &out, secs(duration)?, vehicle).await,
        Mode::Replay {
            file,
            speed,
            exit_at_end,
            start_delay,
            web,
        } => {
            let timing = ReplayTiming {
                speed,
                exit_at_end,
                start_delay: secs(start_delay)?,
            };
            replay_mode(ports, &file, timing, web, vehicle, site).await
        }
        Mode::ExportCsv { file, out_dir } => {
            let mut reader = RecordReader::open(&file)?;
            if let Some(notice) = reader.schema_notice(&file) {
                eprintln!("warning: {notice}");
            }
            let records = reader.read_to_end()?;
            if reader.damage().is_damaged() {
                eprintln!("warning: {}: {}", file.display(), reader.damage());
            }
            let s = hs_ground::csv::export(&records, &out_dir, &vehicle)?;
            println!(
                "{}: {} states, {} events, {} truth, {} uplink, {} plans, {} nav errors, \
                 {} sensor health, {} voter, {} rejected, {} unknown enum values -> {}",
                file.display(),
                s.states,
                s.events,
                s.truths,
                s.uplinks,
                s.plans,
                s.nav_errors,
                s.sensor_health,
                s.voter,
                s.rejected,
                s.unknown_enum_values,
                out_dir.display()
            );
            Ok(ExitCode::SUCCESS)
        }
        Mode::Cmd {
            opcode,
            target_altitude,
            hover_duration,
            pad,
            host,
        } => {
            let mut req = if opcode == CommandOpcode::Launch {
                CommandRequest::launch(target_altitude, hover_duration)
            } else {
                CommandRequest::simple(opcode)
            };
            // Pass --pad for every opcode: the station refuses it where it does
            // not apply instead of the CLI dropping it silently.
            req.pad_id = pad;
            send_command(&host, ports.dashboard, req).await
        }
        Mode::FakeVehicle {
            script,
            loss,
            reorder,
            drop_commands,
            drop_acks,
            seed,
            duration,
            stage2,
            nav_invalid_at,
            stage3,
            triplex,
            sensor_fault_at,
            channel_fault_at,
        } => {
            let socket = UdpSocket::bind((LOCALHOST, ports.fsw_command))
                .await
                .with_context(|| format!("bind command port {}", ports.fsw_command))?;
            let dest = SocketAddr::new(LOCALHOST, ports.telemetry);
            let script = if script {
                fake::hover_demo_script()
            } else {
                Vec::new()
            };
            tracing::info!(
                "fake vehicle: commands on :{}, telemetry to {dest}",
                ports.fsw_command
            );
            let imp = Impairments {
                loss,
                reorder,
                drop_commands,
                drop_acks,
                seed,
            };
            let mut v = FakeVehicle::with_vehicle(seed, script, vehicle);
            let mut truth_dest = None;
            if stage2 {
                v = v.with_stage2(fake::Stage2Config {
                    pads: site.pads.iter().map(|p| (p.id, p.position_m)).collect(),
                    nav_invalid_at_s: nav_invalid_at,
                });
                truth_dest = Some(SocketAddr::new(LOCALHOST, ports.truth));
                tracing::info!("fake vehicle: stage 2, truth to :{}", ports.truth);
            }
            if stage3 {
                v = v.with_stage3(fake::Stage3Config {
                    triplex,
                    sensor_fault_at_s: sensor_fault_at,
                    channel_fault_at_s: channel_fault_at,
                });
                tracing::info!(
                    "fake vehicle: stage 3 (SensorHealth{})",
                    if triplex { ", VoterStatus" } else { "" }
                );
            }
            tokio::select! {
                r = fake::run_with_truth(socket, dest, truth_dest, v, imp, secs(duration)?) => r?,
                _ = tokio::signal::ctrl_c() => {}
            }
            Ok(ExitCode::SUCCESS)
        }
    }
}

async fn bind_udp(port: u16, what: &str) -> anyhow::Result<Arc<UdpSocket>> {
    Ok(Arc::new(
        UdpSocket::bind((LOCALHOST, port))
            .await
            .with_context(|| format!("bind {what} port {port}"))?,
    ))
}

async fn start_server(handle: StationHandle, web: &WebArgs, port: u16) -> anyhow::Result<()> {
    let web_dir = web.web_dir.clone().unwrap_or_else(server::default_web_dir);
    if !web_dir.join("index.html").is_file() {
        tracing::warn!(
            "dashboard not built at {}; serving the API only",
            web_dir.display()
        );
    }
    let addr = SocketAddr::new(web.http_host, port);
    let listener = server::bind(addr)
        .await
        .with_context(|| format!("bind dashboard {addr}"))?;
    let access = server::Access::new(Some(web.http_host), &web.allow_origins, &web.allow_hosts);
    let app = server::router(handle, Some(&web_dir), access);
    tracing::info!("dashboard: http://{addr}/");
    tokio::spawn(async move {
        if let Err(e) = server::serve(listener, app).await {
            tracing::error!("dashboard server stopped: {e}");
        }
    });
    Ok(())
}

async fn live(
    ports: Ports,
    rec: RecordArgs,
    web: WebArgs,
    vehicle: VehicleConfig,
    site: hs_site::SiteConfig,
) -> anyhow::Result<ExitCode> {
    let telemetry = bind_udp(ports.telemetry, "telemetry").await?;
    let truth = bind_udp(ports.truth, "truth").await?;
    let uplink = Arc::new(UdpSocket::bind((LOCALHOST, 0)).await?);
    let fsw = SocketAddr::new(LOCALHOST, ports.fsw_command);

    let mut cfg = CoreConfig::new(StationMode::Live);
    cfg.vehicle = vehicle;
    cfg.site = site;
    cfg.uplink = Some((uplink, fsw));
    if !rec.no_record {
        std::fs::create_dir_all(&rec.record_dir)
            .with_context(|| format!("create {}", rec.record_dir.display()))?;
        let (rec_path, hist_path) = station::session_paths(&rec.record_dir);
        cfg.recorder = Some(RecordWriter::create(&rec_path)?);
        cfg.history = Some(std::io::BufWriter::new(std::fs::File::create(&hist_path)?));
        cfg.recording_label = Some(rec_path.display().to_string());
        tracing::info!(
            "recording to {}, command history {}",
            rec_path.display(),
            hist_path.display()
        );
    }
    let (handle, core) = station::spawn_core(cfg);
    station::spawn_receiver(telemetry, Source::Telemetry, handle.clone());
    station::spawn_receiver(truth, Source::Truth, handle.clone());
    let ticker = station::spawn_ticker(handle.clone());
    start_server(handle.clone(), &web, ports.dashboard).await?;
    tracing::info!(
        "live: telemetry :{}, truth :{}, commands to {fsw}",
        ports.telemetry,
        ports.truth
    );
    tokio::signal::ctrl_c().await?;
    tracing::info!("shutting down");
    shutdown(handle, ticker, core).await;
    Ok(ExitCode::SUCCESS)
}

/// Stops input producers and lets the core flush its files.
async fn shutdown(
    handle: StationHandle,
    ticker: tokio::task::JoinHandle<()>,
    core: tokio::task::JoinHandle<()>,
) {
    ticker.abort();
    // Receivers and the server still hold input senders, so the channel does
    // not close by itself: ask the core to finalize its files and stop.
    handle.shutdown().await;
    if let Err(e) = core.await {
        tracing::error!("station core failed: {e}");
    }
}

async fn record(
    ports: Ports,
    out: &Path,
    duration: Option<Duration>,
    vehicle: VehicleConfig,
) -> anyhow::Result<ExitCode> {
    let telemetry = bind_udp(ports.telemetry, "telemetry").await?;
    let truth = bind_udp(ports.truth, "truth").await?;
    let mut cfg = CoreConfig::new(StationMode::Monitor);
    cfg.vehicle = vehicle;
    cfg.recorder = Some(RecordWriter::create(out)?);
    let (handle, core) = station::spawn_core(cfg);
    let r1 = station::spawn_receiver(telemetry, Source::Telemetry, handle.clone());
    let r2 = station::spawn_receiver(truth, Source::Truth, handle.clone());
    let ticker = station::spawn_ticker(handle.clone());
    tracing::info!(
        "recording telemetry :{} and truth :{} to {}",
        ports.telemetry,
        ports.truth,
        out.display()
    );
    let wait = async {
        match duration {
            Some(d) => tokio::time::sleep(d).await,
            None => std::future::pending().await,
        }
    };
    tokio::select! {
        () = wait => {}
        r = tokio::signal::ctrl_c() => r?,
    }
    r1.abort();
    r2.abort();
    let _ = r1.await;
    let _ = r2.await;
    shutdown(handle, ticker, core).await;
    Ok(ExitCode::SUCCESS)
}

/// When and how fast `hs-ground replay` plays its recording.
#[derive(Debug, Clone, Copy)]
struct ReplayTiming {
    speed: Speed,
    exit_at_end: bool,
    start_delay: Option<Duration>,
}

async fn replay_mode(
    ports: Ports,
    file: &Path,
    timing: ReplayTiming,
    web: WebArgs,
    vehicle: VehicleConfig,
    site: hs_site::SiteConfig,
) -> anyhow::Result<ExitCode> {
    let ReplayTiming {
        speed,
        exit_at_end,
        start_delay,
    } = timing;
    let mut reader =
        RecordReader::open(file).with_context(|| format!("open {}", file.display()))?;
    if let Some(notice) = reader.schema_notice(file) {
        tracing::warn!("{notice}");
    }
    let records = reader.read_to_end()?;
    if reader.damage().is_damaged() {
        tracing::warn!("{}: {}", file.display(), reader.damage());
    }
    let span = records
        .last()
        .zip(records.first())
        .map_or(0.0, |(l, f)| l.rx.saturating_sub(f.rx).as_secs_f64());
    tracing::info!(
        "replaying {} records ({span:.1} s) from {} at {speed:?}",
        records.len(),
        file.display()
    );
    let mut cfg = CoreConfig::new(StationMode::Replay);
    cfg.vehicle = vehicle;
    cfg.site = site;
    cfg.recording_label = Some(file.display().to_string());
    let (handle, core) = station::spawn_core(cfg);
    start_server(handle.clone(), &web, ports.dashboard).await?;
    if let Some(delay) = start_delay {
        tracing::info!("replay starts in {:.1} s", delay.as_secs_f64());
        tokio::select! {
            () = tokio::time::sleep(delay) => {}
            r = tokio::signal::ctrl_c() => {
                r?;
                handle.shutdown().await;
                let _ = core.await;
                return Ok(ExitCode::SUCCESS);
            }
        }
    }
    tokio::select! {
        r = replay::run(records, speed, handle.clone()) => {
            r.map_err(|_| anyhow::anyhow!("station core stopped"))?;
            tracing::info!("replay finished");
            if !exit_at_end {
                tracing::info!("dashboard stays up; Ctrl-C to exit");
                tokio::signal::ctrl_c().await?;
            }
        }
        r = tokio::signal::ctrl_c() => r?,
    }
    handle.shutdown().await;
    let _ = core.await;
    Ok(ExitCode::SUCCESS)
}

async fn send_command(host: &str, port: u16, req: CommandRequest) -> anyhow::Result<ExitCode> {
    if let Err(e) = req.validate() {
        eprintln!("refused: {e}");
        return Ok(ExitCode::from(2));
    }
    let url = format!("ws://{host}:{port}/ws");
    let (mut ws, _) = tokio_tungstenite::connect_async(&url)
        .await
        .with_context(|| format!("connect to {url}; is `hs-ground live` running?"))?;
    let msg = serde_json::json!({
        "type": "command",
        "opcode": req.opcode.name(),
        "target_altitude_m": req.target_altitude_m,
        "hover_duration_s": req.hover_duration_s,
        "pad_id": req.pad_id,
    });
    ws.send(WsMessage::text(msg.to_string())).await?;
    let mut cmd_seq: Option<u64> = None;
    let deadline = tokio::time::sleep(Duration::from_secs(10));
    tokio::pin!(deadline);
    loop {
        let frame = tokio::select! {
            f = ws.next() => f,
            () = &mut deadline => bail!("no final outcome within 10 s"),
        };
        let Some(frame) = frame else {
            bail!("station closed the connection");
        };
        let WsMessage::Text(text) = frame? else {
            continue;
        };
        let Ok(v) = serde_json::from_str::<serde_json::Value>(text.as_str()) else {
            continue;
        };
        match v["type"].as_str() {
            Some("command_error") => {
                eprintln!("refused: {}", v["message"].as_str().unwrap_or("?"));
                return Ok(ExitCode::from(2));
            }
            Some("command_sent") => {
                cmd_seq = v["cmd_seq"].as_u64();
                println!("sent {} as cmd_seq {}", req.opcode, v["cmd_seq"]);
            }
            Some("command") if cmd_seq.is_some() && v["cmd_seq"].as_u64() == cmd_seq => {
                let status = v["status"].as_str().unwrap_or("");
                let tx = &v["transmissions"];
                match status {
                    "ACKED" => {
                        println!(
                            "ACK {} #{} after {:.1} ms ({tx} transmission(s))",
                            req.opcode,
                            v["cmd_seq"],
                            v["latency_ms"].as_f64().unwrap_or(f64::NAN)
                        );
                        return Ok(ExitCode::SUCCESS);
                    }
                    "NACKED" => {
                        let detail = v["nack_detail"]
                            .as_str()
                            .map(|d| format!(" ({d})"))
                            .unwrap_or_default();
                        println!(
                            "NACK {} #{}: {}{detail}",
                            req.opcode,
                            v["cmd_seq"],
                            v["nack_reason"].as_str().unwrap_or("?")
                        );
                        return Ok(ExitCode::from(3));
                    }
                    "TIMED_OUT" => {
                        println!(
                            "TIMEOUT {} #{} after {tx} transmissions",
                            req.opcode, v["cmd_seq"]
                        );
                        return Ok(ExitCode::from(4));
                    }
                    "SUPERSEDED" | "UNKNOWN" => {
                        println!(
                            "{status} {} #{}: outcome unknown, check the flight mode",
                            req.opcode, v["cmd_seq"]
                        );
                        return Ok(ExitCode::from(5));
                    }
                    _ => {}
                }
            }
            _ => {}
        }
    }
}
