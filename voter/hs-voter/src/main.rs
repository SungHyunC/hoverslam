//! `hs-voter`: the triplex voter (docs/fdir.md section 5).
//!
//! ```text
//! hs-voter --port-base 38000 --fsw build/hs-fsw -- --sequence config/sequences/precision_landing.toml
//! ```
//!
//! hs-voter takes hs-fsw's place towards hs-sim (it binds `base + 0` and
//! sends to `base + 1`) and towards the ground (it binds `base + 101` and
//! sends to `base + 100`). It starts three replicas, `hs-fsw --replica k`
//! with the arguments after `--`, owns their PIDs and reaps them. The vote,
//! deadline and isolation logic is `hs-voter-core`; this shell moves the
//! datagrams, runs the processes, keeps the replay recording and applies the
//! test-only link faults of section 6.3.
//!
//! Exit codes (docs/icd.md section 6.6): 0 the run ended with `SimShutdown`,
//! 1 internal error, 2 usage or configuration, 3 no `SimHello`, 4 hs-sim
//! went silent, 7 host stall (as fast as possible, a replica silent for the
//! omission timeout with no injected hang).

mod config;
mod faults;
mod recording;

use std::fs::File;
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, UdpSocket};
use std::path::PathBuf;
use std::process::{Child, Command, ExitCode, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::sync::Arc;
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use anyhow::{bail, Context, Result};
use clap::Parser;
use hs_msgs::{
    ChannelFault, ChannelState, CommandOpcode, CommandSource, EventKind, InjectKind, InjectRegion,
    Message, PacketMeta, ReplicaInjectFault, TelemetryEvent, VoteResult, MAX_DATAGRAM_SIZE,
};
use hs_voter_core::{Io, Outcome, Record, Voter, CHANNELS};

use crate::config::VoterConfig;
use crate::faults::{LinkFaults, Verdict};
use crate::recording::Recording;

/// Port offsets (docs/icd.md section 2; docs/fdir.md section 5.1).
mod port {
    /// The voter's lockstep port, in fsw's place.
    pub const LOCKSTEP: u16 = 0;
    /// hs-sim's lockstep port.
    pub const SIM: u16 = 1;
    /// The ground's downlink port.
    pub const GROUND: u16 = 100;
    /// The uplink port, in fsw's place.
    pub const UPLINK: u16 = 101;
    /// Replica `k`'s block: `base + 120 + 10 k`.
    pub const fn replica(k: usize) -> u16 {
        120 + 10 * k as u16
    }
    /// In a replica's block: frames, stamps and controls to the replica.
    pub const TO_REPLICA: u16 = 0;
    /// In a replica's block: the replica's answers to the voter.
    pub const ANSWERS: u16 = 1;
    /// In a replica's block: the replica's downlink to the voter.
    pub const DOWNLINK: u16 = 2;
    /// In a replica's block: the test port (`--test-port`).
    pub const TEST: u16 = 3;
}

const EXIT_OK: u8 = 0;
const EXIT_INTERNAL: u8 = 1;
const EXIT_USAGE: u8 = 2;
const EXIT_HANDSHAKE: u8 = 3;
const EXIT_SIM_SILENT: u8 = 4;
const EXIT_HOST_STALL: u8 = 7;

const CHANNEL_NAMES: [&str; CHANNELS] = ["A", "B", "C"];

/// The triplex voter: runs three hs-fsw replicas and votes their commands.
#[derive(Debug, Parser)]
#[command(name = "hs-voter", version, about, long_about = None)]
struct Cli {
    /// Base UDP port (the same as hs-sim's and hs-ground's).
    #[arg(long, default_value_t = 47100)]
    port_base: u16,
    /// The hs-fsw executable the replicas run.
    #[arg(long, default_value = "hs-fsw")]
    fsw: PathBuf,
    /// Voter timing (strict TOML).
    #[arg(long, default_value = "voter/config/voter.toml")]
    config: PathBuf,
    /// Directory for replica-A.log, replica-B.log, replica-C.log (default: inherit the output).
    #[arg(long)]
    log_dir: Option<PathBuf>,
    /// Write the run summary as JSON here.
    #[arg(long)]
    summary: Option<PathBuf>,
    /// Wait this long for SimHello [s].
    #[arg(long, default_value_t = 30.0)]
    handshake_timeout_s: f64,
    /// Channels (A, B, C) carrying an injected hang: an as-fast-as-possible
    /// omission on them is isolated instead of a host stall.
    #[arg(long, value_delimiter = ',')]
    injected_hang: Vec<String>,
    /// Test only: a fault the replica injects into itself
    /// (`channel:crash:tick`, `channel:hang:tick`,
    /// `channel:bitflip:tick:region:word:bit` with region nav_state,
    /// nav_covariance, backup_estimator, controller or guidance). Starts the
    /// replicas with `--test-port`.
    #[arg(long)]
    inject: Vec<String>,
    /// Test only: corrupt one datagram (`channel:tick:down` the frame of that
    /// tick to the replica, `channel:tick:up` the replica's command of that tick).
    #[arg(long)]
    corrupt_link: Vec<String>,
    /// Test only: drop one datagram to a replica (`channel:tick:frame`,
    /// `channel:tick:stamp` the first ground-command stamp applying at or
    /// after tick, `channel:tick:control` the first control at or after tick).
    #[arg(long)]
    drop_link: Vec<String>,
    /// Test only: a ground command (`tick:OPCODE` or `tick:LAND_AT:pad`) taken as if it
    /// arrived on the uplink once hs-sim has sent a frame at or after tick.
    #[arg(long)]
    uplink: Vec<String>,
    /// Test only: stop every replica (SIGSTOP) once hs-sim has sent a frame at or after
    /// tick, and resume them (SIGCONT) ms later (`tick:ms`, X7).
    #[arg(long)]
    stop_replicas: Option<String>,
    /// Print only the summary.
    #[arg(long, short)]
    quiet: bool,
    /// Arguments for every replica (after `--`).
    #[arg(last = true)]
    fsw_args: Vec<String>,
}

/// Where a datagram came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Source {
    Sim,
    Ground,
    Answers(usize),
    Downlink(usize),
}

#[derive(Debug)]
struct Datagram {
    source: Source,
    bytes: Vec<u8>,
}

fn local(base: u16, offset: u16) -> Result<SocketAddr> {
    let p = base
        .checked_add(offset)
        .with_context(|| format!("port base {base} + {offset} is out of range"))?;
    Ok(SocketAddr::V4(SocketAddrV4::new(Ipv4Addr::LOCALHOST, p)))
}

fn bind(base: u16, offset: u16) -> Result<UdpSocket> {
    let addr = local(base, offset)?;
    let s = UdpSocket::bind(addr).with_context(|| format!("binding {addr}"))?;
    s.set_read_timeout(Some(Duration::from_millis(100)))?;
    Ok(s)
}

fn spawn_receiver(
    socket: UdpSocket,
    source: Source,
    tx: Sender<Datagram>,
    stop: Arc<AtomicBool>,
) -> JoinHandle<()> {
    std::thread::spawn(move || {
        let mut buf = [0u8; MAX_DATAGRAM_SIZE + 1];
        while !stop.load(Ordering::Relaxed) {
            match socket.recv_from(&mut buf) {
                Ok((n, _)) => {
                    if tx
                        .send(Datagram {
                            source,
                            bytes: buf[..n].to_vec(),
                        })
                        .is_err()
                    {
                        return;
                    }
                }
                Err(e)
                    if matches!(
                        e.kind(),
                        std::io::ErrorKind::WouldBlock
                            | std::io::ErrorKind::TimedOut
                            | std::io::ErrorKind::ConnectionRefused
                            | std::io::ErrorKind::ConnectionReset
                            | std::io::ErrorKind::Interrupted
                    ) => {}
                Err(_) => return,
            }
        }
    })
}

fn parse_channel(s: &str) -> Result<usize> {
    match s.to_ascii_uppercase().as_str() {
        "A" | "0" => Ok(0),
        "B" | "1" => Ok(1),
        "C" | "2" => Ok(2),
        _ => bail!("unknown channel '{s}' (A, B or C)"),
    }
}

fn parse_inject(s: &str, seq: u32) -> Result<(usize, ReplicaInjectFault)> {
    let parts: Vec<&str> = s.split(':').collect();
    let usage = || {
        format!("--inject '{s}': channel:crash:tick, channel:hang:tick or channel:bitflip:tick:region:word:bit")
    };
    if parts.len() < 3 {
        bail!(usage());
    }
    let channel = parse_channel(parts[0])?;
    let apply_tick: u64 = parts[2].parse().with_context(usage)?;
    let mut f = ReplicaInjectFault {
        inject_seq: seq,
        apply_tick,
        ..Default::default()
    };
    match (parts[1], parts.len()) {
        ("crash", 3) => f.kind = InjectKind::Crash,
        ("hang", 3) => f.kind = InjectKind::Hang,
        ("bitflip", 6) => {
            f.kind = InjectKind::BitFlip;
            f.region = match parts[3] {
                "nav_state" => InjectRegion::NavState,
                "nav_covariance" => InjectRegion::NavCovariance,
                "backup_estimator" => InjectRegion::BackupEstimator,
                "controller" => InjectRegion::Controller,
                "guidance" => InjectRegion::Guidance,
                _ => bail!(usage()),
            };
            f.word_index = parts[4].parse().with_context(usage)?;
            f.bit = parts[5].parse().with_context(usage)?;
            if f.bit > 63 {
                bail!(usage());
            }
        }
        _ => bail!(usage()),
    }
    Ok((channel, f))
}

/// The core's outputs, over sockets and processes.
struct Shell {
    socket: UdpSocket,
    sim: SocketAddr,
    ground: SocketAddr,
    replicas: [SocketAddr; CHANNELS],
    children: [Option<Child>; CHANNELS],
    exit_status: [Option<String>; CHANNELS],
    recording: Recording,
    faults: LinkFaults,
    send_errors: u64,
    downlink: [DownlinkStream; CHANNELS],
    /// CMD_ACK and CMD_NACK events for uplinked commands relayed to the ground.
    ground_answers: u64,
}

/// One replica's downlink as received: datagrams and an FNV-1a 64 over each datagram's length
/// (u16 little-endian) and bytes. Equal on healthy replicas (docs/fdir.md section 5.3, FDIR-15).
#[derive(Clone, Copy)]
struct DownlinkStream {
    datagrams: u64,
    digest: u64,
}

impl Default for DownlinkStream {
    fn default() -> Self {
        Self {
            datagrams: 0,
            digest: 0xCBF2_9CE4_8422_2325,
        }
    }
}

impl DownlinkStream {
    fn add(&mut self, bytes: &[u8]) {
        let len = u16::try_from(bytes.len()).unwrap_or(u16::MAX).to_le_bytes();
        for b in len.iter().chain(bytes) {
            self.digest = (self.digest ^ u64::from(*b)).wrapping_mul(0x0100_0000_01B3);
        }
        self.datagrams += 1;
    }
}

impl Io for Shell {
    fn to_sim(&mut self, bytes: &[u8]) {
        if self.socket.send_to(bytes, self.sim).is_err() {
            self.send_errors += 1;
        }
    }
    fn to_ground(&mut self, bytes: &[u8]) {
        if let Ok((e, _)) = TelemetryEvent::decode(bytes) {
            let answer = matches!(e.kind.known(), Some(EventKind::CmdAck | EventKind::CmdNack));
            if answer && e.cmd_source.known() == Some(CommandSource::Uplink) {
                self.ground_answers += 1;
            }
        }
        if self.socket.send_to(bytes, self.ground).is_err() {
            self.send_errors += 1;
        }
    }
    fn to_replica(&mut self, channel: usize, bytes: &[u8]) {
        let mut buf = [0u8; MAX_DATAGRAM_SIZE];
        let out = match self.faults.down(channel, bytes) {
            Verdict::Pass => bytes,
            Verdict::Drop => return,
            Verdict::Corrupt(byte) => {
                buf[..bytes.len()].copy_from_slice(bytes);
                buf[byte] ^= 0x10;
                &buf[..bytes.len()]
            }
        };
        if self.socket.send_to(out, self.replicas[channel]).is_err() {
            self.send_errors += 1;
        }
    }
    fn kill(&mut self, channel: usize) {
        if let Some(c) = self.children[channel].as_mut() {
            // The process may be gone already (EXITED); that is fine.
            let _ = c.kill();
        }
    }
    fn record(&mut self, what: Record, bytes: &[u8]) {
        self.recording.append(what, bytes);
    }
}

impl Shell {
    /// Reaps exited replicas: the channels `waitpid` saw end.
    fn reap(&mut self) -> Vec<usize> {
        let mut gone = Vec::new();
        for k in 0..CHANNELS {
            let Some(c) = self.children[k].as_mut() else {
                continue;
            };
            if let Ok(Some(status)) = c.try_wait() {
                self.exit_status[k] = Some(
                    status
                        .code()
                        .map_or_else(|| "signal".to_string(), |c| c.to_string()),
                );
                self.children[k] = None;
                gone.push(k);
            }
        }
        gone
    }

    fn kill_all(&mut self) {
        for k in 0..CHANNELS {
            if let Some(mut c) = self.children[k].take() {
                let _ = c.kill();
                if let Ok(status) = c.wait() {
                    self.exit_status[k].get_or_insert(
                        status
                            .code()
                            .map_or_else(|| "signal".to_string(), |c| c.to_string()),
                    );
                }
            }
        }
    }
}

fn spawn_replicas(cli: &Cli, test_port: bool) -> Result<[Option<Child>; CHANNELS]> {
    let mut children: [Option<Child>; CHANNELS] = [None, None, None];
    for k in 0..CHANNELS {
        let mut cmd = Command::new(&cli.fsw);
        cmd.arg("--replica")
            .arg(k.to_string())
            .arg("--port-base")
            .arg(cli.port_base.to_string())
            // The replica dies with this process (docs/fdir.md 5.1).
            .arg("--voter-pid")
            .arg(std::process::id().to_string());
        if test_port {
            cmd.arg("--test-port");
        }
        cmd.args(&cli.fsw_args).stdin(Stdio::null());
        if let Some(dir) = &cli.log_dir {
            let path = dir.join(format!("replica-{}.log", CHANNEL_NAMES[k]));
            let f = File::create(&path).with_context(|| format!("creating {}", path.display()))?;
            cmd.stdout(f.try_clone()?).stderr(f);
        }
        match cmd.spawn() {
            Ok(child) => children[k] = Some(child),
            Err(e) => {
                // Do not leave the replicas already started running without a voter.
                for mut c in children.iter_mut().filter_map(Option::take) {
                    let _ = c.kill();
                    let _ = c.wait();
                }
                return Err(e).with_context(|| {
                    format!(
                        "starting replica {} ({})",
                        CHANNEL_NAMES[k],
                        cli.fsw.display()
                    )
                });
            }
        }
    }
    Ok(children)
}

fn main() -> ExitCode {
    let cli = Cli::parse();
    match run(&cli) {
        Ok(code) => ExitCode::from(code),
        Err(e) => {
            eprintln!("hs-voter: {e:#}");
            ExitCode::from(if e.downcast_ref::<UsageError>().is_some() {
                EXIT_USAGE
            } else {
                EXIT_INTERNAL
            })
        }
    }
}

#[derive(Debug)]
struct UsageError(String);

impl std::fmt::Display for UsageError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for UsageError {}

fn usage<T>(r: Result<T>) -> Result<T> {
    r.map_err(|e| anyhow::Error::new(UsageError(format!("{e:#}"))))
}

fn run(cli: &Cli) -> Result<u8> {
    let cfg = usage(VoterConfig::load(&cli.config))?;
    let mut core_cfg = cfg.core();
    for h in &cli.injected_hang {
        core_cfg.injected_hang_mask |= 1 << usage(parse_channel(h))?;
    }
    let mut injects = Vec::new();
    for (i, s) in cli.inject.iter().enumerate() {
        injects.push(usage(parse_inject(
            s,
            u32::try_from(i + 1).unwrap_or(u32::MAX),
        ))?);
    }
    let faults = usage(LinkFaults::parse(&cli.corrupt_link, &cli.drop_link))?;
    let mut uplinks: Vec<(u64, hs_msgs::Command)> =
        usage(cli.uplink.iter().map(|s| parse_uplink(s)).collect())?;
    uplinks.sort_by_key(|(t, _)| *t);
    for (seq, (_, cmd)) in (1..).zip(uplinks.iter_mut()) {
        cmd.cmd_seq = seq;
    }
    let mut hooks = Hooks {
        injects,
        uplinks,
        next_uplink: 0,
        stop: usage(cli.stop_replicas.as_deref().map(parse_stop).transpose())?,
        stopped_at: None,
        resumed: false,
    };
    let base = cli.port_base;
    if base
        .checked_add(port::replica(CHANNELS - 1) + port::TEST)
        .is_none()
    {
        return usage(Err(anyhow::anyhow!(
            "--port-base {base} leaves no room for the replica ports"
        )));
    }

    let stop = Arc::new(AtomicBool::new(false));
    let (tx, rx) = mpsc::channel::<Datagram>();
    let lockstep = bind(base, port::LOCKSTEP)?;
    let send = lockstep.try_clone()?;
    let mut threads = vec![
        spawn_receiver(lockstep, Source::Sim, tx.clone(), Arc::clone(&stop)),
        spawn_receiver(
            bind(base, port::UPLINK)?,
            Source::Ground,
            tx.clone(),
            Arc::clone(&stop),
        ),
    ];
    for k in 0..CHANNELS {
        let b = port::replica(k);
        threads.push(spawn_receiver(
            bind(base, b + port::ANSWERS)?,
            Source::Answers(k),
            tx.clone(),
            Arc::clone(&stop),
        ));
        threads.push(spawn_receiver(
            bind(base, b + port::DOWNLINK)?,
            Source::Downlink(k),
            tx.clone(),
            Arc::clone(&stop),
        ));
    }
    drop(tx);

    let mut shell = Shell {
        socket: send,
        sim: local(base, port::SIM)?,
        ground: local(base, port::GROUND)?,
        replicas: [
            local(base, port::replica(0) + port::TO_REPLICA)?,
            local(base, port::replica(1) + port::TO_REPLICA)?,
            local(base, port::replica(2) + port::TO_REPLICA)?,
        ],
        children: spawn_replicas(cli, !hooks.injects.is_empty())?,
        exit_status: [None, None, None],
        recording: Recording::with_capacity(cfg.recording_bytes()),
        faults,
        send_errors: 0,
        downlink: [DownlinkStream::default(); CHANNELS],
        ground_answers: 0,
    };
    if !cli.quiet {
        eprintln!(
            "hs-voter: replicas A, B, C started; waiting for SimHello on 127.0.0.1:{base} (pacing from SimHello)"
        );
    }
    let mut voter = Box::new(Voter::new(core_cfg));
    let code = event_loop(cli, &rx, &mut voter, &mut shell, &mut hooks);
    stop.store(true, Ordering::Relaxed);
    shell.kill_all();
    for t in threads {
        let _ = t.join();
    }
    let code = code?;
    print_summary(cli, &voter, &shell, code)?;
    Ok(code)
}

/// The test-only hooks that act during the flight.
#[derive(Debug)]
struct Hooks {
    injects: Vec<(usize, ReplicaInjectFault)>,
    /// Ground commands and the frame tick after which each is taken.
    uplinks: Vec<(u64, hs_msgs::Command)>,
    next_uplink: usize,
    /// X7: the frame tick and how long the replicas stay stopped.
    stop: Option<(u64, Duration)>,
    stopped_at: Option<Instant>,
    resumed: bool,
}

impl Hooks {
    fn run(&mut self, cli: &Cli, now: Instant, voter: &mut Voter, shell: &mut Shell, now_us: u64) {
        let Some(tick) = voter.last_frame_tick() else {
            return;
        };
        while let Some((at, cmd)) = self.uplinks.get(self.next_uplink) {
            if *at > tick {
                break;
            }
            let meta = PacketMeta {
                seq_count: u16::try_from(self.next_uplink).unwrap_or(0),
                tick: 0,
                met_us: 0,
            };
            voter.on_ground(now_us, &cmd.encode(&meta), shell);
            self.next_uplink += 1;
        }
        if let Some((at, hold)) = self.stop {
            match self.stopped_at {
                None if tick >= at => {
                    signal_replicas(shell, "STOP");
                    self.stopped_at = Some(now);
                    if !cli.quiet {
                        eprintln!("hs-voter: replicas stopped at frame {tick} for {hold:?}");
                    }
                }
                Some(t) if !self.resumed && now - t >= hold => {
                    signal_replicas(shell, "CONT");
                    self.resumed = true;
                }
                _ => {}
            }
        }
    }
}

/// Sends SIGSTOP or SIGCONT to every running replica (the shell's own children, by PID) in
/// one `kill`, so they stop and resume together.
fn signal_replicas(shell: &Shell, signal: &str) {
    let pids: Vec<String> = shell
        .children
        .iter()
        .flatten()
        .map(|c| c.id().to_string())
        .collect();
    if !pids.is_empty() {
        let _ = Command::new("kill")
            .arg(format!("-{signal}"))
            .arg("--")
            .args(pids)
            .status();
    }
}

fn parse_uplink(s: &str) -> Result<(u64, hs_msgs::Command)> {
    let parts: Vec<&str> = s.split(':').collect();
    let bad = || anyhow::anyhow!("--uplink {s:?}: expected tick:OPCODE or tick:LAND_AT:pad");
    let (tick, name) = match parts.as_slice() {
        [t, o] | [t, o, _] => (t.parse::<u64>().map_err(|_| bad())?, *o),
        _ => return Err(bad()),
    };
    let opcode = CommandOpcode::ALL
        .into_iter()
        .find(|o| o.name().eq_ignore_ascii_case(name))
        .ok_or_else(bad)?;
    let pad_id = match parts.get(2) {
        Some(p) if opcode == CommandOpcode::LandAt => p.parse::<u8>().map_err(|_| bad())?,
        Some(_) => return Err(bad()),
        None if opcode == CommandOpcode::LandAt => return Err(bad()),
        None => 0,
    };
    Ok((
        tick,
        hs_msgs::Command {
            cmd_seq: 0, // Numbered in order below.
            opcode,
            target_altitude_m: 0.0,
            hover_duration_s: 0.0,
            pad_id,
        },
    ))
}

fn parse_stop(s: &str) -> Result<(u64, Duration)> {
    let bad = || anyhow::anyhow!("--stop-replicas {s:?}: expected tick:ms");
    let (t, ms) = s.split_once(':').ok_or_else(bad)?;
    Ok((
        t.parse().map_err(|_| bad())?,
        Duration::from_millis(ms.parse().map_err(|_| bad())?),
    ))
}

fn event_loop(
    cli: &Cli,
    rx: &Receiver<Datagram>,
    voter: &mut Voter,
    shell: &mut Shell,
    hooks: &mut Hooks,
) -> Result<u8> {
    let t0 = Instant::now();
    let us = |t: Instant| u64::try_from(t.duration_since(t0).as_micros()).unwrap_or(u64::MAX);
    let handshake_timeout = Duration::from_secs_f64(cli.handshake_timeout_s);
    let sim_silence = Duration::from_secs(30);
    let mut last_sim = None::<Instant>;
    let mut injected = false;
    let mut finished_at = None::<Instant>;
    loop {
        let now = Instant::now();
        let next = voter
            .next_timer()
            .map_or(Duration::from_millis(1), |t| {
                Duration::from_micros(t.saturating_sub(us(now)))
            })
            .min(Duration::from_millis(1));
        match rx.recv_timeout(next) {
            Ok(d) => {
                let now = us(Instant::now());
                match d.source {
                    Source::Sim => {
                        last_sim = Some(Instant::now());
                        voter.on_sim(now, &d.bytes, shell);
                    }
                    Source::Ground => voter.on_ground(now, &d.bytes, shell),
                    Source::Answers(k) => match shell.faults.up(k, &d.bytes) {
                        Verdict::Pass => voter.on_replica(now, k, &d.bytes, shell),
                        Verdict::Drop => {}
                        Verdict::Corrupt(byte) => {
                            let mut b = d.bytes.clone();
                            b[byte] ^= 0x10;
                            voter.on_replica(now, k, &b, shell);
                        }
                    },
                    Source::Downlink(k) => {
                        shell.downlink[k].add(&d.bytes);
                        voter.on_downlink(k, &d.bytes, shell);
                    }
                }
            }
            Err(RecvTimeoutError::Timeout) => {}
            Err(RecvTimeoutError::Disconnected) => bail!("receiver threads ended"),
        }
        let now = Instant::now();
        for k in shell.reap() {
            if !cli.quiet {
                eprintln!(
                    "hs-voter: replica {} exited ({})",
                    CHANNEL_NAMES[k],
                    shell.exit_status[k].as_deref().unwrap_or("?")
                );
            }
            voter.on_exit(us(now), k, shell);
        }
        voter.poll(us(now), shell);
        // Test-port injections, once the replicas run (after the handshake).
        if !injected && voter.last_frame_tick().is_some() {
            injected = true;
            for (k, f) in &hooks.injects {
                let meta = PacketMeta {
                    seq_count: 0,
                    tick: f.apply_tick,
                    met_us: f.apply_tick * 1000,
                };
                let addr = local(cli.port_base, port::replica(*k) + port::TEST)?;
                // The replica keeps the first copy of an inject_seq; three copies ride out a loss.
                for _ in 0..3 {
                    let _ = shell.socket.send_to(&f.encode(&meta), addr);
                }
            }
        }
        hooks.run(cli, now, voter, shell, us(now));
        match voter.outcome() {
            Outcome::HostStall { channel, tick } => {
                eprintln!(
                    "hs-voter: HOST STALL: replica {} did not answer frame {tick} within {:.1} s \
                     (no injected hang): a tool failure, not a flight outcome",
                    CHANNEL_NAMES[channel],
                    voter.config().omission_timeout_us as f64 * 1e-6
                );
                return Ok(EXIT_HOST_STALL);
            }
            Outcome::Finished => {
                // Let the replicas finish (they linger for the sim's repeats) and keep relaying.
                let f = *finished_at.get_or_insert(now);
                let alive = shell.children.iter().any(Option::is_some);
                if !alive || now - f > Duration::from_secs(3) {
                    return Ok(EXIT_OK);
                }
            }
            Outcome::Running => {}
        }
        match last_sim {
            None if now - t0 > handshake_timeout => {
                eprintln!("hs-voter: no SimHello within {handshake_timeout:?}");
                return Ok(EXIT_HANDSHAKE);
            }
            Some(t) if now - t > sim_silence && voter.outcome() == Outcome::Running => {
                eprintln!("hs-voter: hs-sim silent for {sim_silence:?}");
                return Ok(EXIT_SIM_SILENT);
            }
            _ => {}
        }
    }
}

fn state_name(s: ChannelState) -> &'static str {
    match s {
        ChannelState::Offline => "OFFLINE",
        ChannelState::Live => "LIVE",
        ChannelState::Isolated => "ISOLATED",
        ChannelState::CatchingUp => "CATCHING_UP",
    }
}

fn fault_name(f: ChannelFault) -> &'static str {
    match f {
        ChannelFault::None => "-",
        ChannelFault::Miscompare => "MISCOMPARE",
        ChannelFault::DigestMiscompare => "DIGEST_MISCOMPARE",
        ChannelFault::Omission => "OMISSION",
        ChannelFault::RejoinFailed => "REJOIN_FAILED",
        ChannelFault::Handshake => "HANDSHAKE",
        ChannelFault::Exited => "EXITED",
    }
}

const RESULT_NAMES: [&str; 5] = [
    "UNANIMOUS",
    "MAJORITY",
    "DUPLEX_AGREE",
    "SINGLE",
    "NO_MAJORITY",
];

#[derive(Debug, serde::Serialize)]
struct ChannelSummary {
    channel: &'static str,
    state: &'static str,
    fault: &'static str,
    isolated_tick: u64,
    miscompares: u32,
    omissions: u32,
    retransmissions: u32,
    answer_time_max_us: u32,
    planner_wait_max_us: u32,
    loop_overruns: u32,
    last_stamp_acked: u32,
    downlink_datagrams: u64,
    downlink_digest: String,
    exit: Option<String>,
}

#[derive(Debug, serde::Serialize)]
struct Summary {
    exit_code: u8,
    pacing: &'static str,
    frames: u64,
    votes: u32,
    results: std::collections::BTreeMap<&'static str, u64>,
    last_vote: &'static str,
    no_majority_votes: u32,
    host_overruns: u32,
    deadline_misses: u64,
    vote_latency_max_us: u64,
    sim_duplicates_answered: u64,
    sim_duplicates_dropped: u64,
    decode_errors: u64,
    uplink_oversize: u64,
    stamps_command: u64,
    stamps_plan_take: u64,
    stamps_plan_late: u64,
    telemetry_forwarded: u64,
    telemetry_dropped: u64,
    status_sent: u64,
    recording_bytes: usize,
    recording_overflow: bool,
    send_errors: u64,
    /// Every channel's downlink stream has the same datagram count and digest.
    downlinks_identical: bool,
    /// CMD_ACK and CMD_NACK events for uplinked commands relayed to the ground (FDIR-19).
    ground_command_answers: u64,
    channels: Vec<ChannelSummary>,
}

fn print_summary(cli: &Cli, voter: &Voter, shell: &Shell, code: u8) -> Result<()> {
    let st = voter.voter_status();
    let s = voter.stats();
    let known = |r: hs_msgs::Open<VoteResult>| r.known().map_or("?", |v| RESULT_NAMES[v as usize]);
    let summary = Summary {
        exit_code: code,
        pacing: if voter.pacing() == hs_msgs::PacingMode::Realtime {
            "realtime"
        } else {
            "afap"
        },
        frames: s.frames,
        votes: st.votes,
        results: RESULT_NAMES
            .iter()
            .zip(s.results)
            .map(|(n, c)| (*n, c))
            .collect(),
        last_vote: known(st.last_vote),
        no_majority_votes: st.no_majority_votes,
        host_overruns: st.host_overruns,
        deadline_misses: s.deadline_misses,
        vote_latency_max_us: s.vote_latency_max_us,
        sim_duplicates_answered: s.sim_duplicates_answered,
        sim_duplicates_dropped: s.sim_duplicates_dropped,
        decode_errors: s.decode_errors,
        uplink_oversize: s.uplink_oversize,
        stamps_command: s.stamps_command,
        stamps_plan_take: s.stamps_plan_take,
        stamps_plan_late: s.stamps_plan_late,
        telemetry_forwarded: s.telemetry_forwarded,
        telemetry_dropped: s.telemetry_dropped,
        status_sent: s.status_sent,
        recording_bytes: shell.recording.len(),
        recording_overflow: shell.recording.overflowed(),
        send_errors: shell.send_errors,
        ground_command_answers: shell.ground_answers,
        downlinks_identical: shell.downlink.iter().all(|d| {
            d.datagrams == shell.downlink[0].datagrams && d.digest == shell.downlink[0].digest
        }),
        channels: (0..CHANNELS)
            .map(|k| ChannelSummary {
                channel: CHANNEL_NAMES[k],
                state: st.channel_state[k].known().map_or("?", state_name),
                fault: st.channel_fault[k].known().map_or("?", fault_name),
                isolated_tick: st.isolated_tick[k],
                miscompares: st.miscompares[k],
                omissions: st.omissions[k],
                retransmissions: st.retransmissions[k],
                answer_time_max_us: st.answer_time_max_us[k],
                planner_wait_max_us: st.planner_wait_max_us[k],
                loop_overruns: st.loop_overruns[k],
                last_stamp_acked: st.last_stamp_acked[k],
                downlink_datagrams: shell.downlink[k].datagrams,
                downlink_digest: format!("{:016x}", shell.downlink[k].digest),
                exit: shell.exit_status[k].clone(),
            })
            .collect(),
    };
    println!(
        "hs-voter: exit {code}, pacing {}, frames {}, votes {} ({}), no-majority {}, host overruns {}, \
         deadline misses {}, vote latency max {} us",
        summary.pacing,
        summary.frames,
        summary.votes,
        summary
            .results
            .iter()
            .filter(|(_, c)| **c > 0)
            .map(|(n, c)| format!("{n} {c}"))
            .collect::<Vec<_>>()
            .join(", "),
        summary.no_majority_votes,
        summary.host_overruns,
        summary.deadline_misses,
        summary.vote_latency_max_us
    );
    for c in &summary.channels {
        println!(
            "  {}: {} {} at tick {}, miscompares {}, omissions {}, retransmissions {}, answer time max {} us, \
             planner wait max {} us, loop overruns {}, stamps acked {}, downlink {} datagrams {}, exit {}",
            c.channel,
            c.state,
            c.fault,
            c.isolated_tick,
            c.miscompares,
            c.omissions,
            c.retransmissions,
            c.answer_time_max_us,
            c.planner_wait_max_us,
            c.loop_overruns,
            c.last_stamp_acked,
            c.downlink_datagrams,
            c.downlink_digest,
            c.exit.as_deref().unwrap_or("-")
        );
    }
    println!(
        "  stamps: {} commands, {} PLAN_TAKE, {} PLAN_LATE; telemetry relayed {}, duplicates dropped {}; \
         VoterStatus {}; ground command answers {}; downlinks identical {}; recording {} bytes{}",
        summary.stamps_command,
        summary.stamps_plan_take,
        summary.stamps_plan_late,
        summary.telemetry_forwarded,
        summary.telemetry_dropped,
        summary.status_sent,
        summary.ground_command_answers,
        summary.downlinks_identical,
        summary.recording_bytes,
        if summary.recording_overflow {
            " (overflowed: re-integration disabled)"
        } else {
            ""
        }
    );
    if let Some(path) = &cli.summary {
        let f = File::create(path).with_context(|| format!("creating {}", path.display()))?;
        serde_json::to_writer_pretty(f, &summary)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn uplink_and_stop_parsing() {
        let (t, c) = parse_uplink("1500:land_at:2").unwrap();
        assert_eq!((t, c.opcode, c.pad_id), (1500, CommandOpcode::LandAt, 2));
        let (t, c) = parse_uplink("20:NOOP").unwrap();
        assert_eq!((t, c.opcode, c.pad_id), (20, CommandOpcode::Noop, 0));
        for bad in [
            "NOOP",
            "x:NOOP",
            "1:FLY",
            "1:LAND_AT",
            "1:NOOP:2",
            "1:LAND_AT:300",
        ] {
            assert!(parse_uplink(bad).is_err(), "{bad}");
        }
        assert_eq!(
            parse_stop("12000:30").unwrap(),
            (12000, Duration::from_millis(30))
        );
        assert!(parse_stop("12000").is_err());
    }

    #[test]
    fn inject_parsing() {
        let (k, f) = parse_inject("C:bitflip:3000:nav_covariance:17:52", 4).unwrap();
        assert_eq!(k, 2);
        assert_eq!(
            (
                f.kind,
                f.region,
                f.word_index,
                f.bit,
                f.apply_tick,
                f.inject_seq
            ),
            (
                InjectKind::BitFlip,
                InjectRegion::NavCovariance,
                17,
                52,
                3000,
                4
            )
        );
        assert_eq!(
            parse_inject("b:crash:10", 1).unwrap().1.kind,
            InjectKind::Crash
        );
        assert!(parse_inject("b:crash", 1).is_err());
        assert!(parse_inject("d:hang:10", 1).is_err());
        assert!(parse_inject("a:bitflip:1:nav_state:0:64", 1).is_err());
    }

    #[test]
    fn replica_ports_do_not_overlap_the_stage_two_ports() {
        assert_eq!(port::replica(0), 120);
        assert_eq!(port::replica(2) + port::TEST, 143);
    }
}
