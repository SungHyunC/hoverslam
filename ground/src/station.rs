//! Station runtime: owns the [`Processor`], the [`CommandManager`], the
//! recorder and the command history, driven by a single input channel.
//!
//! Inputs are datagrams (with receive time), operator commands and clock
//! ticks. The core never reads a clock itself: live mode stamps inputs with
//! the time since start, replay stamps them with recorded times. Outputs are
//! JSON messages broadcast to dashboard clients.

use std::collections::VecDeque;
use std::fs::File;
use std::io::BufWriter;
use std::net::SocketAddr;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use serde::Serialize;
use tokio::net::UdpSocket;
use tokio::sync::{broadcast, mpsc, oneshot};

use crate::command::{CommandError, CommandManager, CommandRecord, CommandRequest, RetryPolicy};
use crate::filesink::{FileSink, QUEUE_CAPACITY};
use crate::navlatch::{Episode, InvalidLatch};
use crate::recording::RecordWriter;
use crate::telemetry::{Decoded, Processor, Source, Update};

/// How often link statistics are published.
pub const STATS_PERIOD: Duration = Duration::from_millis(250);
/// Clock tick period for timers (retries, LOS, stats).
pub const TICK_PERIOD: Duration = Duration::from_millis(20);
/// Seconds of telemetry kept for dashboard clients that connect late.
pub const BACKLOG_SECONDS: f64 = 120.0;

/// Station mode, shown on the dashboard.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum StationMode {
    /// Live telemetry with uplink.
    Live,
    /// Live telemetry, uplink disabled.
    Monitor,
    /// Replaying a recording.
    Replay,
}

/// Reply to an operator command.
pub type CommandReply = Result<CommandRecord, CommandError>;

/// Input to the station core.
#[derive(Debug)]
pub enum Input {
    /// A datagram received (or replayed) at `rx`.
    Datagram {
        /// Link.
        source: Source,
        /// Receive time since start.
        rx: Duration,
        /// Raw bytes.
        bytes: Vec<u8>,
    },
    /// An operator command. The reply is sent when the command is final
    /// (acked, nacked, timed out) if `wait` is set, else once it is sent.
    Command {
        /// The request.
        request: CommandRequest,
        /// Wait for the final outcome before replying.
        wait: bool,
        /// Where to reply.
        reply: oneshot::Sender<CommandReply>,
        /// Time of submission since start.
        now: Duration,
    },
    /// An operator acknowledged the ended NAV_INVALID episodes. The reply is
    /// the remaining list (an ongoing episode, if any).
    NavAck {
        /// Who acknowledged (free text from the request, optional).
        by: Option<String>,
        /// Where to reply.
        reply: oneshot::Sender<Vec<Episode>>,
    },
    /// Clock tick.
    Tick(Duration),
    /// Finalize files and stop the core; acknowledged once everything is
    /// flushed and closed.
    Shutdown(oneshot::Sender<()>),
}

/// Messages to dashboard clients (JSON, `type`-tagged).
#[derive(Debug, Clone, Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Outbound<'a> {
    /// Sent first on every connection.
    Hello {
        /// Station mode.
        mode: StationMode,
        /// Schema hash of the station's packet definitions.
        schema_hash: String,
        /// Protocol version.
        protocol_version: u16,
        /// What is being replayed or where the recording goes.
        recording: Option<String>,
        /// The test site: pads for the map and the LAND_AT picker.
        site: &'a SiteView,
        /// NAV_INVALID episodes not yet acknowledged (and an ongoing one).
        nav_episodes: &'a [Episode],
    },
    /// A command changed state.
    Command(&'a CommandRecord),
    /// The NAV_INVALID episode list changed (started, ended, acknowledged).
    NavEpisodes {
        /// Same as `hello.nav_episodes`.
        episodes: &'a [Episode],
    },
    /// Command-history line: an operator acknowledged NAV_INVALID episodes.
    NavAck {
        /// Station time, s.
        rx_s: f64,
        /// Who, as given in the request.
        by: Option<&'a str>,
        /// The episodes acknowledged.
        episodes: &'a [Episode],
    },
}

/// The site file as the dashboard needs it (config/site.toml).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct SiteView {
    /// Site name.
    pub name: String,
    /// Pad the vehicle starts on.
    pub launch_pad_id: u8,
    /// Every landing pad.
    pub pads: Vec<PadView>,
}

/// One pad of [`SiteView`].
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct PadView {
    /// Pad id (what LAND_AT names).
    pub id: u8,
    /// Pad name.
    pub name: String,
    /// Pad center, world ENU, m.
    pub position_m: [f64; 3],
    /// Touchdown within this horizontal distance of the center lands on the pad, m.
    pub landing_zone_radius_m: f64,
}

impl From<&hs_site::SiteConfig> for SiteView {
    fn from(s: &hs_site::SiteConfig) -> Self {
        Self {
            name: s.site.name.clone(),
            launch_pad_id: s.site.launch_pad_id,
            pads: s
                .pads
                .iter()
                .map(|p| PadView {
                    id: p.id,
                    name: p.name.clone(),
                    position_m: p.position_m,
                    landing_zone_radius_m: p.landing_zone_radius_m,
                })
                .collect(),
        }
    }
}

/// State shared with the HTTP server: backlog for new clients and status.
#[derive(Debug, Default)]
pub struct Shared {
    /// Recent JSON messages (states, events, link transitions), oldest first.
    pub backlog: VecDeque<(f64, Arc<str>)>,
    /// All command records, by cmd_seq order of submission.
    pub commands: Vec<CommandRecord>,
    /// Latest statistics JSON.
    pub stats: Option<Arc<str>>,
    /// Latest `SensorHealth` JSON (stage 3). It and `latest_voter` are not
    /// kept in the backlog: their views show only the latest.
    pub latest_health: Option<Arc<str>>,
    /// Latest `VoterStatus` JSON; `None` until one arrives (simplex).
    pub latest_voter: Option<Arc<str>>,
    /// Hello message JSON (rebuilt when the NAV_INVALID episodes change).
    pub hello: Option<Arc<str>>,
    /// NAV_INVALID episodes not yet acknowledged.
    pub nav_episodes: Vec<Episode>,
    /// MET of the newest `TelemetryState`, s (to see an fsw restart).
    pub last_state_met_s: Option<f64>,
}

/// MET step back that counts as an fsw restart, s (as the dashboard's
/// chart clock and the NAV_INVALID latch count it).
const RESTART_S: f64 = 1.0;

impl Shared {
    /// Keeps `json` for clients that connect later: `SensorHealth` and
    /// `VoterStatus` as the latest snapshot, statistics as the latest,
    /// the rest in the backlog of [`BACKLOG_SECONDS`] (`rx_s` is the
    /// receive time). An fsw restart (MET back by more than 1 s) drops both
    /// snapshots, so a later simplex run does not show the last run's voter.
    pub fn store(&mut self, u: &Update, rx_s: Option<f64>, json: &Arc<str>) {
        if let Update::State(v) = u {
            if self
                .last_state_met_s
                .is_some_and(|m| v.header.met_s < m - RESTART_S)
            {
                self.latest_health = None;
                self.latest_voter = None;
            }
            self.last_state_met_s = Some(v.header.met_s);
        }
        match (u, rx_s) {
            (Update::SensorHealth(_), _) => self.latest_health = Some(json.clone()),
            (Update::Voter(_), _) => self.latest_voter = Some(json.clone()),
            (_, Some(t)) => {
                self.backlog.push_back((t, json.clone()));
                while self
                    .backlog
                    .front()
                    .is_some_and(|(f, _)| t - *f > BACKLOG_SECONDS)
                {
                    self.backlog.pop_front();
                }
            }
            (_, None) => self.stats = Some(json.clone()),
        }
    }
}

/// Handles for talking to a running core.
#[derive(Debug, Clone)]
pub struct StationHandle {
    /// Input channel.
    pub input: mpsc::Sender<Input>,
    /// JSON messages for dashboard clients.
    pub output: broadcast::Sender<Arc<str>>,
    /// Shared state.
    pub shared: Arc<Mutex<Shared>>,
    /// Time base of the core (live: station start).
    pub start: tokio::time::Instant,
}

impl StationHandle {
    /// Time since the station started.
    pub fn now(&self) -> Duration {
        self.start.elapsed()
    }

    /// Submits a command and waits for the reply.
    pub async fn command(&self, request: CommandRequest, wait: bool) -> CommandReply {
        let (tx, rx) = oneshot::channel();
        let input = Input::Command {
            request,
            wait,
            reply: tx,
            now: self.now(),
        };
        if self.input.send(input).await.is_err() {
            return Err(CommandError::UplinkDisabled);
        }
        rx.await.unwrap_or(Err(CommandError::UplinkDisabled))
    }

    /// Acknowledges the ended NAV_INVALID episodes; returns what is left, or
    /// `None` if the core has stopped.
    pub async fn nav_ack(&self, by: Option<String>) -> Option<Vec<Episode>> {
        let (tx, rx) = oneshot::channel();
        self.input
            .send(Input::NavAck { by, reply: tx })
            .await
            .ok()?;
        rx.await.ok()
    }

    /// Asks the core to flush and close its files and stop, and waits until
    /// it has. Returns immediately if the core already stopped.
    pub async fn shutdown(&self) {
        let (tx, rx) = oneshot::channel();
        if self.input.send(Input::Shutdown(tx)).await.is_ok() {
            let _ = rx.await;
        }
    }
}

/// Configuration of the core.
#[derive(Debug)]
pub struct CoreConfig {
    /// Station mode.
    pub mode: StationMode,
    /// Where to send commands (fsw command port); `None` disables uplink.
    pub uplink: Option<(Arc<UdpSocket>, SocketAddr)>,
    /// Raw packet recorder.
    pub recorder: Option<RecordWriter<BufWriter<File>>>,
    /// Command history log (JSON lines).
    pub history: Option<BufWriter<File>>,
    /// Label for the hello message (recording path).
    pub recording_label: Option<String>,
    /// Retry policy.
    pub policy: RetryPolicy,
    /// Loss-of-signal timeout.
    pub los_timeout: Duration,
    /// Vehicle geometry for the altitude definition.
    pub vehicle: crate::vehicle::VehicleConfig,
    /// Test site, sent to the dashboard.
    pub site: hs_site::SiteConfig,
}

impl CoreConfig {
    /// Defaults for a mode without uplink or files.
    pub fn new(mode: StationMode) -> Self {
        Self {
            mode,
            uplink: None,
            recorder: None,
            history: None,
            recording_label: None,
            policy: RetryPolicy::default(),
            los_timeout: crate::link::DEFAULT_LOS_TIMEOUT,
            vehicle: crate::vehicle::VehicleConfig::builtin(),
            site: hs_site::SiteConfig::baseline(),
        }
    }
}

/// Starts the core task. It runs until every input sender is dropped.
pub fn spawn_core(cfg: CoreConfig) -> (StationHandle, tokio::task::JoinHandle<()>) {
    let (input_tx, input_rx) = mpsc::channel(4096);
    let (out_tx, _) = broadcast::channel(8192);
    let shared = Arc::new(Mutex::new(Shared::default()));
    let handle = StationHandle {
        input: input_tx,
        output: out_tx.clone(),
        shared: shared.clone(),
        start: tokio::time::Instant::now(),
    };
    let core = Core::new(cfg, out_tx, shared);
    let task = tokio::spawn(core.run(input_rx));
    (handle, task)
}

struct Core {
    mode: StationMode,
    processor: Processor,
    commands: CommandManager,
    uplink: Option<(Arc<UdpSocket>, SocketAddr)>,
    /// Recording and command history, written on their own thread.
    files: Option<FileSink>,
    waiters: Vec<(u32, oneshot::Sender<CommandReply>)>,
    out: broadcast::Sender<Arc<str>>,
    shared: Arc<Mutex<Shared>>,
    last_stats: Option<Duration>,
    last_flush: Duration,
    now: Duration,
    hello: HelloInfo,
    latch: InvalidLatch,
}

/// The fixed part of the hello message.
struct HelloInfo {
    mode: StationMode,
    recording: Option<String>,
    site: SiteView,
}

fn to_json<T: Serialize>(v: &T) -> Arc<str> {
    serde_json::to_string(v)
        .unwrap_or_else(|e| format!(r#"{{"type":"error","detail":"{e}"}}"#))
        .into()
}

impl Core {
    fn new(cfg: CoreConfig, out: broadcast::Sender<Arc<str>>, shared: Arc<Mutex<Shared>>) -> Self {
        let hello = HelloInfo {
            mode: cfg.mode,
            recording: cfg.recording_label.clone(),
            site: SiteView::from(&cfg.site),
        };
        let core = Self {
            mode: cfg.mode,
            processor: Processor::with_vehicle(cfg.los_timeout, cfg.vehicle),
            commands: CommandManager::new(cfg.policy).with_site(&cfg.site),
            uplink: cfg.uplink,
            files: FileSink::spawn(cfg.recorder, cfg.history, QUEUE_CAPACITY),
            waiters: Vec::new(),
            out,
            shared,
            last_stats: None,
            last_flush: Duration::ZERO,
            now: Duration::ZERO,
            hello,
            latch: InvalidLatch::default(),
        };
        core.store_hello();
        core
    }

    /// Rebuilds the hello message with the current episode list.
    fn store_hello(&self) {
        let episodes = self.latch.episodes();
        let hello = to_json(&Outbound::Hello {
            mode: self.hello.mode,
            schema_hash: format!("0x{:016X}", hs_msgs::SCHEMA_HASH),
            protocol_version: hs_msgs::PROTOCOL_VERSION,
            recording: self.hello.recording.clone(),
            site: &self.hello.site,
            nav_episodes: episodes,
        });
        if let Ok(mut s) = self.shared.lock() {
            s.hello = Some(hello);
            s.nav_episodes = episodes.to_vec();
        }
    }

    /// The episode list changed: new hello for later clients, and a
    /// `nav_episodes` message for the connected ones.
    fn publish_episodes(&self) {
        self.store_hello();
        let _ = self.out.send(to_json(&Outbound::NavEpisodes {
            episodes: self.latch.episodes(),
        }));
    }

    async fn run(mut self, mut input: mpsc::Receiver<Input>) {
        while let Some(i) = input.recv().await {
            if let Input::Shutdown(done) = i {
                self.finish().await;
                let _ = done.send(());
                return;
            }
            self.handle(i).await;
        }
        // Every sender dropped.
        self.finish().await;
    }

    /// Flushes and closes the recording and the command history.
    async fn finish(&mut self) {
        if let Some(f) = self.files.take() {
            let r = f.finish().await;
            if r.errors == 0 && r.records_dropped == 0 && r.history_dropped == 0 {
                tracing::info!(
                    "files closed: {} records, {} command-history lines",
                    r.records,
                    r.history_lines
                );
            } else {
                tracing::error!(
                    "files closed: {} records written, {} dropped (disk too slow); \
                     {} command-history lines written, {} lost; {} write errors",
                    r.records,
                    r.records_dropped,
                    r.history_lines,
                    r.history_dropped,
                    r.errors
                );
            }
        }
        // Answer anyone still waiting.
        for (_, w) in self.waiters.drain(..) {
            let _ = w.send(Err(CommandError::UplinkDisabled));
        }
    }

    fn publish_update(&mut self, u: &Update) {
        let json = to_json(u);
        let rx_s = match u {
            Update::State(v) => Some(v.header.rx_s),
            Update::Event(v) => Some(v.header.rx_s),
            Update::Truth(v) => Some(v.header.rx_s),
            Update::Plan(v) => Some(v.header.rx_s),
            Update::NavError(v) => Some(v.header.rx_s),
            Update::Uplink(v) => Some(v.header.rx_s),
            Update::Link { rx_s, .. } => Some(*rx_s),
            Update::Stats(_) | Update::SensorHealth(_) | Update::Voter(_) => None,
        };
        if let Ok(mut s) = self.shared.lock() {
            s.store(u, rx_s, &json);
        }
        // No receivers is fine.
        let _ = self.out.send(json);
    }

    fn publish_command(&mut self, r: &CommandRecord) {
        if let Some(f) = self.files.as_mut() {
            f.history(serde_json::to_string(r).unwrap_or_default());
        }
        match r.status {
            crate::command::CommandStatus::Pending if r.transmissions == 1 => {
                tracing::info!("uplink {} #{}", r.opcode, r.cmd_seq);
            }
            crate::command::CommandStatus::Pending => {
                tracing::warn!(
                    "retransmit {} #{} (try {})",
                    r.opcode,
                    r.cmd_seq,
                    r.transmissions
                );
            }
            s => tracing::info!("{} #{}: {:?} {:?}", r.opcode, r.cmd_seq, s, r.nack_reason),
        }
        if let Ok(mut s) = self.shared.lock() {
            match s.commands.iter_mut().find(|c| c.cmd_seq == r.cmd_seq) {
                Some(c) => *c = r.clone(),
                None => s.commands.push(r.clone()),
            }
        }
        let _ = self.out.send(to_json(&Outbound::Command(r)));
        if r.status.is_final() {
            let mut i = 0;
            while i < self.waiters.len() {
                if self.waiters[i].0 == r.cmd_seq {
                    let (_, w) = self.waiters.swap_remove(i);
                    let _ = w.send(Ok(r.clone()));
                } else {
                    i += 1;
                }
            }
        }
    }

    async fn transmit(&mut self, packet: &[u8]) {
        if let Some((sock, dest)) = &self.uplink {
            if let Err(e) = sock.send_to(packet, *dest).await {
                tracing::warn!("uplink send failed: {e}");
            }
        }
        if let Some(f) = self.files.as_mut() {
            f.record(self.now, Source::Uplink, packet);
        }
    }

    async fn handle(&mut self, input: Input) {
        match input {
            Input::Datagram { source, rx, bytes } => {
                self.now = self.now.max(rx);
                if let Some(f) = self.files.as_mut() {
                    f.record(rx, source, &bytes);
                }
                let mut updates = Vec::new();
                self.processor.poll(rx, &mut updates);
                let decoded = self.processor.ingest(source, rx, &bytes, &mut updates);
                for u in &updates {
                    self.publish_update(u);
                }
                if let Some(Decoded::State(s, m)) = &decoded {
                    let invalid = s.nav_status.known() == Some(hs_msgs::NavStatus::Invalid);
                    if self
                        .latch
                        .on_state(m.met_us as f64 * 1e-6, rx.as_secs_f64(), invalid)
                    {
                        self.publish_episodes();
                    }
                }
                if self.mode == StationMode::Replay {
                    return;
                }
                match decoded {
                    Some(Decoded::State(s, m)) => {
                        for r in self.commands.on_state(&s, &m) {
                            self.publish_command(&r);
                        }
                    }
                    Some(Decoded::Event(e, m)) => {
                        if let Some(r) = self.commands.on_event(&e, &m, rx) {
                            self.publish_command(&r);
                        }
                    }
                    _ => {}
                }
            }
            Input::Command {
                request,
                wait,
                reply,
                now,
            } => {
                self.now = self.now.max(now);
                if self.mode != StationMode::Live || self.uplink.is_none() {
                    let _ = reply.send(Err(CommandError::UplinkDisabled));
                    return;
                }
                match self.commands.submit(request, now) {
                    Ok(crate::command::Submitted {
                        record,
                        packet,
                        superseded,
                    }) => {
                        if let Some(s) = superseded {
                            tracing::warn!("{} #{} superseded by ABORT", s.opcode, s.cmd_seq);
                            self.publish_command(&s);
                        }
                        self.transmit(&packet).await;
                        self.publish_command(&record);
                        if wait {
                            self.waiters.push((record.cmd_seq, reply));
                        } else {
                            let _ = reply.send(Ok(record));
                        }
                    }
                    Err(e) => {
                        tracing::warn!("command refused: {e}");
                        let _ = reply.send(Err(e));
                    }
                }
            }
            Input::NavAck { by, reply } => {
                let acked = self.latch.acknowledge();
                if !acked.is_empty() {
                    tracing::info!(
                        "NAV_INVALID: {} episode(s) acknowledged{}",
                        acked.len(),
                        by.as_deref()
                            .map(|b| format!(" by {b}"))
                            .unwrap_or_default()
                    );
                    let line = to_json(&Outbound::NavAck {
                        rx_s: self.now.as_secs_f64(),
                        by: by.as_deref(),
                        episodes: &acked,
                    });
                    if let Some(f) = self.files.as_mut() {
                        f.history(line.to_string());
                    }
                    self.publish_episodes();
                }
                let _ = reply.send(self.latch.episodes().to_vec());
            }
            // Handled in `run` before dispatch.
            Input::Shutdown(done) => {
                self.finish().await;
                let _ = done.send(());
            }
            Input::Tick(now) => {
                self.now = self.now.max(now);
                let mut updates = Vec::new();
                self.processor.poll(now, &mut updates);
                if self
                    .last_stats
                    .is_none_or(|t| now.saturating_sub(t) >= STATS_PERIOD)
                {
                    self.last_stats = Some(now);
                    updates.push(Update::Stats(self.processor.stats(now)));
                }
                for u in &updates {
                    self.publish_update(u);
                }
                let poll = self.commands.poll(now);
                for p in &poll.transmit {
                    self.transmit(p).await;
                }
                for r in &poll.updated {
                    self.publish_command(r);
                }
                if now.saturating_sub(self.last_flush) >= Duration::from_secs(1) {
                    self.last_flush = now;
                    // Recording and command history reach the disk within
                    // about a second.
                    if let Some(f) = self.files.as_mut() {
                        f.flush();
                    }
                }
            }
        }
    }
}

/// Spawns a task that receives datagrams on `socket` and forwards them.
pub fn spawn_receiver(
    socket: Arc<UdpSocket>,
    source: Source,
    handle: StationHandle,
) -> tokio::task::JoinHandle<()> {
    tokio::spawn(async move {
        let mut buf = vec![0u8; hs_msgs::MAX_DATAGRAM_SIZE];
        loop {
            match socket.recv_from(&mut buf).await {
                Ok((n, _)) => {
                    let input = Input::Datagram {
                        source,
                        rx: handle.now(),
                        bytes: buf[..n].to_vec(),
                    };
                    if handle.input.send(input).await.is_err() {
                        return;
                    }
                }
                Err(e) => {
                    // ICMP port unreachable after an uplink send surfaces here on
                    // some platforms; it is not fatal for a receive socket.
                    tracing::debug!("{source:?} receive error: {e}");
                    tokio::time::sleep(Duration::from_millis(10)).await;
                }
            }
        }
    })
}

/// Spawns the live clock: a `Tick` every [`TICK_PERIOD`].
pub fn spawn_ticker(handle: StationHandle) -> tokio::task::JoinHandle<()> {
    tokio::spawn(async move {
        let mut interval = tokio::time::interval(TICK_PERIOD);
        interval.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        loop {
            interval.tick().await;
            if handle.input.send(Input::Tick(handle.now())).await.is_err() {
                return;
            }
        }
    })
}

/// Default file names for a live session in `dir`: recording and history.
pub fn session_paths(dir: &std::path::Path) -> (PathBuf, PathBuf) {
    let stamp = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs());
    (
        dir.join(format!("hs-ground-{stamp}.hsrec")),
        dir.join(format!("hs-ground-{stamp}-commands.jsonl")),
    )
}

#[cfg(test)]
mod tests {
    use hs_msgs::{PacketMeta, SensorHealth, TelemetryState, VoterStatus};

    use super::*;
    use crate::vehicle::VehicleConfig;
    use crate::view::{SensorHealthView, StateView, VoterView};

    fn state(met_s: f64) -> Update {
        let meta = PacketMeta {
            seq_count: 0,
            tick: (met_s * 1000.0) as u64,
            met_us: (met_s * 1e6) as u64,
        };
        let s = TelemetryState {
            attitude_est_q: [1.0, 0.0, 0.0, 0.0],
            ..Default::default()
        };
        Update::State(StateView::new(
            &s,
            &meta,
            Duration::ZERO,
            &VehicleConfig::builtin(),
        ))
    }

    fn store(sh: &mut Shared, u: &Update) {
        sh.store(u, Some(0.0), &to_json(u));
    }

    /// `SensorHealth` and `VoterStatus` are snapshots, not backlog; an fsw
    /// restart (MET back by more than 1 s) drops them, a reordered state
    /// does not.
    #[test]
    fn snapshots_are_dropped_when_fsw_restarts() {
        let meta = PacketMeta::default();
        let health = Update::SensorHealth(SensorHealthView::new(
            &SensorHealth::default(),
            &meta,
            Duration::ZERO,
            4,
        ));
        let voter = Update::Voter(VoterView::new(
            &VoterStatus::default(),
            &meta,
            Duration::ZERO,
        ));
        let mut sh = Shared::default();
        store(&mut sh, &state(30.0));
        store(&mut sh, &health);
        store(&mut sh, &voter);
        assert_eq!(sh.backlog.len(), 1, "snapshots are not in the backlog");
        assert!(sh.latest_health.is_some() && sh.latest_voter.is_some());

        store(&mut sh, &state(29.5));
        assert!(sh.latest_health.is_some() && sh.latest_voter.is_some());

        store(&mut sh, &state(0.02));
        assert!(sh.latest_health.is_none() && sh.latest_voter.is_none());
        store(&mut sh, &health);
        assert!(sh.latest_health.is_some() && sh.latest_voter.is_none());
    }
}
