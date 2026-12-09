//! Triplex voter core (docs/fdir.md section 5).
//!
//! The core decides; the shell (`hs-voter`) moves datagrams, runs the replica
//! processes and keeps the replay recording. The core has no allocation and
//! no clock: every call takes the shell's monotonic wall time in microseconds
//! and the datagram it received, and every output goes through [`Io`].
//!
//! * **Fan-out**: each `SensorFrame` from hs-sim goes once to every live
//!   replica, byte for byte, unless a stamp or control the replica has not
//!   acked holds frames at or after its apply tick (5.5, 5.6).
//! * **Vote** ([`vote::decide`]): the `ActuatorCommand` payload and header
//!   tick, the `state_digest` and the `plan_due_tick`, bitwise. The
//!   majority's command goes to hs-sim unchanged.
//! * **Deadlines** per pacing (5.4): as fast as possible the vote waits for
//!   every live replica, an omission past 5 s is isolated only on a channel
//!   carrying an injected hang and is a host stall otherwise; in real time
//!   two agreeing answers are forwarded, a channel lagging the leader by 50 ms
//!   (1 s while it waits on a PLAN_TAKE) is isolated, a missed deadline is
//!   counted, and one no channel met is a host overrun.
//! * **Isolation** at once on any miscompare, a crash, an omission or a
//!   refused handshake, with a `ReplicaControl` to every live replica held
//!   until acked (5.5).
//! * **Stamps** (5.6): ground commands and the real-time PLAN_TAKE/PLAN_LATE
//!   decisions of 5.3, held until each replica's `CommandStampAck`.
//! * **Telemetry relay** ([`relay`]): first copy of each (APID, sequence).
//! * **`VoterStatus`** at 10 Hz of simulated time and on every channel-state change.
#![no_std]

pub mod relay;
pub mod vote;

use hs_msgs::wire::check_packet;
use hs_msgs::{
    crc16_ccitt_false, peek_apid, ActuatorCommand, ChannelFault, ChannelId, ChannelState,
    CommandStamp, CommandStampAck, FswHelloAck, FswShutdownAck, HandshakeStatus, Message,
    PacingMode, PacketMeta, ReplicaControl, ReplicaControlAck, ReplicaRole, ReplicaStatus,
    SensorFrame, SimHello, SimShutdown, StampKind, VoteResult, VoterStatus, HEADER_SIZE,
    MAX_DATAGRAM_SIZE,
};

pub use relay::{Admit, TelemetryRelay};
pub use vote::{decide, Decision, Key};

/// Replicas A, B, C.
pub const CHANNELS: usize = 3;
/// Physics ticks per fsw frame.
pub const FRAME_TICKS: u64 = 10;
/// Wall time of one physics tick in real time.
pub const TICK_US: u64 = 1_000;
/// Wall time of one fsw frame in real time.
pub const FRAME_US: u64 = FRAME_TICKS * TICK_US;
/// Frames kept for the vote and for late answers: more than the 1 s planner
/// wait bound (100 frames) a PLAN_TAKE waiter may trail the leader by.
pub const RING: usize = 128;
/// Uplink datagrams longer than this do not fit `CommandStamp.command_bytes`.
pub const MAX_COMMAND_BYTES: usize = 64;
/// Stamps and controls a replica may hold un-acked at once.
pub const MAX_HELD: usize = 16;

const FRAME_SIZE: usize = SensorFrame::PACKET_SIZE;
const CMD_SIZE: usize = ActuatorCommand::PACKET_SIZE;
const HELD_SIZE: usize = if CommandStamp::PACKET_SIZE > ReplicaControl::PACKET_SIZE {
    CommandStamp::PACKET_SIZE
} else {
    ReplicaControl::PACKET_SIZE
};

/// Voter timing (voter/config/voter.toml; docs/fdir.md section 10).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// As fast as possible: a live replica silent this long after a frame
    /// is an omission (injected hang) or a host stall. Also bounds the
    /// handshake of a silent replica.
    pub omission_timeout_us: u64,
    /// Real time: a replica this many frames behind the first answer to a
    /// frame is an omission.
    pub lag_limit_frames: u32,
    /// Real time: the bound for a replica waiting on a PLAN_TAKE, from the
    /// first answer to the handoff frame.
    pub plan_wait_limit_us: u64,
    /// Resend interval for an unanswered frame, stamp or control.
    pub link_retransmit_us: u64,
    /// fsw cycle budget: the real-time vote deadline, and the
    /// `LOOP_OVERRUN` threshold for `ReplicaStatus.exec_time_us`.
    pub cycle_budget_us: u64,
    /// The voter's own share of the cycle budget, taken off the deadline.
    pub voter_share_us: u64,
    /// After the first `SimShutdown`, the wait for every live replica's ack.
    pub shutdown_wait_us: u64,
    /// Channels carrying an injected hang (`--injected-hang`): an afap
    /// omission on them is isolated instead of a host stall.
    pub injected_hang_mask: u8,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            omission_timeout_us: 5_000_000,
            lag_limit_frames: 5,
            plan_wait_limit_us: 1_000_000,
            link_retransmit_us: 20_000,
            cycle_budget_us: 10_000,
            voter_share_us: 1_000,
            shutdown_wait_us: 500_000,
            injected_hang_mask: 0,
        }
    }
}

/// What the shell records for re-integration by replay (5.8).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Record {
    /// The `SimHello`.
    Hello,
    /// A `SensorFrame` at fan-out.
    Frame,
    /// A `CommandStamp` (ground command or PLAN decision), once per stamp.
    Stamp,
    /// A `ReplicaControl` isolation notice, once per isolation (its `channel` is the first live one).
    Control,
}

/// The core's outputs. The shell implements it with sockets and processes;
/// tests with vectors.
pub trait Io {
    /// To hs-sim (`base + 1`).
    fn to_sim(&mut self, bytes: &[u8]);
    /// To the ground (`base + 100`).
    fn to_ground(&mut self, bytes: &[u8]);
    /// To replica `channel` (`P_k + 0`).
    fn to_replica(&mut self, channel: usize, bytes: &[u8]);
    /// Kill replica `channel` (it was isolated). Idempotent; the process may be gone.
    fn kill(&mut self, channel: usize);
    /// Append to the replay recording.
    fn record(&mut self, what: Record, bytes: &[u8]);
}

/// Where the run stands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Outcome {
    /// Flying (or not started).
    Running,
    /// As fast as possible, a live replica with no injected hang did not
    /// answer within the omission timeout: a host stall, exit code 7.
    HostStall {
        /// The silent channel.
        channel: usize,
        /// The frame it did not answer.
        tick: u64,
    },
    /// `SimShutdown` answered: the shell may reap the replicas and exit.
    Finished,
}

/// Counters for the shell's summary (beyond `VoterStatus`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Stats {
    /// Frames fanned out.
    pub frames: u64,
    /// Final vote results, indexed by `VoteResult` value.
    pub results: [u64; 5],
    /// Retransmitted frames from hs-sim answered from the cached vote.
    pub sim_duplicates_answered: u64,
    /// Retransmitted frames from hs-sim dropped (vote not done).
    pub sim_duplicates_dropped: u64,
    /// Datagrams that failed to decode, per source: sim, replicas, downlinks, ground.
    pub decode_errors: u64,
    /// Datagrams ignored (wrong kind, unknown frame, isolated channel).
    pub ignored: u64,
    /// Uplink datagrams over 64 bytes, dropped.
    pub uplink_oversize: u64,
    /// Ground commands stamped.
    pub stamps_command: u64,
    /// PLAN_TAKE decisions.
    pub stamps_plan_take: u64,
    /// PLAN_LATE decisions.
    pub stamps_plan_late: u64,
    /// Real-time votes not forwarded by their deadline.
    pub deadline_misses: u64,
    /// Downlink packets relayed.
    pub telemetry_forwarded: u64,
    /// Downlink copies dropped as duplicates (or too old).
    pub telemetry_dropped: u64,
    /// `VoterStatus` packets sent.
    pub status_sent: u64,
    /// Longest wait from a frame's arrival to its forwarded vote.
    pub vote_latency_max_us: u64,
}

#[derive(Debug, Clone, Copy)]
struct Held {
    seq: u32,
    apply_tick: u64,
    control: bool,
    len: usize,
    bytes: [u8; HELD_SIZE],
    last_tx: u64,
}

impl Held {
    fn new(seq: u32, apply_tick: u64, control: bool, bytes: &[u8], now: u64) -> Self {
        let mut b = [0u8; HELD_SIZE];
        let len = bytes.len().min(HELD_SIZE);
        b[..len].copy_from_slice(&bytes[..len]);
        Self {
            seq,
            apply_tick,
            control,
            len,
            bytes: b,
            last_tx: now,
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct Channel {
    state: ChannelState,
    fault: ChannelFault,
    isolated_tick: u64,
    miscompares: u32,
    omissions: u32,
    retransmissions: u32,
    rejoins: u32,
    answer_time_max_us: u32,
    last_stamp_acked: u32,
    loop_overruns: u32,
    loop_overrun_last: bool,
    planner_wait_max_us: u32,
    held: [Option<Held>; MAX_HELD],
    /// First frame tick not yet sent to this channel.
    next_send: u64,
    /// Highest frame tick answered.
    answered: Option<u64>,
    last_status: Option<ReplicaStatus>,
    /// Real time: waiting on the PLAN_TAKE for this handoff tick.
    plan_wait: Option<u64>,
    hello_ack: Option<[u8; FswHelloAck::PACKET_SIZE]>,
    shutdown_ack: Option<[u8; FswShutdownAck::PACKET_SIZE]>,
}

impl Channel {
    const fn new() -> Self {
        Self {
            state: ChannelState::Live,
            fault: ChannelFault::None,
            isolated_tick: 0,
            miscompares: 0,
            omissions: 0,
            retransmissions: 0,
            rejoins: 0,
            answer_time_max_us: 0,
            last_stamp_acked: 0,
            loop_overruns: 0,
            loop_overrun_last: false,
            planner_wait_max_us: 0,
            held: [None; MAX_HELD],
            next_send: 0,
            answered: None,
            last_status: None,
            plan_wait: None,
            hello_ack: None,
            shutdown_ack: None,
        }
    }

    fn live(&self) -> bool {
        self.state == ChannelState::Live
    }

    /// The first frame tick this channel's held stamps and controls block.
    fn blocked_from(&self) -> u64 {
        self.held
            .iter()
            .flatten()
            .map(|h| h.apply_tick)
            .min()
            .unwrap_or(u64::MAX)
    }
}

#[derive(Debug, Clone, Copy)]
struct Answer {
    command: Option<[u8; CMD_SIZE]>,
    status: Option<ReplicaStatus>,
    /// Command and status both in.
    done: bool,
    /// The channel answered a later frame first: this one is not judged.
    skipped: bool,
    sent_at: Option<u64>,
    last_tx: u64,
}

impl Answer {
    const fn new() -> Self {
        Self {
            command: None,
            status: None,
            done: false,
            skipped: false,
            sent_at: None,
            last_tx: 0,
        }
    }

    fn key(&self) -> Option<Key> {
        if !self.done {
            return None;
        }
        let (cmd, st) = (self.command?, self.status?);
        let mut command = [0u8; ActuatorCommand::PAYLOAD_SIZE];
        command.copy_from_slice(&cmd[HEADER_SIZE..HEADER_SIZE + ActuatorCommand::PAYLOAD_SIZE]);
        Some(Key {
            command,
            digest: st.state_digest,
            plan_due_tick: st.plan_due_tick,
        })
    }

    fn settled(&self) -> bool {
        self.done || self.skipped
    }
}

#[derive(Debug, Clone, Copy)]
struct Voted {
    key: Key,
    result: VoteResult,
    provisional: bool,
}

#[derive(Debug, Clone, Copy)]
struct Frame {
    used: bool,
    tick: u64,
    bytes: [u8; FRAME_SIZE],
    arrived: u64,
    deadline: u64,
    deadline_judged: bool,
    first_answer: Option<u64>,
    answers: [Answer; CHANNELS],
    vote: Option<Voted>,
    /// The forwarded command datagram, for hs-sim's retransmissions.
    forwarded: [u8; CMD_SIZE],
    finalized: bool,
}

impl Frame {
    const fn new() -> Self {
        Self {
            used: false,
            tick: 0,
            bytes: [0; FRAME_SIZE],
            arrived: 0,
            deadline: 0,
            deadline_judged: false,
            first_answer: None,
            answers: [Answer::new(); CHANNELS],
            vote: None,
            forwarded: [0; CMD_SIZE],
            finalized: false,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Phase {
    /// Waiting for `SimHello`.
    Idle,
    /// `SimHello` fanned out; waiting for every replica's ack.
    Handshake {
        started: u64,
    },
    Flying,
    /// `SimShutdown` fanned out; waiting for the acks.
    Shutdown {
        started: u64,
    },
    Done,
}

/// The triplex voter (docs/fdir.md section 5). See the crate documentation.
#[derive(Debug)]
pub struct Voter {
    cfg: Config,
    phase: Phase,
    outcome: Outcome,
    pacing: PacingMode,
    channels: [Channel; CHANNELS],
    frames: [Frame; RING],
    hello: [u8; SimHello::PACKET_SIZE],
    hello_ack: Option<[u8; FswHelloAck::PACKET_SIZE]>,
    refusal: Option<[u8; FswHelloAck::PACKET_SIZE]>,
    shutdown: [u8; SimShutdown::PACKET_SIZE],
    shutdown_ack: Option<[u8; FswShutdownAck::PACKET_SIZE]>,
    /// Next frame tick not yet sent to any replica.
    next_tick: u64,
    last_frame_tick: Option<u64>,
    /// (arrival, tick) of the first frame: the real-time deadline anchor.
    anchor: Option<(u64, u64)>,
    /// `plan_due_tick` of the latest vote, 0 for none.
    plan_due_voted: u64,
    /// The handoff tick already stamped.
    plan_stamped: u64,
    stamp_seq: u32,
    control_seq: u32,
    status_seq: u16,
    telemetry_channel: ChannelId,
    last_vote: VoteResult,
    votes: u32,
    no_majority_votes: u32,
    host_overruns: u32,
    relay: TelemetryRelay,
    stats: Stats,
}

fn channel_id(k: usize) -> ChannelId {
    match k {
        0 => ChannelId::A,
        1 => ChannelId::B,
        _ => ChannelId::C,
    }
}

fn met_us(tick: u64) -> u64 {
    tick.saturating_mul(TICK_US)
}

fn slot(tick: u64) -> usize {
    // RING is a small constant, so the remainder always fits.
    usize::try_from((tick / FRAME_TICKS) % RING as u64).unwrap_or(0)
}

fn sat_u32(v: u64) -> u32 {
    u32::try_from(v).unwrap_or(u32::MAX)
}

impl Voter {
    /// A voter waiting for `SimHello`, all three channels live.
    pub fn new(cfg: Config) -> Self {
        Self {
            cfg,
            phase: Phase::Idle,
            outcome: Outcome::Running,
            pacing: PacingMode::AsFastAsPossible,
            channels: [Channel::new(); CHANNELS],
            frames: [Frame::new(); RING],
            hello: [0; SimHello::PACKET_SIZE],
            hello_ack: None,
            refusal: None,
            shutdown: [0; SimShutdown::PACKET_SIZE],
            shutdown_ack: None,
            next_tick: 0,
            last_frame_tick: None,
            anchor: None,
            plan_due_voted: 0,
            plan_stamped: 0,
            stamp_seq: 0,
            control_seq: 0,
            status_seq: 0,
            telemetry_channel: ChannelId::A,
            last_vote: VoteResult::Unanimous,
            votes: 0,
            no_majority_votes: 0,
            host_overruns: 0,
            relay: TelemetryRelay::new(),
            stats: Stats::default(),
        }
    }

    /// The configuration.
    pub fn config(&self) -> &Config {
        &self.cfg
    }

    /// Where the run stands.
    pub fn outcome(&self) -> Outcome {
        self.outcome
    }

    /// Counters for the summary.
    pub fn stats(&self) -> &Stats {
        &self.stats
    }

    /// The pacing announced in `SimHello`.
    pub fn pacing(&self) -> PacingMode {
        self.pacing
    }

    /// Channel `k`'s state.
    pub fn channel_state(&self, k: usize) -> ChannelState {
        self.channels[k].state
    }

    /// The frame tick hs-sim sent last.
    pub fn last_frame_tick(&self) -> Option<u64> {
        self.last_frame_tick
    }

    fn live(&self) -> [bool; CHANNELS] {
        [
            self.channels[0].live(),
            self.channels[1].live(),
            self.channels[2].live(),
        ]
    }

    fn live_count(&self) -> usize {
        self.channels.iter().filter(|c| c.live()).count()
    }

    fn halted(&self) -> bool {
        matches!(self.outcome, Outcome::HostStall { .. })
    }

    // ----------------------------------------------------------------- inputs

    /// A datagram from hs-sim (`base + 0`).
    pub fn on_sim(&mut self, now: u64, bytes: &[u8], io: &mut impl Io) {
        if self.halted() {
            return;
        }
        match peek_apid(bytes) {
            Some(SimHello::APID) => match SimHello::decode(bytes) {
                Ok((hello, _)) => self.on_hello(now, bytes, &hello, io),
                Err(_) => self.stats.decode_errors += 1,
            },
            Some(SensorFrame::APID) => {
                match check_packet(
                    bytes,
                    SensorFrame::PACKET_TYPE,
                    SensorFrame::APID,
                    SensorFrame::PACKET_SIZE,
                ) {
                    Ok(meta) => self.on_frame(now, bytes, meta.tick, io),
                    Err(_) => self.stats.decode_errors += 1,
                }
            }
            Some(SimShutdown::APID) => match SimShutdown::decode(bytes) {
                Ok(_) => self.on_shutdown(now, bytes, io),
                Err(_) => self.stats.decode_errors += 1,
            },
            _ => self.stats.decode_errors += 1,
        }
    }

    /// A datagram from replica `k` (`P_k + 1`).
    pub fn on_replica(&mut self, now: u64, k: usize, bytes: &[u8], io: &mut impl Io) {
        if self.halted() || k >= CHANNELS {
            return;
        }
        if !self.channels[k].live() {
            self.stats.ignored += 1;
            return;
        }
        match peek_apid(bytes) {
            Some(ActuatorCommand::APID) => {
                match check_packet(
                    bytes,
                    ActuatorCommand::PACKET_TYPE,
                    ActuatorCommand::APID,
                    CMD_SIZE,
                ) {
                    Ok(meta) => {
                        let mut cmd = [0u8; CMD_SIZE];
                        cmd.copy_from_slice(bytes);
                        self.on_answer(now, k, meta.tick, Some(cmd), None, io);
                    }
                    Err(_) => self.stats.decode_errors += 1,
                }
            }
            Some(ReplicaStatus::APID) => match ReplicaStatus::decode(bytes) {
                Ok((st, meta)) if st.channel as usize == k => {
                    self.on_answer(now, k, meta.tick, None, Some(st), io)
                }
                Ok(_) => self.stats.ignored += 1,
                Err(_) => self.stats.decode_errors += 1,
            },
            Some(CommandStampAck::APID) => match CommandStampAck::decode(bytes) {
                Ok((ack, _)) if ack.channel as usize == k => {
                    self.on_ack(now, k, false, ack.stamp_seq, io)
                }
                Ok(_) => self.stats.ignored += 1,
                Err(_) => self.stats.decode_errors += 1,
            },
            Some(ReplicaControlAck::APID) => match ReplicaControlAck::decode(bytes) {
                Ok((ack, _)) if ack.channel as usize == k => {
                    self.on_ack(now, k, true, ack.control_seq, io)
                }
                Ok(_) => self.stats.ignored += 1,
                Err(_) => self.stats.decode_errors += 1,
            },
            Some(FswHelloAck::APID) => match FswHelloAck::decode(bytes) {
                Ok((ack, _)) => self.on_hello_ack(now, k, bytes, &ack, io),
                Err(_) => self.stats.decode_errors += 1,
            },
            Some(FswShutdownAck::APID) => match FswShutdownAck::decode(bytes) {
                Ok(_) => {
                    let mut b = [0u8; FswShutdownAck::PACKET_SIZE];
                    b.copy_from_slice(bytes);
                    self.channels[k].shutdown_ack = Some(b);
                    self.check_shutdown(now, false, io);
                }
                Err(_) => self.stats.decode_errors += 1,
            },
            _ => self.stats.decode_errors += 1,
        }
    }

    /// A downlink datagram from replica `k` (`P_k + 2`): relayed if it is the
    /// first copy of its (APID, sequence count).
    pub fn on_downlink(&mut self, k: usize, bytes: &[u8], io: &mut impl Io) {
        if k >= CHANNELS || !self.channels[k].live() {
            self.stats.ignored += 1;
            return;
        }
        let n = bytes.len();
        if !(HEADER_SIZE + 2..=MAX_DATAGRAM_SIZE).contains(&n)
            || crc16_ccitt_false(&bytes[..n - 2])
                != u16::from_be_bytes([bytes[n - 2], bytes[n - 1]])
        {
            self.stats.decode_errors += 1;
            return;
        }
        let Some(apid) = peek_apid(bytes) else {
            self.stats.decode_errors += 1;
            return;
        };
        let seq = u16::from_be_bytes([bytes[2], bytes[3]]) & 0x3FFF;
        if self.relay.admit(apid, seq) == Admit::Forward {
            io.to_ground(bytes);
            self.telemetry_channel = channel_id(k);
            self.stats.telemetry_forwarded += 1;
        } else {
            self.stats.telemetry_dropped += 1;
        }
    }

    /// A ground `Command` datagram (`base + 101`): stamped for every live
    /// replica with `apply_tick` = the next frame not yet sent, plus one frame.
    pub fn on_ground(&mut self, now: u64, bytes: &[u8], io: &mut impl Io) {
        if self.halted() {
            return;
        }
        if bytes.len() > MAX_COMMAND_BYTES {
            self.stats.uplink_oversize += 1;
            return;
        }
        let mut command_bytes = [0u8; MAX_COMMAND_BYTES];
        command_bytes[..bytes.len()].copy_from_slice(bytes);
        let apply_tick = self.next_tick + FRAME_TICKS;
        self.stats.stamps_command += 1;
        self.send_stamp(
            now,
            CommandStamp {
                stamp_seq: 0,
                kind: StampKind::Command,
                plan_due_tick: 0,
                apply_tick,
                command_length: u16::try_from(bytes.len()).unwrap_or(0),
                command_bytes,
            },
            io,
        );
    }

    /// `waitpid` saw replica `k` exit.
    pub fn on_exit(&mut self, now: u64, k: usize, io: &mut impl Io) {
        if k >= CHANNELS || matches!(self.phase, Phase::Shutdown { .. } | Phase::Done) {
            return;
        }
        let tick = self.last_frame_tick.unwrap_or(self.next_tick);
        self.isolate(now, k, ChannelFault::Exited, tick, io);
        if matches!(self.phase, Phase::Handshake { .. }) {
            self.check_handshake(io);
        }
    }

    // ---------------------------------------------------------------- handshake

    fn on_hello(&mut self, now: u64, bytes: &[u8], hello: &SimHello, io: &mut impl Io) {
        match self.phase {
            Phase::Idle => {
                self.pacing = hello.pacing;
                self.hello.copy_from_slice(bytes);
                self.next_tick = hello.start_tick;
                for c in &mut self.channels {
                    c.next_send = hello.start_tick;
                }
                io.record(Record::Hello, bytes);
                self.phase = Phase::Handshake { started: now };
                for (k, c) in self.channels.iter().enumerate() {
                    if c.live() {
                        io.to_replica(k, bytes);
                    }
                }
            }
            Phase::Handshake { .. } => {
                for k in 0..CHANNELS {
                    if self.channels[k].live() && self.channels[k].hello_ack.is_none() {
                        io.to_replica(k, &self.hello);
                    }
                }
            }
            _ => {
                if let Some(ack) = self.hello_ack.or(self.refusal) {
                    io.to_sim(&ack);
                }
            }
        }
    }

    fn on_hello_ack(
        &mut self,
        now: u64,
        k: usize,
        bytes: &[u8],
        ack: &FswHelloAck,
        io: &mut impl Io,
    ) {
        if !matches!(self.phase, Phase::Handshake { .. }) || self.channels[k].hello_ack.is_some() {
            self.stats.ignored += 1;
            return;
        }
        let mut b = [0u8; FswHelloAck::PACKET_SIZE];
        b.copy_from_slice(bytes);
        if ack.status == HandshakeStatus::Ok {
            self.channels[k].hello_ack = Some(b);
        } else {
            self.refusal = Some(b);
            self.isolate(now, k, ChannelFault::Handshake, self.next_tick, io);
        }
        self.check_handshake(io);
    }

    fn check_handshake(&mut self, io: &mut impl Io) {
        if !matches!(self.phase, Phase::Handshake { .. }) {
            return;
        }
        let pending = self
            .channels
            .iter()
            .any(|c| c.live() && c.hello_ack.is_none());
        if pending {
            return;
        }
        let first = self
            .channels
            .iter()
            .find(|c| c.live())
            .and_then(|c| c.hello_ack);
        match first {
            Some(ack) => {
                self.hello_ack = Some(ack);
                io.to_sim(&ack);
                self.phase = Phase::Flying;
            }
            None => {
                // Every replica refused or died: pass the refusal on.
                if let Some(r) = self.refusal {
                    io.to_sim(&r);
                }
                self.phase = Phase::Flying;
            }
        }
    }

    // ------------------------------------------------------------------ frames

    fn on_frame(&mut self, now: u64, bytes: &[u8], tick: u64, io: &mut impl Io) {
        if self.phase != Phase::Flying {
            self.stats.ignored += 1;
            return;
        }
        if self.last_frame_tick.is_some_and(|last| tick <= last) {
            let i = slot(tick);
            let f = &self.frames[i];
            if f.used && f.tick == tick && f.vote.is_some() {
                io.to_sim(&f.forwarded);
                self.stats.sim_duplicates_answered += 1;
            } else {
                self.stats.sim_duplicates_dropped += 1;
            }
            return;
        }
        let i = slot(tick);
        if self.frames[i].used {
            self.evict(now, i, io);
        }
        let (a_now, a_tick) = *self.anchor.get_or_insert((now, tick));
        let deadline = a_now
            + met_us(tick.saturating_sub(a_tick))
            + self
                .cfg
                .cycle_budget_us
                .saturating_sub(self.cfg.voter_share_us);
        let f = &mut self.frames[i];
        *f = Frame::new();
        f.used = true;
        f.tick = tick;
        f.bytes.copy_from_slice(bytes);
        f.arrived = now;
        f.deadline = deadline;
        self.last_frame_tick = Some(tick);
        self.next_tick = tick + FRAME_TICKS;
        self.stats.frames += 1;
        io.record(Record::Frame, bytes);
        if self.pacing == PacingMode::Realtime
            && self.plan_due_voted != 0
            && self.plan_due_voted == tick
            && self.plan_stamped != tick
        {
            self.plan_decision(now, tick, io);
        }
        for k in 0..CHANNELS {
            self.flush(now, k, io);
        }
    }

    /// Sends channel `k` every frame it has not had, in order, up to the first
    /// one a held stamp or control blocks.
    fn flush(&mut self, now: u64, k: usize, io: &mut impl Io) {
        if !self.channels[k].live() || self.phase != Phase::Flying {
            return;
        }
        let Some(last) = self.last_frame_tick else {
            return;
        };
        let blocked = self.channels[k].blocked_from();
        while self.channels[k].next_send <= last && self.channels[k].next_send < blocked {
            let tick = self.channels[k].next_send;
            let i = slot(tick);
            if self.frames[i].used && self.frames[i].tick == tick {
                let a = &mut self.frames[i].answers[k];
                a.sent_at = Some(now);
                a.last_tx = now;
                io.to_replica(k, &self.frames[i].bytes);
            }
            self.channels[k].next_send = tick + FRAME_TICKS;
        }
    }

    fn on_answer(
        &mut self,
        now: u64,
        k: usize,
        tick: u64,
        command: Option<[u8; CMD_SIZE]>,
        status: Option<ReplicaStatus>,
        io: &mut impl Io,
    ) {
        let i = slot(tick);
        if !self.frames[i].used || self.frames[i].tick != tick {
            self.stats.ignored += 1;
            return;
        }
        {
            let a = &mut self.frames[i].answers[k];
            if a.done || a.sent_at.is_none() {
                // A re-sent cached answer, or an answer to a frame never sent.
                self.stats.ignored += 1;
                return;
            }
            if command.is_some() {
                a.command = command;
            }
            if status.is_some() {
                a.status = status;
            }
            if a.command.is_none() || a.status.is_none() {
                return;
            }
            a.done = true;
            a.skipped = false;
        }
        let a = self.frames[i].answers[k];
        let st = a.status.unwrap_or_default();
        self.frames[i].first_answer.get_or_insert(now);
        let c = &mut self.channels[k];
        let answer_us = now
            .saturating_sub(a.sent_at.unwrap_or(now))
            .saturating_sub(u64::from(st.planner_wait_us));
        c.answer_time_max_us = c.answer_time_max_us.max(sat_u32(answer_us));
        c.planner_wait_max_us = c.planner_wait_max_us.max(st.planner_wait_us);
        c.loop_overrun_last = u64::from(st.exec_time_us) > self.cfg.cycle_budget_us;
        if c.loop_overrun_last {
            c.loop_overruns += 1;
        }
        if c.answered.is_none_or(|t| tick > t) {
            c.answered = Some(tick);
            c.last_status = Some(st);
        }
        // Earlier frames this channel never answered are no longer judged:
        // the digest of this answer covers its whole state.
        for f in self.frames.iter_mut() {
            if f.used && f.tick < tick && !f.answers[k].done && f.answers[k].sent_at.is_some() {
                f.answers[k].skipped = true;
            }
        }
        self.update_plan_wait(k);
        self.evaluate_all(now, io);
    }

    /// Votes every frame that can be voted, oldest first, and compares late
    /// answers with the recorded votes.
    fn evaluate_all(&mut self, now: u64, io: &mut impl Io) {
        let mut ticks = [0u64; RING];
        let mut n = 0;
        for f in &self.frames {
            if f.used && !f.finalized {
                ticks[n] = f.tick;
                n += 1;
            }
        }
        let ticks = &mut ticks[..n];
        ticks.sort_unstable();
        for &tick in ticks.iter() {
            let i = slot(tick);
            if self.frames[i].used && self.frames[i].tick == tick && !self.frames[i].finalized {
                self.evaluate(now, i, io);
                if self.halted() {
                    return;
                }
            }
        }
    }

    fn evaluate(&mut self, now: u64, i: usize, io: &mut impl Io) {
        let tick = self.frames[i].tick;
        if let Some(v) = self.frames[i].vote {
            // Late answers against the recorded vote.
            for k in 0..CHANNELS {
                if !self.channels[k].live() {
                    continue;
                }
                if let Some(key) = self.frames[i].answers[k].key() {
                    if key != v.key {
                        self.isolate(now, k, key.fault_against(&v.key), tick, io);
                    }
                }
            }
            self.try_finalize(i);
            return;
        }
        let live = self.live();
        let keys = [
            self.frames[i].answers[0].key(),
            self.frames[i].answers[1].key(),
            self.frames[i].answers[2].key(),
        ];
        let wait_for_all = self.pacing != PacingMode::Realtime;
        match decide(live, keys, wait_for_all) {
            Decision::Wait | Decision::Nothing => {}
            Decision::Forward {
                from,
                result,
                odd,
                provisional,
            } => {
                let Some(cmd) = self.frames[i].answers[from].command else {
                    return;
                };
                let Some(key) = keys[from] else { return };
                io.to_sim(&cmd);
                let f = &mut self.frames[i];
                f.forwarded = cmd;
                f.vote = Some(Voted {
                    key,
                    result,
                    provisional,
                });
                self.stats.vote_latency_max_us = self
                    .stats
                    .vote_latency_max_us
                    .max(now.saturating_sub(f.arrived));
                self.plan_due_voted = key.plan_due_tick;
                if let Some((k, fault)) = odd {
                    self.isolate(now, k, fault, tick, io);
                }
                self.try_finalize(i);
                if (tick / FRAME_TICKS) % 10 == 7 {
                    self.emit_status(io);
                }
            }
        }
    }

    /// Counts a vote once every live channel has answered (or been skipped):
    /// a real-time majority of two becomes UNANIMOUS if the third agrees.
    fn try_finalize(&mut self, i: usize) {
        let f = &self.frames[i];
        let Some(v) = f.vote else { return };
        if f.finalized {
            return;
        }
        let settled = (0..CHANNELS).all(|k| !self.channels[k].live() || f.answers[k].settled());
        if !settled {
            return;
        }
        let mut result = v.result;
        if v.provisional
            && self.live_count() == 3
            && (0..CHANNELS).all(|k| f.answers[k].key() == Some(v.key))
        {
            result = VoteResult::Unanimous;
        }
        self.frames[i].finalized = true;
        self.frames[i].vote = Some(Voted { result, ..v });
        self.count_vote(result);
    }

    fn count_vote(&mut self, result: VoteResult) {
        self.votes = self.votes.wrapping_add(1);
        self.last_vote = result;
        self.stats.results[result as usize] += 1;
        if result == VoteResult::NoMajority {
            self.no_majority_votes = self.no_majority_votes.wrapping_add(1);
        }
    }

    /// The ring slot is needed again: a frame still unsettled by a live
    /// channel this old is an omission (real time only; afap never gets here).
    fn evict(&mut self, now: u64, i: usize, io: &mut impl Io) {
        let tick = self.frames[i].tick;
        for k in 0..CHANNELS {
            let a = self.frames[i].answers[k];
            if self.channels[k].live() && a.sent_at.is_some() && !a.settled() {
                self.isolate(now, k, ChannelFault::Omission, tick, io);
            }
        }
        if let Some(v) = self.frames[i].vote {
            if !self.frames[i].finalized {
                self.frames[i].finalized = true;
                self.count_vote(v.result);
            }
        }
        self.frames[i].used = false;
    }

    // ------------------------------------------------------- stamps, controls

    fn plan_decision(&mut self, now: u64, tick: u64, io: &mut impl Io) {
        self.plan_stamped = tick;
        let live_n = self.live_count();
        let mut ready = [false; CHANNELS];
        for (k, c) in self.channels.iter().enumerate() {
            ready[k] = c.live()
                && c.last_status
                    .is_some_and(|s| s.plan_due_tick == tick && s.plan_ready);
        }
        let ready_n = ready.iter().filter(|r| **r).count();
        // A majority of the live channels: two of three, both of two, one of one.
        let need = if live_n >= 3 { 2 } else { live_n };
        let take = live_n > 0 && ready_n >= need;
        let kind = if take {
            self.stats.stamps_plan_take += 1;
            for k in 0..CHANNELS {
                if self.channels[k].live() && !ready[k] {
                    self.channels[k].plan_wait = Some(tick);
                }
            }
            StampKind::PlanTake
        } else {
            self.stats.stamps_plan_late += 1;
            StampKind::PlanLate
        };
        self.send_stamp(
            now,
            CommandStamp {
                stamp_seq: 0,
                kind,
                plan_due_tick: tick,
                apply_tick: tick,
                command_length: 0,
                command_bytes: [0; MAX_COMMAND_BYTES],
            },
            io,
        );
    }

    fn send_stamp(&mut self, now: u64, mut stamp: CommandStamp, io: &mut impl Io) {
        self.stamp_seq += 1;
        stamp.stamp_seq = self.stamp_seq;
        let meta = PacketMeta {
            seq_count: (self.stamp_seq & 0x3FFF) as u16,
            tick: stamp.apply_tick,
            met_us: met_us(stamp.apply_tick),
        };
        let mut bytes = [0u8; HELD_SIZE];
        let Ok(len) = stamp.encode_into(&meta, &mut bytes) else {
            return;
        };
        io.record(Record::Stamp, &bytes[..len]);
        for k in 0..CHANNELS {
            if self.channels[k].live() {
                let held = Held::new(stamp.stamp_seq, stamp.apply_tick, false, &bytes[..len], now);
                self.hold(now, k, held, io);
            }
        }
    }

    fn hold(&mut self, now: u64, k: usize, held: Held, io: &mut impl Io) {
        match self.channels[k].held.iter_mut().find(|h| h.is_none()) {
            Some(free) => {
                *free = Some(held);
                io.to_replica(k, &held.bytes[..held.len]);
            }
            // A replica with MAX_HELD un-acked stamps is not answering.
            None => {
                let tick = self.last_frame_tick.unwrap_or(self.next_tick);
                self.isolate(now, k, ChannelFault::Omission, tick, io);
            }
        }
    }

    fn on_ack(&mut self, now: u64, k: usize, control: bool, seq: u32, io: &mut impl Io) {
        let c = &mut self.channels[k];
        let mut found = false;
        for h in c.held.iter_mut() {
            if h.is_some_and(|h| h.control == control && h.seq == seq) {
                *h = None;
                found = true;
            }
        }
        if !control {
            c.last_stamp_acked = c.last_stamp_acked.max(seq);
        }
        if !found {
            self.stats.ignored += 1;
        }
        self.flush(now, k, io);
    }

    /// Channel `k` is out: kill it, tell every live replica at the next frame
    /// not yet sent (held until acked), report, and re-vote.
    fn isolate(&mut self, now: u64, k: usize, fault: ChannelFault, tick: u64, io: &mut impl Io) {
        if !self.channels[k].live() {
            return;
        }
        {
            let c = &mut self.channels[k];
            c.state = ChannelState::Isolated;
            c.fault = fault;
            c.isolated_tick = tick;
            c.held = [None; MAX_HELD];
            c.plan_wait = None;
            match fault {
                ChannelFault::Miscompare | ChannelFault::DigestMiscompare => c.miscompares += 1,
                ChannelFault::Omission => c.omissions += 1,
                _ => {}
            }
        }
        io.kill(k);
        let mask = self.isolated_mask();
        let apply = self.next_tick;
        let mut recorded = false;
        // One instruction, one sequence number on every live replica: the replicas hash the
        // last one applied (docs/fdir.md section 5.3), so it must not depend on the channel.
        self.control_seq += 1;
        for j in 0..CHANNELS {
            if !self.channels[j].live() {
                continue;
            }
            let control = ReplicaControl {
                control_seq: self.control_seq,
                channel: channel_id(j),
                role: ReplicaRole::Live,
                live_from_tick: 0,
                isolated_mask: mask,
                isolated_apply_tick: apply,
            };
            let meta = PacketMeta {
                seq_count: (self.control_seq & 0x3FFF) as u16,
                tick: apply,
                met_us: met_us(apply),
            };
            let mut bytes = [0u8; HELD_SIZE];
            let Ok(len) = control.encode_into(&meta, &mut bytes) else {
                continue;
            };
            if !recorded {
                io.record(Record::Control, &bytes[..len]);
                recorded = true;
            }
            let held = Held::new(self.control_seq, apply, true, &bytes[..len], now);
            self.hold(now, j, held, io);
        }
        self.emit_status(io);
        if matches!(self.phase, Phase::Shutdown { .. }) {
            self.check_shutdown(now, false, io);
        }
        self.evaluate_all(now, io);
    }

    fn isolated_mask(&self) -> u8 {
        let mut m = 0u8;
        for (k, c) in self.channels.iter().enumerate() {
            if c.state == ChannelState::Isolated {
                m |= 1 << k;
            }
        }
        m
    }

    /// A PLAN_TAKE waiter is done waiting once it answered the handoff frame
    /// and is back within the lag limit of the leader.
    fn update_plan_wait(&mut self, k: usize) {
        let Some(d) = self.channels[k].plan_wait else {
            return;
        };
        let Some(mine) = self.channels[k].answered else {
            return;
        };
        let leader = self.leader().unwrap_or(mine);
        if mine >= d
            && leader.saturating_sub(mine) <= u64::from(self.cfg.lag_limit_frames) * FRAME_TICKS
        {
            self.channels[k].plan_wait = None;
        }
    }

    fn leader(&self) -> Option<u64> {
        self.channels
            .iter()
            .filter(|c| c.live())
            .filter_map(|c| c.answered)
            .max()
    }

    // ---------------------------------------------------------------- shutdown

    fn on_shutdown(&mut self, now: u64, bytes: &[u8], io: &mut impl Io) {
        match self.phase {
            Phase::Shutdown { .. } => {
                for k in 0..CHANNELS {
                    if self.channels[k].live() && self.channels[k].shutdown_ack.is_none() {
                        io.to_replica(k, &self.shutdown);
                    }
                }
            }
            Phase::Done => {
                if let Some(ack) = self.shutdown_ack {
                    io.to_sim(&ack);
                }
            }
            _ => {
                self.shutdown.copy_from_slice(bytes);
                self.phase = Phase::Shutdown { started: now };
                for (k, c) in self.channels.iter().enumerate() {
                    if c.live() {
                        io.to_replica(k, bytes);
                    }
                }
                self.check_shutdown(now, false, io);
            }
        }
    }

    fn check_shutdown(&mut self, _now: u64, timed_out: bool, io: &mut impl Io) {
        if !matches!(self.phase, Phase::Shutdown { .. }) {
            return;
        }
        let all = self
            .channels
            .iter()
            .all(|c| !c.live() || c.shutdown_ack.is_some());
        if !(all || timed_out) {
            return;
        }
        let ack = self
            .channels
            .iter()
            .filter(|c| c.live())
            .find_map(|c| c.shutdown_ack);
        if let Some(a) = ack {
            io.to_sim(&a);
            self.shutdown_ack = Some(a);
        }
        // Settle the votes still open, then a last status.
        for i in 0..RING {
            if self.frames[i].used && !self.frames[i].finalized {
                if let Some(v) = self.frames[i].vote {
                    self.frames[i].finalized = true;
                    self.count_vote(v.result);
                }
            }
        }
        self.emit_status(io);
        self.phase = Phase::Done;
        self.outcome = Outcome::Finished;
    }

    // ------------------------------------------------------------------ timers

    /// Runs every timer due at `now`: retransmissions of frames, stamps and
    /// controls, the afap omission timeout, the real-time deadlines and lag
    /// limits, and the handshake and shutdown waits.
    pub fn poll(&mut self, now: u64, io: &mut impl Io) {
        if self.halted() {
            return;
        }
        match self.phase {
            Phase::Handshake { started } => {
                if now >= started + self.cfg.omission_timeout_us
                    && self.channels.iter().any(|c| c.hello_ack.is_some())
                {
                    for k in 0..CHANNELS {
                        if self.channels[k].live() && self.channels[k].hello_ack.is_none() {
                            self.isolate(now, k, ChannelFault::Handshake, self.next_tick, io);
                        }
                    }
                    self.check_handshake(io);
                }
                return;
            }
            Phase::Shutdown { started } => {
                if now >= started + self.cfg.shutdown_wait_us {
                    self.check_shutdown(now, true, io);
                }
                return;
            }
            Phase::Flying => {}
            Phase::Idle | Phase::Done => return,
        }
        self.retransmit(now, io);
        self.judge_frames(now, io);
    }

    fn retransmit(&mut self, now: u64, io: &mut impl Io) {
        let every = self.cfg.link_retransmit_us;
        for k in 0..CHANNELS {
            if !self.channels[k].live() {
                continue;
            }
            for h in self.channels[k].held.iter_mut().flatten() {
                if now >= h.last_tx + every {
                    h.last_tx = now;
                    io.to_replica(k, &h.bytes[..h.len]);
                    self.channels[k].retransmissions += 1;
                }
            }
            if let Some((i, due)) = self.frame_retx_due(k) {
                if now >= due {
                    self.frames[i].answers[k].last_tx = now;
                    io.to_replica(k, &self.frames[i].bytes);
                    self.channels[k].retransmissions += 1;
                }
            }
        }
    }

    /// Channel `k`'s oldest frame sent and not answered, and when it is due
    /// again. Not while the replica may be waiting on its planner: a PLAN_TAKE
    /// waiter, or the handoff frame within the planner-wait bound.
    fn frame_retx_due(&self, k: usize) -> Option<(usize, u64)> {
        if self.channels[k].plan_wait.is_some() {
            return None;
        }
        let i = self.oldest_open(k)?;
        let f = &self.frames[i];
        let a = f.answers[k];
        let due = a.last_tx + self.cfg.link_retransmit_us;
        if self.plan_due_voted != 0 && f.tick == self.plan_due_voted {
            let sent = a.sent_at.unwrap_or(a.last_tx);
            return Some((i, due.max(sent + self.cfg.plan_wait_limit_us)));
        }
        Some((i, due))
    }

    fn oldest_open(&self, k: usize) -> Option<usize> {
        let mut best: Option<usize> = None;
        for (i, f) in self.frames.iter().enumerate() {
            let a = &f.answers[k];
            if f.used
                && a.sent_at.is_some()
                && !a.settled()
                && best.is_none_or(|b| f.tick < self.frames[b].tick)
            {
                best = Some(i);
            }
        }
        best
    }

    /// When live channel `k`, not yet answering frame `i`, is out of time:
    /// as fast as possible the omission timeout from the frame's arrival; in
    /// real time the lag limit from the first answer to the frame, or for a
    /// PLAN_TAKE waiter the planner-wait bound from the first answer to the
    /// handoff frame. `None` while no limit runs.
    fn frame_limit(&self, i: usize, k: usize) -> Option<u64> {
        let f = &self.frames[i];
        if !f.used || f.finalized || !self.channels[k].live() || f.answers[k].settled() {
            return None;
        }
        if self.pacing != PacingMode::Realtime {
            return Some(f.arrived + self.cfg.omission_timeout_us);
        }
        let first = f.first_answer?;
        match self.channels[k].plan_wait {
            Some(d) if f.tick >= d => {
                let j = slot(d);
                let from = if self.frames[j].used && self.frames[j].tick == d {
                    self.frames[j].first_answer.unwrap_or(first)
                } else {
                    first
                };
                Some(from + self.cfg.plan_wait_limit_us)
            }
            _ => Some(first + u64::from(self.cfg.lag_limit_frames) * FRAME_US),
        }
    }

    fn judge_frames(&mut self, now: u64, io: &mut impl Io) {
        let realtime = self.pacing == PacingMode::Realtime;
        for i in 0..RING {
            if !self.frames[i].used || self.frames[i].finalized {
                continue;
            }
            let tick = self.frames[i].tick;
            if realtime && !self.frames[i].deadline_judged && now >= self.frames[i].deadline {
                self.frames[i].deadline_judged = true;
                if self.frames[i].vote.is_none() {
                    self.stats.deadline_misses += 1;
                    let any = (0..CHANNELS)
                        .any(|k| self.channels[k].live() && self.frames[i].answers[k].done);
                    if !any {
                        self.host_overruns = self.host_overruns.wrapping_add(1);
                    }
                }
            }
            for k in 0..CHANNELS {
                let Some(limit) = self.frame_limit(i, k) else {
                    continue;
                };
                if now < limit {
                    continue;
                }
                if realtime || self.cfg.injected_hang_mask & (1 << k) != 0 {
                    self.isolate(now, k, ChannelFault::Omission, tick, io);
                } else {
                    self.outcome = Outcome::HostStall { channel: k, tick };
                    return;
                }
            }
        }
    }

    /// The earliest wall time [`Voter::poll`] has something to do, if any.
    pub fn next_timer(&self) -> Option<u64> {
        if self.halted() {
            return None;
        }
        let mut t: Option<u64> = None;
        let mut at = |v: u64| t = Some(t.map_or(v, |x: u64| x.min(v)));
        match self.phase {
            Phase::Handshake { started } => {
                if self.channels.iter().any(|c| c.hello_ack.is_some()) {
                    at(started + self.cfg.omission_timeout_us);
                }
            }
            Phase::Shutdown { started } => at(started + self.cfg.shutdown_wait_us),
            Phase::Flying => {
                let every = self.cfg.link_retransmit_us;
                for (k, c) in self.channels.iter().enumerate() {
                    if !c.live() {
                        continue;
                    }
                    for h in c.held.iter().flatten() {
                        at(h.last_tx + every);
                    }
                    if let Some((_, due)) = self.frame_retx_due(k) {
                        at(due);
                    }
                }
                for i in 0..RING {
                    let f = &self.frames[i];
                    if !f.used || f.finalized {
                        continue;
                    }
                    if self.pacing == PacingMode::Realtime && !f.deadline_judged {
                        at(f.deadline);
                    }
                    for k in 0..CHANNELS {
                        if let Some(limit) = self.frame_limit(i, k) {
                            at(limit);
                        }
                    }
                }
            }
            Phase::Idle | Phase::Done => {}
        }
        t
    }

    // ------------------------------------------------------------------ status

    /// The current `VoterStatus`.
    pub fn voter_status(&self) -> VoterStatus {
        let mut s = VoterStatus::default();
        let leader = self.leader();
        for (k, c) in self.channels.iter().enumerate() {
            s.channel_state[k] = c.state.into();
            s.channel_fault[k] = c.fault.into();
            s.isolated_tick[k] = c.isolated_tick;
            s.miscompares[k] = c.miscompares;
            s.omissions[k] = c.omissions;
            s.retransmissions[k] = c.retransmissions;
            s.rejoins[k] = c.rejoins;
            s.lag_frames[k] = match (c.live(), leader, c.answered) {
                (true, Some(l), Some(a)) => sat_u32(l.saturating_sub(a) / FRAME_TICKS),
                _ => 0,
            };
            s.answer_time_max_us[k] = c.answer_time_max_us;
            s.last_stamp_acked[k] = c.last_stamp_acked;
            s.loop_overruns[k] = c.loop_overruns;
            if c.live() && c.loop_overrun_last {
                s.loop_overrun_mask |= 1 << k;
            }
            s.planner_wait_max_us[k] = c.planner_wait_max_us;
        }
        s.telemetry_channel = self.telemetry_channel.into();
        s.last_vote = self.last_vote.into();
        s.votes = self.votes;
        s.no_majority_votes = self.no_majority_votes;
        s.pacing = self.pacing.into();
        s.host_overruns = self.host_overruns;
        s
    }

    fn emit_status(&mut self, io: &mut impl Io) {
        let tick = self.last_frame_tick.unwrap_or(0);
        let meta = PacketMeta {
            seq_count: self.status_seq & 0x3FFF,
            tick,
            met_us: met_us(tick),
        };
        self.status_seq = self.status_seq.wrapping_add(1) & 0x3FFF;
        let mut buf = [0u8; VoterStatus::PACKET_SIZE];
        if self.voter_status().encode_into(&meta, &mut buf).is_ok() {
            io.to_ground(&buf);
            self.stats.status_sent += 1;
        }
    }
}

#[cfg(test)]
mod tests;
