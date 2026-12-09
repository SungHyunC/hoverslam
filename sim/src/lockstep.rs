//! Lockstep link to flight software over UDP (docs/icd.md, section 6).
//!
//! The simulator is the clock master. [`LockstepLink::connect`] performs the
//! handshake, then the link acts as a [`FlightComputer`]: every
//! `SensorFrame(n)` is sent (after real-time pacing, if enabled) and the call
//! blocks until `ActuatorCommand(n)` arrives, retransmitting the identical
//! datagram every 20 ms, up to 5 times in real-time pacing before declaring
//! fsw dead, up to 99 times (about 2 s) as fast as possible before ending the
//! run as a host stall.
//! [`LockstepLink::shutdown`] ends the run with `SimShutdown`.

use std::io::ErrorKind;
use std::net::{Ipv4Addr, SocketAddr, SocketAddrV4, UdpSocket};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use hs_msgs::{
    decode_any, ActuatorCommand, AnyPacket, FswHelloAck, FswShutdownAck, HandshakeStatus, Message,
    PacingMode, PacketMeta, SensorFrame, ShutdownReason, SimHello, SimShutdown, MAX_DATAGRAM_SIZE,
    PROTOCOL_VERSION, SCHEMA_HASH,
};
use serde::Serialize;

use crate::control::{CycleError, FlightComputer};
use crate::sim::Truth;
use crate::{met_us, FSW_RATE_DIVIDER, PHYSICS_RATE_HZ};

/// Port offsets from `--port-base` (docs/icd.md, section 2).
pub mod port_offset {
    /// fsw lockstep port (receives SimHello, SensorFrame, SimShutdown).
    pub const FSW_LOCKSTEP: u16 = 0;
    /// sim lockstep port (receives FswHelloAck, ActuatorCommand, FswShutdownAck).
    pub const SIM_LOCKSTEP: u16 = 1;
    /// ground truth port (receives TruthState).
    pub const GROUND_TRUTH: u16 = 110;
}

/// Retransmissions of a SensorFrame before fsw is declared dead, as fast as
/// possible: 100 transmissions of 20 ms, the 2 s fsw allows the sim.
pub const AFAP_MAX_RETRANSMITS: u32 = 99;

/// Retransmissions as fast as possible in triplex (`--max-retransmits`): 750
/// transmissions of 20 ms, about 15 s, three times the voter's 5 s omission
/// timeout (docs/fdir.md section 5.4).
pub const TRIPLEX_AFAP_MAX_RETRANSMITS: u32 = 749;

/// Wall-clock pacing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Pacing {
    /// Frame n is not sent before `wall_start + n ms`.
    Realtime,
    /// No sleeping.
    Afap,
}

impl Pacing {
    /// Wire value.
    pub fn wire(self) -> PacingMode {
        match self {
            Self::Realtime => PacingMode::Realtime,
            Self::Afap => PacingMode::AsFastAsPossible,
        }
    }
}

/// Link timing parameters. Defaults are the ICD values; tests shorten them.
#[derive(Debug, Clone)]
pub struct LinkConfig {
    /// Base UDP port.
    pub port_base: u16,
    /// Wall-clock pacing announced in SimHello and applied to frames.
    pub pacing: Pacing,
    /// Run seed, announced in SimHello.
    pub seed: u64,
    /// SimHello repeat interval.
    pub hello_interval: Duration,
    /// Handshake timeout (exit code 3).
    pub handshake_timeout: Duration,
    /// Wait per SensorFrame transmission before retransmitting.
    pub command_timeout: Duration,
    /// Retransmissions of a SensorFrame before fsw is declared dead.
    pub max_retransmits: u32,
    /// SimShutdown repeat interval.
    pub shutdown_interval: Duration,
    /// SimShutdown transmissions at most.
    pub shutdown_attempts: u32,
    /// Operator stop flag (Ctrl-C), polled during the handshake: when set,
    /// [`LockstepLink::connect`] returns [`HandshakeError::Stopped`] within one
    /// hello interval.
    pub stop: Option<Arc<AtomicBool>>,
}

impl LinkConfig {
    /// ICD defaults for `port_base`. As fast as possible, fsw may hold one
    /// cycle's command while its divert planner finishes a plan (the handoff
    /// waits for it, docs/fsw/guidance.md), so fsw is declared dead only after
    /// about 2 s of silence, as fsw itself declares the sim lost (ICD 6.3); in
    /// real time after the last of 5 retransmissions (~120 ms).
    pub fn new(port_base: u16, pacing: Pacing, seed: u64) -> Self {
        Self {
            port_base,
            pacing,
            seed,
            hello_interval: Duration::from_millis(100),
            handshake_timeout: Duration::from_secs(10),
            command_timeout: Duration::from_millis(20),
            max_retransmits: match pacing {
                Pacing::Realtime => 5,
                Pacing::Afap => AFAP_MAX_RETRANSMITS,
            },
            shutdown_interval: Duration::from_millis(100),
            shutdown_attempts: 10,
            stop: None,
        }
    }

    fn addr(&self, offset: u16) -> std::io::Result<SocketAddr> {
        Ok(SocketAddr::V4(SocketAddrV4::new(
            Ipv4Addr::LOCALHOST,
            crate::port(self.port_base, offset)?,
        )))
    }
}

/// Handshake failures.
#[derive(Debug)]
pub enum HandshakeError {
    /// No `FswHelloAck(OK)` within the timeout (exit code 3).
    Timeout(Duration),
    /// fsw refused, or its ack is inconsistent (exit code 5).
    Mismatch(String),
    /// Socket error (exit code 1).
    Io(std::io::Error),
    /// The operator stopped the simulator (Ctrl-C) before fsw answered (exit code 0).
    Stopped,
}

impl std::fmt::Display for HandshakeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Timeout(d) => write!(f, "handshake timeout: no FswHelloAck within {d:?}"),
            Self::Mismatch(m) => write!(f, "interface mismatch: {m}"),
            Self::Io(e) => write!(f, "lockstep socket error: {e}"),
            Self::Stopped => write!(f, "stopped by the operator during the handshake"),
        }
    }
}

impl std::error::Error for HandshakeError {}

/// The median of `v` (the lower middle value of an even count), 0 when empty; sorts `v`.
fn median(v: &mut [u32]) -> u64 {
    if v.is_empty() {
        return 0;
    }
    v.sort_unstable();
    u64::from(v[(v.len() - 1) / 2])
}

/// The 99th percentile of sorted `v` (the smallest value at or above 99 % of them), 0 when empty.
fn p99_sorted(v: &[u32]) -> u64 {
    if v.is_empty() {
        return 0;
    }
    u64::from(v[(v.len() * 99).div_ceil(100) - 1])
}

/// A round trip above this counts in `LinkStats::round_trips_over_2ms` [us].
const SLOW_ROUND_TRIP_US: u64 = 2000;

/// Link statistics for the run summary.
#[derive(Debug, Clone, Copy, Default, Serialize)]
pub struct LinkStats {
    /// SensorFrames sent (first transmissions).
    pub frames_sent: u64,
    /// SensorFrame retransmissions.
    pub retransmissions: u64,
    /// ActuatorCommands accepted.
    pub commands_received: u64,
    /// Datagrams that failed to decode.
    pub decode_errors: u64,
    /// Valid packets dropped (wrong tick, unexpected type).
    pub dropped_packets: u64,
    /// Real time only: commands that arrived after the frame deadline.
    pub deadline_misses: u64,
    /// Largest SensorFrame-to-ActuatorCommand round trip [us].
    pub max_round_trip_us: u64,
    /// Mean round trip [us].
    pub mean_round_trip_us: f64,
    /// Median round trip [us], set by `LockstepLink::shutdown` (0 before).
    pub median_round_trip_us: u64,
    /// 99th-percentile round trip [us], set by `LockstepLink::shutdown` (0 before).
    pub p99_round_trip_us: u64,
    /// Round trips longer than 2 ms.
    pub round_trips_over_2ms: u64,
    /// SimHello transmissions.
    pub hellos_sent: u64,
    #[serde(skip)]
    round_trip_sum_us: u64,
}

/// What fsw reported at shutdown.
#[derive(Debug, Clone, Copy, Serialize)]
pub struct FswReport {
    /// GNC cycles executed.
    pub cycles_completed: u64,
    /// Worst GNC execution time [us].
    pub exec_time_max_us: u32,
    /// Cycles over budget.
    pub overruns: u32,
}

/// Per-APID CCSDS sequence counters.
#[derive(Debug, Default)]
struct SeqCounters {
    hello: u16,
    frame: u16,
    shutdown: u16,
}

/// Returns the counter value and advances it (14-bit CCSDS sequence count).
pub fn next(c: &mut u16) -> u16 {
    let v = *c;
    *c = (*c + 1) & hs_msgs::wire::SEQ_COUNT_MASK;
    v
}

/// Encodes `SensorFrame(tick)` with sequence count `seq`: the bytes the link
/// sends, and the bytes `hs-sim --record-sensors` logs.
pub fn encode_sensor_frame(
    seq: u16,
    tick: u64,
    frame: &SensorFrame,
) -> [u8; SensorFrame::PACKET_SIZE] {
    frame.encode(&meta(seq, tick))
}

fn meta(seq: u16, tick: u64) -> PacketMeta {
    PacketMeta {
        seq_count: seq,
        tick,
        met_us: met_us(tick),
    }
}

/// The sim side of the lockstep link.
#[derive(Debug)]
pub struct LockstepLink {
    cfg: LinkConfig,
    socket: UdpSocket,
    fsw: SocketAddr,
    seq: SeqCounters,
    wall_start: Option<Instant>,
    /// Every accepted command's round trip [us], for the median.
    round_trips: Vec<u32>,
    /// Statistics.
    pub stats: LinkStats,
}

impl LockstepLink {
    /// Binds the sim port and performs the handshake.
    pub fn connect(cfg: LinkConfig) -> Result<Self, HandshakeError> {
        // Every ICD port of this base must exist, not only the two used here.
        crate::port(cfg.port_base, crate::MAX_PORT_OFFSET).map_err(HandshakeError::Io)?;
        let sim_addr = cfg
            .addr(port_offset::SIM_LOCKSTEP)
            .map_err(HandshakeError::Io)?;
        let fsw = cfg
            .addr(port_offset::FSW_LOCKSTEP)
            .map_err(HandshakeError::Io)?;
        let socket = UdpSocket::bind(sim_addr).map_err(HandshakeError::Io)?;
        let mut link = Self {
            cfg,
            socket,
            fsw,
            seq: SeqCounters::default(),
            wall_start: None,
            round_trips: Vec::new(),
            stats: LinkStats::default(),
        };
        link.handshake()?;
        Ok(link)
    }

    /// Local address of the sim socket.
    pub fn local_addr(&self) -> std::io::Result<SocketAddr> {
        self.socket.local_addr()
    }

    fn send(&self, bytes: &[u8]) -> std::io::Result<()> {
        match self.socket.send_to(bytes, self.fsw) {
            Ok(_) => Ok(()),
            // Loopback with nobody listening yet (ICMP port unreachable on
            // Linux surfaces on the next call): not an error for a datagram link.
            Err(e) if e.kind() == ErrorKind::ConnectionRefused => Ok(()),
            Err(e) => Err(e),
        }
    }

    /// Receives one datagram until `deadline`; `None` on timeout.
    fn recv_until(&mut self, deadline: Instant, buf: &mut [u8]) -> std::io::Result<Option<usize>> {
        loop {
            let now = Instant::now();
            if now >= deadline {
                return Ok(None);
            }
            self.socket.set_read_timeout(Some(deadline - now))?;
            match self.socket.recv_from(buf) {
                Ok((n, _)) => return Ok(Some(n)),
                Err(e) => match e.kind() {
                    ErrorKind::WouldBlock | ErrorKind::TimedOut => return Ok(None),
                    // ICMP port unreachable from an earlier send (peer not up yet).
                    ErrorKind::ConnectionRefused | ErrorKind::Interrupted => continue,
                    _ => return Err(e),
                },
            }
        }
    }

    fn handshake(&mut self) -> Result<(), HandshakeError> {
        let hello = SimHello {
            protocol_version: PROTOCOL_VERSION,
            schema_hash: SCHEMA_HASH,
            physics_rate_hz: PHYSICS_RATE_HZ,
            fsw_rate_divider: FSW_RATE_DIVIDER,
            pacing: self.cfg.pacing.wire(),
            seed: self.cfg.seed,
            start_tick: 0,
        };
        let bytes = hello.encode(&meta(next(&mut self.seq.hello), 0));
        let start = Instant::now();
        let give_up = start + self.cfg.handshake_timeout;
        let mut buf = [0u8; MAX_DATAGRAM_SIZE];
        loop {
            let now = Instant::now();
            if self
                .cfg
                .stop
                .as_ref()
                .is_some_and(|s| s.load(Ordering::Relaxed))
            {
                return Err(HandshakeError::Stopped);
            }
            if now >= give_up {
                return Err(HandshakeError::Timeout(self.cfg.handshake_timeout));
            }
            self.send(&bytes).map_err(HandshakeError::Io)?;
            self.stats.hellos_sent += 1;
            let resend_at = (now + self.cfg.hello_interval).min(give_up);
            while let Some(n) = self
                .recv_until(resend_at, &mut buf)
                .map_err(HandshakeError::Io)?
            {
                match decode_any(&buf[..n]) {
                    Ok((AnyPacket::FswHelloAck(ack), _)) => return Self::check_ack(&ack),
                    Ok(_) => self.stats.dropped_packets += 1,
                    Err(_) => self.stats.decode_errors += 1,
                }
            }
        }
    }

    fn check_ack(ack: &FswHelloAck) -> Result<(), HandshakeError> {
        if ack.status != HandshakeStatus::Ok {
            return Err(HandshakeError::Mismatch(format!(
                "fsw refused the handshake with {:?} (fsw protocol {}, schema {:#018X}; \
                 sim protocol {PROTOCOL_VERSION}, schema {SCHEMA_HASH:#018X})",
                ack.status, ack.protocol_version, ack.schema_hash
            )));
        }
        if ack.protocol_version != PROTOCOL_VERSION || ack.schema_hash != SCHEMA_HASH {
            return Err(HandshakeError::Mismatch(format!(
                "fsw acked OK but reports protocol {} / schema {:#018X}; \
                 sim has protocol {PROTOCOL_VERSION} / schema {SCHEMA_HASH:#018X}",
                ack.protocol_version, ack.schema_hash
            )));
        }
        Ok(())
    }

    fn pace(&mut self, tick: u64) -> Instant {
        let start = *self.wall_start.get_or_insert_with(Instant::now);
        let due = start + Duration::from_micros(met_us(tick));
        if self.cfg.pacing == Pacing::Realtime {
            let now = Instant::now();
            if due > now {
                std::thread::sleep(due - now);
            }
        }
        due
    }

    /// Sends `SensorFrame(tick)` and waits for `ActuatorCommand(tick)`.
    pub fn exchange(
        &mut self,
        tick: u64,
        frame: &SensorFrame,
    ) -> Result<ActuatorCommand, CycleError> {
        let due = self.pace(tick);
        let bytes = encode_sensor_frame(next(&mut self.seq.frame), tick, frame);
        let sent_at = Instant::now();
        self.stats.frames_sent += 1;
        let mut buf = [0u8; MAX_DATAGRAM_SIZE];
        for attempt in 0..=self.cfg.max_retransmits {
            if attempt > 0 {
                self.stats.retransmissions += 1;
            }
            self.send(&bytes).map_err(CycleError::Io)?;
            let deadline = Instant::now() + self.cfg.command_timeout;
            while let Some(n) = self
                .recv_until(deadline, &mut buf)
                .map_err(CycleError::Io)?
            {
                match decode_any(&buf[..n]) {
                    Ok((AnyPacket::ActuatorCommand(cmd), m)) if m.tick == tick => {
                        let now = Instant::now();
                        let rtt = (now - sent_at).as_micros() as u64;
                        let s = &mut self.stats;
                        s.commands_received += 1;
                        s.round_trip_sum_us += rtt;
                        s.max_round_trip_us = s.max_round_trip_us.max(rtt);
                        if rtt > SLOW_ROUND_TRIP_US {
                            s.round_trips_over_2ms += 1;
                        }
                        s.mean_round_trip_us =
                            s.round_trip_sum_us as f64 / s.commands_received as f64;
                        self.round_trips
                            .push(u32::try_from(rtt).unwrap_or(u32::MAX));
                        let frame_deadline =
                            due + Duration::from_micros(met_us(u64::from(FSW_RATE_DIVIDER)));
                        if self.cfg.pacing == Pacing::Realtime && now > frame_deadline {
                            s.deadline_misses += 1;
                        }
                        return Ok(cmd);
                    }
                    Ok(_) => self.stats.dropped_packets += 1,
                    Err(_) => self.stats.decode_errors += 1,
                }
            }
        }
        if self.cfg.pacing == Pacing::Afap {
            // No deadline to miss in afap: the stall belongs to the host, not the flight.
            let waited_ms = u64::try_from(sent_at.elapsed().as_millis()).unwrap_or(u64::MAX);
            return Err(CycleError::HostStall { tick, waited_ms });
        }
        Err(CycleError::FswTimeout { tick })
    }

    /// Sends `SimShutdown(reason, final_tick)` until fsw acks (at most
    /// `shutdown_attempts` times). Returns fsw's report if it acked.
    pub fn shutdown(&mut self, reason: ShutdownReason, final_tick: u64) -> Option<FswReport> {
        self.stats.median_round_trip_us = median(&mut self.round_trips);
        self.stats.p99_round_trip_us = p99_sorted(&self.round_trips);
        let msg = SimShutdown { reason, final_tick };
        let bytes = msg.encode(&meta(next(&mut self.seq.shutdown), final_tick));
        let mut buf = [0u8; MAX_DATAGRAM_SIZE];
        for _ in 0..self.cfg.shutdown_attempts {
            if self.send(&bytes).is_err() {
                return None;
            }
            let deadline = Instant::now() + self.cfg.shutdown_interval;
            while let Ok(Some(n)) = self.recv_until(deadline, &mut buf) {
                match decode_any(&buf[..n]) {
                    Ok((AnyPacket::FswShutdownAck(a), _)) => return Some(report(&a)),
                    Ok(_) => self.stats.dropped_packets += 1,
                    Err(_) => self.stats.decode_errors += 1,
                }
            }
        }
        None
    }
}

fn report(a: &FswShutdownAck) -> FswReport {
    FswReport {
        cycles_completed: a.cycles_completed,
        exec_time_max_us: a.exec_time_max_us,
        overruns: a.overruns,
    }
}

impl FlightComputer for LockstepLink {
    fn cycle(&mut self, frame: &SensorFrame, truth: &Truth) -> Result<ActuatorCommand, CycleError> {
        self.exchange(truth.tick, frame)
    }
}

/// Fire-and-forget `TruthState` sender to the ground station.
#[derive(Debug)]
pub struct TruthSender {
    socket: UdpSocket,
    dest: SocketAddr,
    seq: u16,
    /// Datagrams that could not be sent (ignored otherwise).
    pub send_errors: u64,
}

impl TruthSender {
    /// Sender to `port_base + 110` on loopback.
    pub fn new(port_base: u16) -> std::io::Result<Self> {
        let socket = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, 0))?;
        let dest = SocketAddr::V4(SocketAddrV4::new(
            Ipv4Addr::LOCALHOST,
            crate::port(port_base, port_offset::GROUND_TRUTH)?,
        ));
        Ok(Self {
            socket,
            dest,
            seq: 0,
            send_errors: 0,
        })
    }

    /// Sends the truth at `truth.tick`.
    pub fn send(&mut self, truth: &Truth) {
        let bytes = truth
            .to_packet()
            .encode(&meta(next(&mut self.seq), truth.tick));
        if self.socket.send_to(&bytes, self.dest).is_err() {
            self.send_errors += 1;
        }
    }
}

/// Encodes an `ActuatorCommand` answering `SensorFrame(tick)` (mock fsw, tests).
pub fn encode_command(
    cmd: &ActuatorCommand,
    seq: u16,
    tick: u64,
) -> [u8; ActuatorCommand::PACKET_SIZE] {
    cmd.encode(&meta(seq, tick))
}

#[cfg(test)]
mod median_tests {
    #[test]
    fn median_of_round_trips() {
        assert_eq!(super::median(&mut []), 0);
        assert_eq!(super::median(&mut [5]), 5);
        assert_eq!(super::median(&mut [9, 1, 5]), 5);
        assert_eq!(super::median(&mut [4, 1, 3, 2]), 2);
        assert_eq!(super::p99_sorted(&[]), 0);
        assert_eq!(super::p99_sorted(&[7]), 7);
        let v: Vec<u32> = (1..=200).collect();
        assert_eq!(super::p99_sorted(&v), 198);
    }
}
