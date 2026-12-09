//! Command uplink: sequence numbers, ack/nack matching, timeout and retry
//! (docs/icd.md, section 8.2).
//!
//! [`CommandManager`] is sans-IO. The caller passes in the current time
//! (offset since station start), sends the packet bytes it returns, and feeds
//! it telemetry. Policy:
//!
//! * the session's first `cmd_seq` is `TelemetryState.last_cmd_seq + 1` from
//!   the first telemetry received; commands before that are refused;
//! * each new command gets the next `cmd_seq` and the next CCSDS sequence
//!   count; retransmissions resend the identical bytes;
//! * no `CMD_ACK` / `CMD_NACK` (source `UPLINK`) within the ack timeout
//!   (500 ms) -> retransmit, up to 3 times; after the last retransmission
//!   times out the command is reported `TIMED_OUT`;
//! * one command is outstanding at a time (fsw re-acks only its last
//!   processed `cmd_seq`), so another is refused with `BUSY`; ABORT pre-empts
//!   the outstanding command, which becomes `SUPERSEDED`;
//! * a `STALE_SEQUENCE` answer to a retransmission is `UNKNOWN` (outcome lost),
//!   not a nack;
//! * a timed-out command is marked confirmed only if telemetry showed
//!   `last_cmd_seq == cmd_seq` (the ack event itself was lost).

use std::time::Duration;

use hs_msgs::{
    Command, CommandOpcode, CommandSource, EventKind, Message, PacketMeta, TelemetryEvent,
    TelemetryState,
};
use serde::{Deserialize, Serialize};

use crate::view::nack_detail;

/// Size of an encoded `Command` packet.
pub const COMMAND_PACKET_SIZE: usize = Command::PACKET_SIZE;

/// Encoded `Command` packet.
pub type CommandPacket = [u8; COMMAND_PACKET_SIZE];

/// LAUNCH target altitude range, m (docs/icd.md, section 8.1).
pub const TARGET_ALTITUDE_RANGE_M: (f32, f32) = (1.0, 50.0);
/// LAUNCH hover duration range, s.
pub const HOVER_DURATION_RANGE_S: (f32, f32) = (0.0, 60.0);

/// Timeout and retry policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RetryPolicy {
    /// Wait this long for an ack or nack before retransmitting.
    pub ack_timeout: Duration,
    /// Retransmissions after the first transmission.
    pub max_retransmissions: u32,
}

impl Default for RetryPolicy {
    /// The ICD policy: 500 ms, 3 retransmissions.
    fn default() -> Self {
        Self {
            ack_timeout: Duration::from_millis(500),
            max_retransmissions: 3,
        }
    }
}

/// An operator command before it gets a sequence number.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CommandRequest {
    /// Opcode name: NOOP, ARM, DISARM, LAUNCH, ABORT or LAND_AT.
    #[serde(with = "opcode_name")]
    pub opcode: CommandOpcode,
    /// LAUNCH: target altitude in m; must be 0 otherwise.
    #[serde(default)]
    pub target_altitude_m: f32,
    /// LAUNCH: hover duration in s; must be 0 otherwise.
    #[serde(default)]
    pub hover_duration_s: f32,
    /// LAND_AT: target pad id (1..=255, config/site.toml); must be 0 otherwise.
    #[serde(default)]
    pub pad_id: u8,
}

impl CommandRequest {
    /// A command without arguments.
    pub fn simple(opcode: CommandOpcode) -> Self {
        Self {
            opcode,
            target_altitude_m: 0.0,
            hover_duration_s: 0.0,
            pad_id: 0,
        }
    }

    /// A LAND_AT command.
    pub fn land_at(pad_id: u8) -> Self {
        Self {
            pad_id,
            ..Self::simple(CommandOpcode::LandAt)
        }
    }

    /// A LAUNCH command.
    pub fn launch(target_altitude_m: f32, hover_duration_s: f32) -> Self {
        Self {
            opcode: CommandOpcode::Launch,
            target_altitude_m,
            hover_duration_s,
            pad_id: 0,
        }
    }

    /// Checks the arguments against the ICD before anything is sent.
    pub fn validate(&self) -> Result<(), CommandError> {
        let in_range = |v: f32, (lo, hi): (f32, f32)| v.is_finite() && v >= lo && v <= hi;
        if self.opcode == CommandOpcode::Launch {
            if !in_range(self.target_altitude_m, TARGET_ALTITUDE_RANGE_M) {
                return Err(CommandError::BadArgument(format!(
                    "target_altitude_m {} outside [{}, {}]",
                    self.target_altitude_m, TARGET_ALTITUDE_RANGE_M.0, TARGET_ALTITUDE_RANGE_M.1
                )));
            }
            if !in_range(self.hover_duration_s, HOVER_DURATION_RANGE_S) {
                return Err(CommandError::BadArgument(format!(
                    "hover_duration_s {} outside [{}, {}]",
                    self.hover_duration_s, HOVER_DURATION_RANGE_S.0, HOVER_DURATION_RANGE_S.1
                )));
            }
        } else if self.target_altitude_m != 0.0 || self.hover_duration_s != 0.0 {
            return Err(CommandError::BadArgument(format!(
                "{} takes no altitude or hover duration",
                self.opcode
            )));
        }
        if self.opcode == CommandOpcode::LandAt {
            if self.pad_id == 0 {
                return Err(CommandError::BadArgument(
                    "LAND_AT needs a pad_id (1..255)".into(),
                ));
            }
        } else if self.pad_id != 0 {
            return Err(CommandError::BadArgument(format!(
                "{} takes no pad_id",
                self.opcode
            )));
        }
        Ok(())
    }
}

/// Opcode by ICD name (`"ARM"`), case-insensitive on input.
pub fn parse_opcode(s: &str) -> Option<CommandOpcode> {
    CommandOpcode::ALL
        .into_iter()
        .find(|o| o.name().eq_ignore_ascii_case(s))
}

mod opcode_name {
    use hs_msgs::CommandOpcode;
    use serde::{Deserialize, Deserializer, Serializer};

    pub fn serialize<S: Serializer>(o: &CommandOpcode, s: S) -> Result<S::Ok, S::Error> {
        s.serialize_str(o.name())
    }

    pub fn deserialize<'de, D: Deserializer<'de>>(d: D) -> Result<CommandOpcode, D::Error> {
        let s = String::deserialize(d)?;
        super::parse_opcode(&s)
            .ok_or_else(|| serde::de::Error::custom(format!("unknown opcode {s:?}")))
    }
}

/// Why a command was refused before uplink.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
#[serde(tag = "error", content = "detail", rename_all = "SCREAMING_SNAKE_CASE")]
pub enum CommandError {
    /// No `TelemetryState` yet, so the session's first `cmd_seq` is unknown.
    NoTelemetry,
    /// Argument out of range or not zero.
    BadArgument(String),
    /// Uplink is disabled (replay or headless recording).
    UplinkDisabled,
    /// Another command (this `cmd_seq`) is still waiting for its ack. Only
    /// ABORT may pre-empt it.
    Busy(u32),
}

impl std::fmt::Display for CommandError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NoTelemetry => f.write_str("no telemetry yet; cmd_seq unknown"),
            Self::BadArgument(s) => write!(f, "bad argument: {s}"),
            Self::UplinkDisabled => f.write_str("uplink disabled in this mode"),
            Self::Busy(seq) => write!(
                f,
                "command #{seq} is still awaiting its ack (only ABORT may pre-empt it)"
            ),
        }
    }
}

impl std::error::Error for CommandError {}

/// Where a command stands.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum CommandStatus {
    /// Sent, waiting for an ack or nack.
    Pending,
    /// fsw accepted it.
    Acked,
    /// fsw rejected it (see `nack_reason`).
    Nacked,
    /// No ack or nack after all retransmissions.
    TimedOut,
    /// Pre-empted by an ABORT before its ack arrived. fsw may or may not
    /// have executed it; a late ack or nack still updates the record.
    Superseded,
    /// fsw answered a retransmission with `STALE_SEQUENCE`: the original was
    /// processed (or overtaken) but its outcome was lost. Check the mode.
    Unknown,
}

impl CommandStatus {
    /// Whether the command is finished.
    pub fn is_final(self) -> bool {
        self != Self::Pending
    }
}

/// One command's history, as shown on the dashboard and written to the log.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct CommandRecord {
    /// Command sequence number.
    pub cmd_seq: u32,
    /// Opcode name.
    pub opcode: &'static str,
    /// LAUNCH target altitude (base above pad), m.
    pub target_altitude_m: f32,
    /// LAUNCH hover duration, s.
    pub hover_duration_s: f32,
    /// LAND_AT target pad (0 for other opcodes).
    pub pad_id: u8,
    /// Status.
    pub status: CommandStatus,
    /// Transmissions so far (1 + retransmissions).
    pub transmissions: u32,
    /// Submission time, seconds since start.
    pub submitted_s: f64,
    /// Completion time, seconds since start.
    pub completed_s: Option<f64>,
    /// Round trip from first transmission to ack/nack, ms.
    pub latency_ms: Option<f64>,
    /// NACK reason name.
    pub nack_reason: Option<String>,
    /// What the nack's `value` says about the reason (docs/icd.md section
    /// 7.1): the active faults, the guidance reasons, the readiness check,
    /// the distance from the pad. `None` for a reason without a detail.
    pub nack_detail: Option<String>,
    /// MET of the ack/nack event, s.
    pub ack_met_s: Option<f64>,
    /// For timed-out commands: telemetry showed `last_cmd_seq == cmd_seq`, so
    /// fsw processed it and only the ack event was lost.
    pub confirmed_by_telemetry: bool,
}

#[derive(Debug)]
struct InFlight {
    packet: CommandPacket,
    last_sent: Duration,
    /// Telemetry showed `last_cmd_seq == cmd_seq` while in flight.
    processed_seen: bool,
    record: CommandRecord,
}

/// Uplink state machine. At most one command is outstanding at a time:
/// fsw re-acks a retransmission only if its `cmd_seq` is the last one it
/// processed (docs/icd.md section 8.2), so a second command in flight would
/// turn a retransmitted, already executed command into a `STALE_SEQUENCE`
/// nack. ABORT may pre-empt the outstanding command.
#[derive(Debug)]
pub struct CommandManager {
    policy: RetryPolicy,
    next_cmd_seq: Option<u32>,
    next_packet_seq: u16,
    latest_tick: u64,
    latest_met_us: u64,
    in_flight: Option<InFlight>,
    history: Vec<CommandRecord>,
    /// The loaded site (name and pad ids), if any: LAND_AT to another pad is
    /// refused before uplink.
    site: Option<(String, Vec<u8>)>,
}

/// What the caller must do after [`CommandManager::poll`].
#[derive(Debug, Default)]
pub struct PollResult {
    /// Packets to (re)transmit now.
    pub transmit: Vec<CommandPacket>,
    /// Records that changed.
    pub updated: Vec<CommandRecord>,
}

/// Result of a successful [`CommandManager::submit`].
#[derive(Debug)]
pub struct Submitted {
    /// The new command's record.
    pub record: CommandRecord,
    /// Packet to send now.
    pub packet: CommandPacket,
    /// The command an ABORT pre-empted, now `SUPERSEDED`.
    pub superseded: Option<CommandRecord>,
}

impl CommandManager {
    /// Manager with the given policy.
    pub fn new(policy: RetryPolicy) -> Self {
        Self {
            policy,
            next_cmd_seq: None,
            next_packet_seq: 0,
            latest_tick: 0,
            latest_met_us: 0,
            in_flight: None,
            history: Vec::new(),
            site: None,
        }
    }

    /// Checks LAND_AT pads against `site` before uplink. fsw would nack an
    /// unknown pad `UNKNOWN_PAD` anyway, but only after the command took the
    /// single command slot and a round trip, possibly mid-divert.
    #[must_use]
    pub fn with_site(mut self, site: &hs_site::SiteConfig) -> Self {
        self.site = Some((
            site.site.name.clone(),
            site.pads.iter().map(|p| p.id).collect(),
        ));
        self
    }

    /// The `cmd_seq` the next command will get, once known.
    pub fn next_cmd_seq(&self) -> Option<u32> {
        self.next_cmd_seq
    }

    /// Finished commands, oldest first.
    pub fn history(&self) -> &[CommandRecord] {
        &self.history
    }

    /// The command awaiting its ack, if any.
    pub fn pending(&self) -> Option<&CommandRecord> {
        self.in_flight.as_ref().map(|f| &f.record)
    }

    /// Feeds a `TelemetryState`. Returns records that changed (timed-out
    /// commands confirmed by `last_cmd_seq`).
    pub fn on_state(&mut self, s: &TelemetryState, meta: &PacketMeta) -> Vec<CommandRecord> {
        self.latest_tick = meta.tick;
        self.latest_met_us = meta.met_us;
        let floor = s.last_cmd_seq.wrapping_add(1);
        // Start the session, or skip past numbers fsw already processed (for
        // example from another ground session) so they are not nacked as stale.
        if self.next_cmd_seq.is_none_or(|n| n < floor) {
            self.next_cmd_seq = Some(floor);
        }
        if let Some(f) = self.in_flight.as_mut() {
            if s.last_cmd_seq == f.record.cmd_seq {
                f.processed_seen = true;
            }
        }
        // Only exact equality proves fsw processed that command: a higher
        // value can come from a later command while this one was dropped.
        let mut changed = Vec::new();
        if let Some(r) = self.history.last_mut() {
            if r.status == CommandStatus::TimedOut
                && !r.confirmed_by_telemetry
                && s.last_cmd_seq == r.cmd_seq
            {
                r.confirmed_by_telemetry = true;
                changed.push(r.clone());
            }
        }
        changed
    }

    /// Assigns a sequence number and returns the packet to send now. Refused
    /// with [`CommandError::Busy`] while another command is outstanding,
    /// unless this is an ABORT, which pre-empts it.
    pub fn submit(
        &mut self,
        req: CommandRequest,
        now: Duration,
    ) -> Result<Submitted, CommandError> {
        req.validate()?;
        if let (CommandOpcode::LandAt, Some((name, pads))) = (req.opcode, &self.site) {
            if !pads.contains(&req.pad_id) {
                let list: Vec<String> = pads.iter().map(u8::to_string).collect();
                return Err(CommandError::BadArgument(format!(
                    "pad {} is not in site {name} (pads {})",
                    req.pad_id,
                    list.join(", ")
                )));
            }
        }
        let cmd_seq = self.next_cmd_seq.ok_or(CommandError::NoTelemetry)?;
        let mut superseded = None;
        if let Some(f) = &self.in_flight {
            if req.opcode != CommandOpcode::Abort {
                return Err(CommandError::Busy(f.record.cmd_seq));
            }
            if let Some(mut f) = self.in_flight.take() {
                f.record.status = CommandStatus::Superseded;
                f.record.completed_s = Some(now.as_secs_f64());
                self.history.push(f.record.clone());
                superseded = Some(f.record);
            }
        }
        self.next_cmd_seq = Some(cmd_seq.wrapping_add(1));
        let cmd = Command {
            cmd_seq,
            opcode: req.opcode,
            target_altitude_m: req.target_altitude_m,
            hover_duration_s: req.hover_duration_s,
            pad_id: req.pad_id,
        };
        let meta = PacketMeta {
            seq_count: self.next_packet_seq,
            tick: self.latest_tick,
            met_us: self.latest_met_us,
        };
        self.next_packet_seq = (self.next_packet_seq + 1) & 0x3FFF;
        let packet = cmd.encode(&meta);
        let record = CommandRecord {
            cmd_seq,
            opcode: req.opcode.name(),
            target_altitude_m: req.target_altitude_m,
            hover_duration_s: req.hover_duration_s,
            pad_id: req.pad_id,
            status: CommandStatus::Pending,
            transmissions: 1,
            submitted_s: now.as_secs_f64(),
            completed_s: None,
            latency_ms: None,
            nack_reason: None,
            nack_detail: None,
            ack_met_s: None,
            confirmed_by_telemetry: false,
        };
        self.in_flight = Some(InFlight {
            packet,
            last_sent: now,
            processed_seen: false,
            record: record.clone(),
        });
        Ok(Submitted {
            record,
            packet,
            superseded,
        })
    }

    /// Feeds a `TelemetryEvent`. Returns the updated record if it answers
    /// the outstanding uplink command, or late-answers a superseded one.
    /// Duplicate acks (after a retransmission) and sequence-file commands
    /// are ignored.
    pub fn on_event(
        &mut self,
        e: &TelemetryEvent,
        meta: &PacketMeta,
        now: Duration,
    ) -> Option<CommandRecord> {
        if !matches!(e.kind.known(), Some(EventKind::CmdAck | EventKind::CmdNack))
            || e.cmd_source != CommandSource::Uplink
        {
            return None;
        }
        let ack_met_s = meta.met_us as f64 * 1e-6;
        if self
            .in_flight
            .as_ref()
            .is_some_and(|f| f.record.cmd_seq == e.cmd_seq)
        {
            let mut f = self.in_flight.take()?;
            let r = &mut f.record;
            if e.cmd_opcode.name() != Some(r.opcode) {
                tracing::warn!(
                    "ack for #{} echoes opcode {} but {} was sent",
                    r.cmd_seq,
                    e.cmd_opcode,
                    r.opcode
                );
            }
            match e.kind.known() {
                Some(EventKind::CmdAck) => r.status = CommandStatus::Acked,
                // A retransmission answered as stale: the original was
                // processed or overtaken, but its answer was lost.
                _ if e.nack_reason == hs_msgs::NackReason::StaleSequence && r.transmissions > 1 => {
                    r.status = CommandStatus::Unknown;
                    r.nack_reason = Some(e.nack_reason.to_string());
                }
                _ => {
                    r.status = CommandStatus::Nacked;
                    r.nack_reason = Some(e.nack_reason.to_string());
                    r.nack_detail = nack_detail(e.nack_reason, e.value);
                }
            }
            r.completed_s = Some(now.as_secs_f64());
            r.latency_ms = Some((now.as_secs_f64() - r.submitted_s) * 1e3);
            r.ack_met_s = Some(ack_met_s);
            self.history.push(f.record.clone());
            return Some(f.record);
        }
        // A late answer to a command an ABORT pre-empted.
        let r = self
            .history
            .iter_mut()
            .rev()
            .find(|r| r.cmd_seq == e.cmd_seq && r.status == CommandStatus::Superseded)?;
        if e.kind == EventKind::CmdAck {
            r.status = CommandStatus::Acked;
        } else {
            r.status = CommandStatus::Nacked;
            r.nack_reason = Some(e.nack_reason.to_string());
            r.nack_detail = nack_detail(e.nack_reason, e.value);
        }
        r.ack_met_s = Some(ack_met_s);
        r.latency_ms = Some((now.as_secs_f64() - r.submitted_s) * 1e3);
        Some(r.clone())
    }

    /// Advances timers to `now`: retransmissions and timeouts.
    pub fn poll(&mut self, now: Duration) -> PollResult {
        let mut out = PollResult::default();
        let Some(f) = self.in_flight.as_mut() else {
            return out;
        };
        if now.saturating_sub(f.last_sent) < self.policy.ack_timeout {
            return out;
        }
        if f.record.transmissions <= self.policy.max_retransmissions {
            f.record.transmissions += 1;
            f.last_sent = now;
            out.transmit.push(f.packet);
            out.updated.push(f.record.clone());
        } else if let Some(mut f) = self.in_flight.take() {
            f.record.status = CommandStatus::TimedOut;
            f.record.completed_s = Some(now.as_secs_f64());
            f.record.confirmed_by_telemetry = f.processed_seen;
            self.history.push(f.record.clone());
            out.updated.push(f.record);
        }
        out
    }
}

impl Default for CommandManager {
    fn default() -> Self {
        Self::new(RetryPolicy::default())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hs_msgs::NackReason;

    fn ms(v: u64) -> Duration {
        Duration::from_millis(v)
    }

    fn state(last_cmd_seq: u32) -> TelemetryState {
        TelemetryState {
            last_cmd_seq,
            ..Default::default()
        }
    }

    fn started(last_cmd_seq: u32) -> CommandManager {
        let mut m = CommandManager::default();
        m.on_state(
            &state(last_cmd_seq),
            &PacketMeta {
                seq_count: 0,
                tick: 1234,
                met_us: 1_234_000,
            },
        );
        m
    }

    fn reply(kind: EventKind, cmd_seq: u32, reason: NackReason) -> TelemetryEvent {
        TelemetryEvent {
            kind: kind.into(),
            cmd_seq,
            nack_reason: reason.into(),
            cmd_opcode: CommandOpcode::Arm.into(),
            ..Default::default()
        }
    }

    fn ack(m: &mut CommandManager, seq: u32, t: u64) -> Option<CommandRecord> {
        m.on_event(
            &reply(EventKind::CmdAck, seq, NackReason::None),
            &PacketMeta::default(),
            ms(t),
        )
    }

    fn arm() -> CommandRequest {
        CommandRequest::simple(CommandOpcode::Arm)
    }

    #[test]
    fn refuses_before_telemetry() {
        let mut m = CommandManager::default();
        assert_eq!(
            m.submit(arm(), ms(0)).unwrap_err(),
            CommandError::NoTelemetry
        );
    }

    #[test]
    fn session_starts_after_last_cmd_seq_and_increments() {
        let mut m = started(41);
        let s1 = m.submit(arm(), ms(0)).unwrap();
        ack(&mut m, 42, 5);
        let s2 = m
            .submit(CommandRequest::simple(CommandOpcode::Noop), ms(10))
            .unwrap();
        assert_eq!((s1.record.cmd_seq, s2.record.cmd_seq), (42, 43));
        let (c1, h1) = Command::decode(&s1.packet).unwrap();
        let (_, h2) = Command::decode(&s2.packet).unwrap();
        assert_eq!(c1.cmd_seq, 42);
        assert_eq!(c1.opcode, CommandOpcode::Arm);
        assert_eq!(
            (h1.tick, h1.met_us),
            (1234, 1_234_000),
            "header carries latest tick"
        );
        assert_eq!(h2.seq_count, h1.seq_count + 1);
    }

    #[test]
    fn ack_completes_with_latency() {
        let mut m = started(0);
        m.submit(arm(), ms(100)).unwrap();
        let r = ack(&mut m, 1, 130).unwrap();
        assert_eq!(r.status, CommandStatus::Acked);
        assert!((r.latency_ms.unwrap() - 30.0).abs() < 1e-9);
        assert!(m.pending().is_none());
        assert!(m.poll(ms(5000)).transmit.is_empty(), "no retry after ack");
        // A duplicate ack (answer to a retransmission) is ignored.
        assert!(ack(&mut m, 1, 140).is_none());
    }

    #[test]
    fn nack_reports_reason() {
        let mut m = started(0);
        m.submit(CommandRequest::simple(CommandOpcode::Disarm), ms(0))
            .unwrap();
        let r = m
            .on_event(
                &reply(EventKind::CmdNack, 1, NackReason::InvalidInMode),
                &PacketMeta::default(),
                ms(20),
            )
            .unwrap();
        assert_eq!(r.status, CommandStatus::Nacked);
        assert_eq!(r.nack_reason.as_deref(), Some("INVALID_IN_MODE"));
    }

    /// A reason this build does not define (a newer fsw) is kept and named
    /// `UNKNOWN(n)`, not dropped or mistaken for an ack. 200 stays undefined
    /// when FAULT_ACTIVE (10) is added.
    #[test]
    fn nack_with_an_unknown_reason_is_named() {
        let mut m = started(0);
        m.submit(arm(), ms(0)).unwrap();
        let mut e = reply(EventKind::CmdNack, 1, NackReason::None);
        e.nack_reason = hs_msgs::wire::Open::Unknown(200);
        let r = m.on_event(&e, &PacketMeta::default(), ms(20)).unwrap();
        assert_eq!(r.status, CommandStatus::Nacked);
        assert_eq!(r.nack_reason.as_deref(), Some("UNKNOWN(200)"));
        assert_eq!(r.nack_detail, None);
    }

    /// The nack's `value` is decoded into why the command was refused
    /// (docs/icd.md section 7.1): here the active faults of FAULT_ACTIVE.
    #[test]
    fn nack_value_is_decoded() {
        let mut m = started(0);
        m.submit(arm(), ms(0)).unwrap();
        let mut e = reply(EventKind::CmdNack, 1, NackReason::FaultActive);
        e.value = (1u32 << 8) as f32; // NAV_INVALID
        let r = m.on_event(&e, &PacketMeta::default(), ms(20)).unwrap();
        assert_eq!(r.nack_reason.as_deref(), Some("FAULT_ACTIVE"));
        assert_eq!(r.nack_detail.as_deref(), Some("active: NAV_INVALID"));
        let json = serde_json::to_value(&r).unwrap();
        assert_eq!(json["nack_detail"], "active: NAV_INVALID");
        // An ack carries none.
        m.submit(arm(), ms(100)).unwrap();
        let r = ack(&mut m, 2, 130).unwrap();
        assert_eq!(r.nack_detail, None);
    }

    #[test]
    fn land_at_to_a_pad_outside_the_site_is_refused_before_uplink() {
        let site = hs_site::SiteConfig::baseline();
        let mut m = started(0).with_site(&site);
        let err = m.submit(CommandRequest::land_at(9), ms(0)).unwrap_err();
        let CommandError::BadArgument(msg) = &err else {
            panic!("{err:?}");
        };
        assert!(
            msg.contains("pad 9 is not in site range-a (pads 1, 2)"),
            "{msg}"
        );
        assert!(m.pending().is_none(), "nothing in flight");
        // The slot and the sequence number are untouched.
        let ok = m.submit(CommandRequest::land_at(2), ms(10)).unwrap();
        assert_eq!(ok.record.cmd_seq, 1);
        // Without a site every pad goes to fsw (which nacks UNKNOWN_PAD).
        let mut bare = started(0);
        assert!(bare.submit(CommandRequest::land_at(9), ms(0)).is_ok());
    }

    #[test]
    fn unknown_fields_are_named() {
        let e = serde_json::from_str::<CommandRequest>(r#"{"opcode":"LAND_AT","pad":2}"#)
            .unwrap_err()
            .to_string();
        assert!(e.contains("unknown field `pad`"), "{e}");
    }

    #[test]
    fn sequence_file_acks_are_ignored() {
        let mut m = started(0);
        m.submit(arm(), ms(0)).unwrap();
        let mut e = reply(EventKind::CmdAck, 1, NackReason::None);
        e.cmd_source = CommandSource::Sequence.into();
        assert!(m.on_event(&e, &PacketMeta::default(), ms(10)).is_none());
        assert!(m.pending().is_some());
    }

    #[test]
    fn retries_identical_bytes_then_times_out() {
        let mut m = started(0);
        let first = m.submit(arm(), ms(0)).unwrap().packet;
        assert!(m.poll(ms(499)).transmit.is_empty());
        let mut sends = Vec::new();
        let mut t = 0;
        let mut final_record = None;
        while t <= 5000 {
            let r = m.poll(ms(t));
            sends.extend(r.transmit.iter().map(|p| (t, *p)));
            if let Some(rec) = r.updated.iter().find(|r| r.status.is_final()) {
                final_record = Some((t, rec.clone()));
                break;
            }
            t += 10;
        }
        assert_eq!(sends.len(), 3, "three retransmissions");
        assert_eq!(
            sends.iter().map(|(t, _)| *t).collect::<Vec<_>>(),
            vec![500, 1000, 1500]
        );
        assert!(sends.iter().all(|(_, p)| *p == first), "identical bytes");
        let (t, rec) = final_record.unwrap();
        assert_eq!(t, 2000);
        assert_eq!(rec.status, CommandStatus::TimedOut);
        assert_eq!(rec.transmissions, 4);
        assert!(!rec.confirmed_by_telemetry);
        assert_eq!(m.history().len(), 1);
    }

    /// fsw executed the command but the ack was lost: the retransmission
    /// (same `cmd_seq`, the last one fsw processed) is re-acked, so the
    /// command is reported ACKED, never STALE_SEQUENCE.
    #[test]
    fn lost_ack_retransmission_is_reacked() {
        let mut m = started(0);
        let first = m.submit(arm(), ms(0)).unwrap().packet;
        // fsw processed #1 (ack lost on the link); telemetry shows it.
        m.on_state(&state(1), &PacketMeta::default());
        // A second command cannot be put in flight meanwhile.
        assert_eq!(
            m.submit(CommandRequest::launch(20.0, 10.0), ms(100))
                .unwrap_err(),
            CommandError::Busy(1)
        );
        let p = m.poll(ms(500));
        assert_eq!(p.transmit, vec![first], "identical retransmission");
        // fsw re-acks the duplicate (ICD 8.2).
        let r = ack(&mut m, 1, 510).unwrap();
        assert_eq!((r.status, r.transmissions), (CommandStatus::Acked, 2));
        assert_eq!(m.next_cmd_seq(), Some(2), "Busy refusal used no seq");
    }

    #[test]
    fn stale_answer_to_retransmission_is_unknown_not_nacked() {
        let mut m = started(0);
        m.submit(arm(), ms(0)).unwrap();
        m.poll(ms(500));
        let r = m
            .on_event(
                &reply(EventKind::CmdNack, 1, NackReason::StaleSequence),
                &PacketMeta::default(),
                ms(510),
            )
            .unwrap();
        assert_eq!(r.status, CommandStatus::Unknown);
        // On a first transmission STALE_SEQUENCE is a real nack.
        m.submit(arm(), ms(600)).unwrap();
        let r = m
            .on_event(
                &reply(EventKind::CmdNack, 2, NackReason::StaleSequence),
                &PacketMeta::default(),
                ms(610),
            )
            .unwrap();
        assert_eq!(r.status, CommandStatus::Nacked);
    }

    #[test]
    fn abort_preempts_outstanding_command() {
        let mut m = started(0);
        m.submit(CommandRequest::launch(20.0, 10.0), ms(0)).unwrap();
        let s = m
            .submit(CommandRequest::simple(CommandOpcode::Abort), ms(50))
            .unwrap();
        let sup = s.superseded.expect("LAUNCH pre-empted");
        assert_eq!((sup.cmd_seq, sup.status), (1, CommandStatus::Superseded));
        assert_eq!(s.record.cmd_seq, 2);
        assert_eq!(m.pending().unwrap().opcode, "ABORT");
        // LAUNCH is not retransmitted any more; only ABORT is.
        let p = m.poll(ms(550));
        assert_eq!(p.transmit, vec![s.packet]);
        // fsw processes in order: the late LAUNCH ack updates its record,
        // then ABORT is acked.
        let late = ack(&mut m, 1, 560).unwrap();
        assert_eq!((late.cmd_seq, late.status), (1, CommandStatus::Acked));
        let r = ack(&mut m, 2, 570).unwrap();
        assert_eq!((r.opcode, r.status), ("ABORT", CommandStatus::Acked));
        assert!(m.pending().is_none());
        assert_eq!(m.history().len(), 2);
    }

    #[test]
    fn ack_after_retry_succeeds() {
        let mut m = started(0);
        m.submit(arm(), ms(0)).unwrap();
        assert_eq!(m.poll(ms(500)).transmit.len(), 1);
        let r = ack(&mut m, 1, 520).unwrap();
        assert_eq!((r.status, r.transmissions), (CommandStatus::Acked, 2));
    }

    #[test]
    fn timed_out_command_confirmed_only_by_exact_last_cmd_seq() {
        let time_out = |m: &mut CommandManager| {
            for t in (0..=2000).step_by(100) {
                m.poll(ms(t));
            }
        };
        let mut m = started(0);
        m.submit(arm(), ms(0)).unwrap();
        time_out(&mut m);
        assert_eq!(m.history()[0].status, CommandStatus::TimedOut);
        // A higher last_cmd_seq (another session's command) proves nothing.
        assert!(m.on_state(&state(7), &PacketMeta::default()).is_empty());
        assert!(!m.history()[0].confirmed_by_telemetry);

        let mut m = started(0);
        m.submit(arm(), ms(0)).unwrap();
        time_out(&mut m);
        let changed = m.on_state(&state(1), &PacketMeta::default());
        assert_eq!(changed.len(), 1);
        assert!(changed[0].confirmed_by_telemetry);
        assert!(
            m.on_state(&state(1), &PacketMeta::default()).is_empty(),
            "reported once"
        );

        // Seen while still in flight: confirmed at the timeout.
        let mut m = started(0);
        m.submit(arm(), ms(0)).unwrap();
        m.on_state(&state(1), &PacketMeta::default());
        let mut last = None;
        for t in (0..=2000).step_by(100) {
            last = m.poll(ms(t)).updated.into_iter().last().or(last);
        }
        assert!(last.unwrap().confirmed_by_telemetry);
    }

    #[test]
    fn next_seq_skips_numbers_used_elsewhere() {
        let mut m = started(5);
        assert_eq!(m.next_cmd_seq(), Some(6));
        m.on_state(&state(9), &PacketMeta::default());
        assert_eq!(m.next_cmd_seq(), Some(10));
        m.on_state(&state(0), &PacketMeta::default());
        assert_eq!(m.next_cmd_seq(), Some(10), "never goes backwards");
    }

    #[test]
    fn argument_validation() {
        assert!(CommandRequest::launch(20.0, 10.0).validate().is_ok());
        assert!(CommandRequest::launch(1.0, 0.0).validate().is_ok());
        assert!(CommandRequest::launch(50.0, 60.0).validate().is_ok());
        assert!(CommandRequest::launch(0.5, 10.0).validate().is_err());
        assert!(CommandRequest::launch(51.0, 10.0).validate().is_err());
        assert!(CommandRequest::launch(20.0, -1.0).validate().is_err());
        assert!(CommandRequest::launch(f32::NAN, 1.0).validate().is_err());
        let mut a = arm();
        assert!(a.validate().is_ok());
        a.target_altitude_m = 3.0;
        assert!(matches!(a.validate(), Err(CommandError::BadArgument(_))));
        let mut m = started(0);
        assert!(m.submit(a, ms(0)).is_err());
        assert_eq!(m.next_cmd_seq(), Some(1), "refused command uses no seq");
    }

    #[test]
    fn request_json() {
        let r: CommandRequest = serde_json::from_str(
            r#"{"opcode":"launch","target_altitude_m":20,"hover_duration_s":10}"#,
        )
        .unwrap();
        assert_eq!(r, CommandRequest::launch(20.0, 10.0));
        let r: CommandRequest = serde_json::from_str(r#"{"opcode":"ABORT"}"#).unwrap();
        assert_eq!(r, CommandRequest::simple(CommandOpcode::Abort));
        assert!(serde_json::from_str::<CommandRequest>(r#"{"opcode":"FLY"}"#).is_err());
        let r: CommandRequest = serde_json::from_str(r#"{"opcode":"LAND_AT","pad_id":2}"#).unwrap();
        assert_eq!(r, CommandRequest::land_at(2));
    }

    #[test]
    fn land_at_needs_a_pad_and_nothing_else() {
        assert!(CommandRequest::land_at(2).validate().is_ok());
        assert!(CommandRequest::land_at(0).validate().is_err());
        let mut r = CommandRequest::land_at(2);
        r.target_altitude_m = 10.0;
        assert!(r.validate().is_err());
        let mut a = arm();
        a.pad_id = 1;
        assert!(a.validate().is_err(), "pad_id is LAND_AT only");

        let mut m = started(0);
        let sent = m.submit(CommandRequest::land_at(2), ms(0)).unwrap();
        let (c, _) = Command::decode(&sent.packet).unwrap();
        assert_eq!((c.opcode, c.pad_id), (CommandOpcode::LandAt, 2));
        // The history (dashboard, commands.jsonl) names the pad too.
        assert_eq!((sent.record.opcode, sent.record.pad_id), ("LAND_AT", 2));
        let json = serde_json::to_value(&sent.record).unwrap();
        assert_eq!(json["pad_id"], 2);
    }
}
