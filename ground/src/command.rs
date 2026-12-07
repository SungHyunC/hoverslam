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
//! * a timed-out command is later marked confirmed if `last_cmd_seq` shows
//!   fsw processed it (the ack event itself was lost).

use std::time::Duration;

use hs_msgs::{
    Command, CommandOpcode, CommandSource, EventKind, Message, PacketMeta, TelemetryEvent,
    TelemetryState,
};
use serde::{Deserialize, Serialize};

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
pub struct CommandRequest {
    /// Opcode name: NOOP, ARM, DISARM, LAUNCH or ABORT.
    #[serde(with = "opcode_name")]
    pub opcode: CommandOpcode,
    /// LAUNCH: target altitude in m; must be 0 otherwise.
    #[serde(default)]
    pub target_altitude_m: f32,
    /// LAUNCH: hover duration in s; must be 0 otherwise.
    #[serde(default)]
    pub hover_duration_s: f32,
}

impl CommandRequest {
    /// A command without arguments.
    pub fn simple(opcode: CommandOpcode) -> Self {
        Self {
            opcode,
            target_altitude_m: 0.0,
            hover_duration_s: 0.0,
        }
    }

    /// A LAUNCH command.
    pub fn launch(target_altitude_m: f32, hover_duration_s: f32) -> Self {
        Self {
            opcode: CommandOpcode::Launch,
            target_altitude_m,
            hover_duration_s,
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
                "{} takes no arguments",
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
}

impl std::fmt::Display for CommandError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NoTelemetry => f.write_str("no telemetry yet; cmd_seq unknown"),
            Self::BadArgument(s) => write!(f, "bad argument: {s}"),
            Self::UplinkDisabled => f.write_str("uplink disabled in this mode"),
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
    /// LAUNCH target altitude, m.
    pub target_altitude_m: f32,
    /// LAUNCH hover duration, s.
    pub hover_duration_s: f32,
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
    pub nack_reason: Option<&'static str>,
    /// MET of the ack/nack event, s.
    pub ack_met_s: Option<f64>,
    /// For timed-out commands: `TelemetryState.last_cmd_seq` later showed fsw
    /// processed it (the ack event was lost on the link).
    pub confirmed_by_telemetry: bool,
}

#[derive(Debug)]
struct InFlight {
    packet: CommandPacket,
    last_sent: Duration,
    record: CommandRecord,
}

/// Uplink state machine.
#[derive(Debug)]
pub struct CommandManager {
    policy: RetryPolicy,
    next_cmd_seq: Option<u32>,
    next_packet_seq: u16,
    latest_tick: u64,
    latest_met_us: u64,
    last_cmd_seq_seen: Option<u32>,
    in_flight: Vec<InFlight>,
    history: Vec<CommandRecord>,
}

/// What the caller must do after [`CommandManager::poll`].
#[derive(Debug, Default)]
pub struct PollResult {
    /// Packets to (re)transmit now.
    pub transmit: Vec<CommandPacket>,
    /// Records that changed.
    pub updated: Vec<CommandRecord>,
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
            last_cmd_seq_seen: None,
            in_flight: Vec::new(),
            history: Vec::new(),
        }
    }

    /// The `cmd_seq` the next command will get, once known.
    pub fn next_cmd_seq(&self) -> Option<u32> {
        self.next_cmd_seq
    }

    /// Finished commands, oldest first.
    pub fn history(&self) -> &[CommandRecord] {
        &self.history
    }

    /// Commands awaiting ack.
    pub fn pending(&self) -> impl Iterator<Item = &CommandRecord> {
        self.in_flight.iter().map(|f| &f.record)
    }

    /// Feeds a `TelemetryState`. Returns records that changed (timed-out
    /// commands confirmed by `last_cmd_seq`).
    pub fn on_state(&mut self, s: &TelemetryState, meta: &PacketMeta) -> Vec<CommandRecord> {
        self.latest_tick = meta.tick;
        self.latest_met_us = meta.met_us;
        self.last_cmd_seq_seen = Some(s.last_cmd_seq);
        let floor = s.last_cmd_seq.wrapping_add(1);
        // Start the session, or skip past numbers fsw already processed (for
        // example from another ground session) so they are not nacked as stale.
        if self.next_cmd_seq.is_none_or(|n| n < floor) {
            self.next_cmd_seq = Some(floor);
        }
        let mut changed = Vec::new();
        for r in &mut self.history {
            if r.status == CommandStatus::TimedOut
                && !r.confirmed_by_telemetry
                && s.last_cmd_seq >= r.cmd_seq
            {
                r.confirmed_by_telemetry = true;
                changed.push(r.clone());
            }
        }
        changed
    }

    /// Assigns a sequence number and returns the packet to send now.
    pub fn submit(
        &mut self,
        req: CommandRequest,
        now: Duration,
    ) -> Result<(CommandRecord, CommandPacket), CommandError> {
        req.validate()?;
        let cmd_seq = self.next_cmd_seq.ok_or(CommandError::NoTelemetry)?;
        self.next_cmd_seq = Some(cmd_seq.wrapping_add(1));
        let cmd = Command {
            cmd_seq,
            opcode: req.opcode,
            target_altitude_m: req.target_altitude_m,
            hover_duration_s: req.hover_duration_s,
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
            status: CommandStatus::Pending,
            transmissions: 1,
            submitted_s: now.as_secs_f64(),
            completed_s: None,
            latency_ms: None,
            nack_reason: None,
            ack_met_s: None,
            confirmed_by_telemetry: false,
        };
        self.in_flight.push(InFlight {
            packet,
            last_sent: now,
            record: record.clone(),
        });
        Ok((record, packet))
    }

    /// Feeds a `TelemetryEvent`. Returns the finished record if it answers an
    /// in-flight uplink command. Duplicate acks (after a retransmission) and
    /// sequence-file commands are ignored.
    pub fn on_event(
        &mut self,
        e: &TelemetryEvent,
        meta: &PacketMeta,
        now: Duration,
    ) -> Option<CommandRecord> {
        if !matches!(e.kind, EventKind::CmdAck | EventKind::CmdNack)
            || e.cmd_source != CommandSource::Uplink
        {
            return None;
        }
        let i = self
            .in_flight
            .iter()
            .position(|f| f.record.cmd_seq == e.cmd_seq)?;
        let mut f = self.in_flight.remove(i);
        let r = &mut f.record;
        if e.kind == EventKind::CmdAck {
            r.status = CommandStatus::Acked;
        } else {
            r.status = CommandStatus::Nacked;
            r.nack_reason = Some(e.nack_reason.name());
        }
        r.completed_s = Some(now.as_secs_f64());
        r.latency_ms = Some((now.as_secs_f64() - r.submitted_s) * 1e3);
        r.ack_met_s = Some(meta.met_us as f64 * 1e-6);
        self.history.push(f.record.clone());
        Some(f.record)
    }

    /// Advances timers to `now`: retransmissions and timeouts.
    pub fn poll(&mut self, now: Duration) -> PollResult {
        let mut out = PollResult::default();
        let mut i = 0;
        while i < self.in_flight.len() {
            let f = &mut self.in_flight[i];
            if now.saturating_sub(f.last_sent) < self.policy.ack_timeout {
                i += 1;
                continue;
            }
            if f.record.transmissions <= self.policy.max_retransmissions {
                f.record.transmissions += 1;
                f.last_sent = now;
                out.transmit.push(f.packet);
                out.updated.push(f.record.clone());
                i += 1;
            } else {
                let mut f = self.in_flight.remove(i);
                f.record.status = CommandStatus::TimedOut;
                f.record.completed_s = Some(now.as_secs_f64());
                f.record.confirmed_by_telemetry = self
                    .last_cmd_seq_seen
                    .is_some_and(|s| s >= f.record.cmd_seq);
                self.history.push(f.record.clone());
                out.updated.push(f.record);
            }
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

    fn started(last_cmd_seq: u32) -> CommandManager {
        let mut m = CommandManager::default();
        let s = TelemetryState {
            last_cmd_seq,
            ..Default::default()
        };
        m.on_state(
            &s,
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
            kind,
            cmd_seq,
            nack_reason: reason,
            cmd_opcode: CommandOpcode::Arm,
            ..Default::default()
        }
    }

    #[test]
    fn refuses_before_telemetry() {
        let mut m = CommandManager::default();
        assert_eq!(
            m.submit(CommandRequest::simple(CommandOpcode::Arm), ms(0))
                .unwrap_err(),
            CommandError::NoTelemetry
        );
    }

    #[test]
    fn session_starts_after_last_cmd_seq_and_increments() {
        let mut m = started(41);
        let (r1, p1) = m
            .submit(CommandRequest::simple(CommandOpcode::Arm), ms(0))
            .unwrap();
        let (r2, p2) = m
            .submit(CommandRequest::simple(CommandOpcode::Noop), ms(1))
            .unwrap();
        assert_eq!((r1.cmd_seq, r2.cmd_seq), (42, 43));
        let (c1, h1) = Command::decode(&p1).unwrap();
        let (_, h2) = Command::decode(&p2).unwrap();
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
        m.submit(CommandRequest::simple(CommandOpcode::Arm), ms(100))
            .unwrap();
        let r = m
            .on_event(
                &reply(EventKind::CmdAck, 1, NackReason::None),
                &PacketMeta::default(),
                ms(130),
            )
            .unwrap();
        assert_eq!(r.status, CommandStatus::Acked);
        assert!((r.latency_ms.unwrap() - 30.0).abs() < 1e-9);
        assert_eq!(m.pending().count(), 0);
        assert!(m.poll(ms(5000)).transmit.is_empty(), "no retry after ack");
        // A duplicate ack (answer to a retransmission) is ignored.
        assert!(m
            .on_event(
                &reply(EventKind::CmdAck, 1, NackReason::None),
                &PacketMeta::default(),
                ms(140)
            )
            .is_none());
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
        assert_eq!(r.nack_reason, Some("INVALID_IN_MODE"));
    }

    #[test]
    fn sequence_file_acks_are_ignored() {
        let mut m = started(0);
        m.submit(CommandRequest::simple(CommandOpcode::Arm), ms(0))
            .unwrap();
        let mut e = reply(EventKind::CmdAck, 1, NackReason::None);
        e.cmd_source = CommandSource::Sequence;
        assert!(m.on_event(&e, &PacketMeta::default(), ms(10)).is_none());
        assert_eq!(m.pending().count(), 1);
    }

    #[test]
    fn retries_identical_bytes_then_times_out() {
        let mut m = started(0);
        let (_, first) = m
            .submit(CommandRequest::simple(CommandOpcode::Arm), ms(0))
            .unwrap();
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

    #[test]
    fn ack_after_retry_succeeds() {
        let mut m = started(0);
        m.submit(CommandRequest::simple(CommandOpcode::Arm), ms(0))
            .unwrap();
        assert_eq!(m.poll(ms(500)).transmit.len(), 1);
        let r = m
            .on_event(
                &reply(EventKind::CmdAck, 1, NackReason::None),
                &PacketMeta::default(),
                ms(520),
            )
            .unwrap();
        assert_eq!((r.status, r.transmissions), (CommandStatus::Acked, 2));
    }

    #[test]
    fn timed_out_command_confirmed_by_telemetry() {
        let mut m = started(0);
        m.submit(CommandRequest::simple(CommandOpcode::Arm), ms(0))
            .unwrap();
        for t in (0..=2000).step_by(100) {
            m.poll(ms(t));
        }
        assert_eq!(m.history()[0].status, CommandStatus::TimedOut);
        let changed = m.on_state(
            &TelemetryState {
                last_cmd_seq: 1,
                ..Default::default()
            },
            &PacketMeta::default(),
        );
        assert_eq!(changed.len(), 1);
        assert!(changed[0].confirmed_by_telemetry);
        // Reported once.
        assert!(m
            .on_state(
                &TelemetryState {
                    last_cmd_seq: 1,
                    ..Default::default()
                },
                &PacketMeta::default()
            )
            .is_empty());
    }

    #[test]
    fn independent_commands_in_flight() {
        let mut m = started(0);
        m.submit(CommandRequest::simple(CommandOpcode::Arm), ms(0))
            .unwrap();
        m.submit(CommandRequest::launch(20.0, 10.0), ms(10))
            .unwrap();
        let r = m
            .on_event(
                &reply(EventKind::CmdAck, 2, NackReason::None),
                &PacketMeta::default(),
                ms(40),
            )
            .unwrap();
        assert_eq!(r.opcode, "LAUNCH");
        assert_eq!(m.pending().count(), 1);
        assert_eq!(m.poll(ms(500)).transmit.len(), 1, "only ARM is retried");
    }

    #[test]
    fn next_seq_skips_numbers_used_elsewhere() {
        let mut m = started(5);
        assert_eq!(m.next_cmd_seq(), Some(6));
        m.on_state(
            &TelemetryState {
                last_cmd_seq: 9,
                ..Default::default()
            },
            &PacketMeta::default(),
        );
        assert_eq!(m.next_cmd_seq(), Some(10));
        m.on_state(&TelemetryState::default(), &PacketMeta::default());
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
        let mut arm = CommandRequest::simple(CommandOpcode::Arm);
        assert!(arm.validate().is_ok());
        arm.target_altitude_m = 3.0;
        assert!(matches!(arm.validate(), Err(CommandError::BadArgument(_))));
        let mut m = started(0);
        assert!(m.submit(arm, ms(0)).is_err());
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
    }
}
