//! Telemetry ingest: decode through `hs-msgs`, per-APID sequence accounting,
//! link status and event-gap detection.
//!
//! Framing, CRC and bools are always checked. Enum fields follow each
//! message's `enum_decode` (docs/icd.md section 7): the downlink messages are
//! open, so an undefined value (a newer fsw) is kept, shown as `UNKNOWN(n)`
//! and counted in [`DecodeWarnings`] instead of dropping the packet.
//!
//! [`Processor`] is sans-IO: it takes raw datagrams with their receive time and
//! returns [`Update`]s. The live station and replay feed it identically, so a
//! replayed recording reproduces exactly the updates seen live.

use std::collections::{BTreeMap, VecDeque};
use std::time::Duration;

use hs_msgs::{decode_any, AnyPacket, DecodeError, Message, TelemetryEvent, TelemetryState};
use serde::Serialize;

use crate::link::{LinkMonitor, LinkStatus, LinkTransition, DEFAULT_LOS_TIMEOUT};
use crate::naverr::{NavErrorTracker, NavErrorView};
use crate::seq::{SeqStats, SequenceTracker};
use crate::vehicle::VehicleConfig;
use crate::view::{
    describe_event, EventView, PlanView, SensorHealthView, StateView, TruthView, UplinkView,
    VoterView,
};

/// Which socket a datagram came from (or went to).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Source {
    /// fsw downlink port (+100): `TelemetryState`, `TelemetryEvent`,
    /// `GuidancePlan`, `SensorHealth`, and in triplex the voter's `VoterStatus`
    /// (docs/fdir.md section 5.7).
    Telemetry,
    /// sim truth port (+110): `TruthState`.
    Truth,
    /// A `Command` the ground station uplinked (recorded, not received).
    Uplink,
}

impl Source {
    /// Tag byte used in recordings.
    pub const fn tag(self) -> u8 {
        match self {
            Self::Telemetry => 0,
            Self::Truth => 1,
            Self::Uplink => 2,
        }
    }

    /// Inverse of [`Source::tag`].
    pub const fn from_tag(tag: u8) -> Option<Self> {
        match tag {
            0 => Some(Self::Telemetry),
            1 => Some(Self::Truth),
            2 => Some(Self::Uplink),
            _ => None,
        }
    }

    /// Whether a decoded packet belongs on this link.
    fn accepts(self, p: &AnyPacket) -> bool {
        matches!(
            (self, p),
            (Self::Telemetry, AnyPacket::TelemetryState(_))
                | (Self::Telemetry, AnyPacket::TelemetryEvent(_))
                | (Self::Telemetry, AnyPacket::GuidancePlan(_))
                | (Self::Telemetry, AnyPacket::SensorHealth(_))
                | (Self::Telemetry, AnyPacket::VoterStatus(_))
                | (Self::Truth, AnyPacket::TruthState(_))
                | (Self::Uplink, AnyPacket::Command(_))
        )
    }
}

/// Rejected datagrams by reason.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize)]
pub struct DecodeErrorCounts {
    /// Wrong size for the APID, or shorter than a header.
    pub wrong_size: u64,
    /// Version, type, secondary-header flag, sequence flags or data length.
    pub bad_header: u64,
    /// Unknown APID.
    pub unknown_apid: u64,
    /// CRC mismatch.
    pub bad_crc: u64,
    /// Undefined enum value or bool other than 0/1.
    pub bad_value: u64,
    /// Valid packet of a type that does not belong on this port.
    pub unexpected_apid: u64,
}

impl DecodeErrorCounts {
    fn count(&mut self, e: DecodeError) {
        match e {
            DecodeError::WrongSize => self.wrong_size += 1,
            DecodeError::BadVersion
            | DecodeError::WrongPacketType
            | DecodeError::NoSecondaryHeader
            | DecodeError::BadSequenceFlags
            | DecodeError::BadDataLength => self.bad_header += 1,
            DecodeError::WrongApid => self.unknown_apid += 1,
            DecodeError::BadCrc => self.bad_crc += 1,
            DecodeError::BadEnum | DecodeError::BadBool => self.bad_value += 1,
        }
    }

    /// Total rejected datagrams.
    pub fn total(&self) -> u64 {
        self.wrong_size
            + self.bad_header
            + self.unknown_apid
            + self.bad_crc
            + self.bad_value
            + self.unexpected_apid
    }
}

/// Packets that were accepted but carry something this build cannot name.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize)]
pub struct DecodeWarnings {
    /// Accepted packets with at least one undefined enum value (open messages).
    pub unknown_enum_packets: u64,
    /// Undefined enum values in those packets.
    pub unknown_enum_values: u64,
}

impl DecodeWarnings {
    /// Total packets with a warning.
    pub fn total(&self) -> u64 {
        self.unknown_enum_packets
    }
}

/// Per-APID statistics.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ApidStats {
    /// APID.
    pub apid: u16,
    /// Message name.
    pub name: &'static str,
    /// Sequence accounting.
    #[serde(flatten)]
    pub seq: SeqStats,
    /// Packets received in the last second (receive time).
    pub rate_hz: f64,
}

/// Link and decoding statistics snapshot.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct LinkStats {
    /// Snapshot time, seconds since start.
    pub rx_s: f64,
    /// fsw downlink status.
    pub telemetry: LinkStatus,
    /// sim truth link status.
    pub truth: LinkStatus,
    /// Datagrams received (valid or not).
    pub datagrams: u64,
    /// Bytes received.
    pub bytes: u64,
    /// Rejections by reason.
    pub rejected: DecodeErrorCounts,
    /// Accepted packets with decode warnings.
    pub warnings: DecodeWarnings,
    /// Per-APID accounting.
    pub apids: Vec<ApidStats>,
    /// Gaps in `TelemetryEvent.event_id` (events lost on the link).
    pub events_lost: u64,
    /// Events fsw dropped from its own queue (`TelemetryState.events_dropped`).
    pub events_dropped_onboard: u16,
}

/// Something the dashboard (or a log) should know about.
#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Update {
    /// Decoded `TelemetryState`.
    State(StateView),
    /// Decoded `TelemetryEvent`.
    Event(EventView),
    /// Decoded `TruthState`.
    Truth(TruthView),
    /// Decoded `GuidancePlan`.
    Plan(PlanView),
    /// Navigation estimate minus truth, once a state and its truth are both in.
    NavError(NavErrorView),
    /// Uplinked `Command` (from a recording).
    Uplink(UplinkView),
    /// Decoded `SensorHealth` (stage 3, 10 Hz).
    SensorHealth(SensorHealthView),
    /// Decoded `VoterStatus` (stage 3, triplex only).
    Voter(VoterView),
    /// Link state change.
    Link {
        /// Which link.
        link: Source,
        /// `"AOS"` or `"LOS"`.
        transition: &'static str,
        /// When, seconds since start.
        rx_s: f64,
    },
    /// Periodic statistics.
    Stats(LinkStats),
}

/// Result of decoding one datagram, before the view is built.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Decoded {
    /// A `TelemetryState` with its header.
    State(TelemetryState, hs_msgs::PacketMeta),
    /// A `TelemetryEvent` with its header.
    Event(TelemetryEvent, hs_msgs::PacketMeta),
    /// Anything else that was accepted.
    Other,
}

/// Stateful telemetry ingest.
#[derive(Debug)]
pub struct Processor {
    telemetry_link: LinkMonitor,
    truth_link: LinkMonitor,
    seq: BTreeMap<u16, (&'static str, SequenceTracker, VecDeque<Duration>)>,
    rejected: DecodeErrorCounts,
    warnings: DecodeWarnings,
    datagrams: u64,
    bytes: u64,
    event_ids: EventIdTracker,
    events_dropped_onboard: u16,
    last_plan_id: Option<u32>,
    nav_error: NavErrorTracker,
    vehicle: VehicleConfig,
    /// Set status and isolations per sensor kind, as last logged.
    last_sensor_states: Option<Vec<String>>,
    /// Channel state and fault per channel, as last logged.
    last_channel_states: Option<Vec<String>>,
}

/// How many missing event ids are remembered for late (reordered) arrivals,
/// and how far below the newest id an event may be before tracking resyncs.
pub const EVENT_REORDER_WINDOW: u32 = 1024;
/// An event whose header tick is this much older than the newest event's
/// comes from a restarted fsw (ticks are 1 ms), not from link reordering.
pub const EVENT_RESTART_TICKS: u64 = 1000;

/// Counts `TelemetryEvent.event_id` gaps as lost events. Like
/// [`SequenceTracker`], it only advances on forward progress and takes a
/// missing id that arrives late back out of the lost count, so a reordered
/// pair (10, 12, 11, 13) loses nothing. A restart of fsw (the tick goes back
/// by more than [`EVENT_RESTART_TICKS`], or the id by more than the window)
/// starts tracking over and keeps the count so far.
#[derive(Debug, Clone, Default)]
pub struct EventIdTracker {
    newest: Option<(u32, u64)>,
    missing: VecDeque<u32>,
    lost: u64,
}

impl EventIdTracker {
    /// Events currently counted as lost.
    pub fn lost(&self) -> u64 {
        self.lost
    }

    /// Records one event id with its header tick.
    pub fn observe(&mut self, id: u32, tick: u64) {
        let Some((newest, newest_tick)) = self.newest else {
            self.newest = Some((id, tick));
            return;
        };
        if tick.saturating_add(EVENT_RESTART_TICKS) < newest_tick {
            // fsw restarted.
            self.newest = Some((id, tick));
            self.missing.clear();
            return;
        }
        let ahead = id.wrapping_sub(newest);
        if ahead == 0 {
            return; // duplicate of the newest
        }
        if ahead < u32::MAX / 2 {
            let gap = ahead - 1;
            for m in gap.saturating_sub(EVENT_REORDER_WINDOW)..gap {
                if self.missing.len() == EVENT_REORDER_WINDOW as usize {
                    self.missing.pop_front();
                }
                self.missing
                    .push_back(newest.wrapping_add(1).wrapping_add(m));
            }
            self.lost += u64::from(gap);
            self.newest = Some((id, tick.max(newest_tick)));
            return;
        }
        if let Some(pos) = self.missing.iter().position(|&m| m == id) {
            self.missing.remove(pos);
            self.lost -= 1;
            return;
        }
        if newest.wrapping_sub(id) >= EVENT_REORDER_WINDOW {
            self.newest = Some((id, tick));
            self.missing.clear();
        }
        // Otherwise a duplicate of an id already seen.
    }
}

impl Default for Processor {
    fn default() -> Self {
        Self::new(DEFAULT_LOS_TIMEOUT)
    }
}

impl Processor {
    /// New processor with the given loss-of-signal timeout for both links
    /// and the built-in vehicle geometry.
    pub fn new(los_timeout: Duration) -> Self {
        Self::with_vehicle(los_timeout, VehicleConfig::builtin())
    }

    /// New processor using `vehicle` for the altitude definition.
    pub fn with_vehicle(los_timeout: Duration, vehicle: VehicleConfig) -> Self {
        Self {
            vehicle,
            telemetry_link: LinkMonitor::new(los_timeout),
            truth_link: LinkMonitor::new(los_timeout),
            seq: BTreeMap::new(),
            rejected: DecodeErrorCounts::default(),
            warnings: DecodeWarnings::default(),
            datagrams: 0,
            bytes: 0,
            event_ids: EventIdTracker::default(),
            events_dropped_onboard: 0,
            last_plan_id: None,
            nav_error: NavErrorTracker::new(),
            last_sensor_states: None,
            last_channel_states: None,
        }
    }

    /// Rejection counters.
    pub fn rejected(&self) -> DecodeErrorCounts {
        self.rejected
    }

    /// Decode-warning counters.
    pub fn warnings(&self) -> DecodeWarnings {
        self.warnings
    }

    /// Ingests one datagram received at `rx` on `source`. Appends updates to
    /// `out` and returns the decoded packet (for command tracking).
    pub fn ingest(
        &mut self,
        source: Source,
        rx: Duration,
        bytes: &[u8],
        out: &mut Vec<Update>,
    ) -> Option<Decoded> {
        self.datagrams += 1;
        self.bytes += bytes.len() as u64;
        let (packet, meta) = match decode_any(bytes) {
            Ok(v) => v,
            Err(e) => {
                self.rejected.count(e);
                return None;
            }
        };
        if !source.accepts(&packet) {
            self.rejected.unexpected_apid += 1;
            return None;
        }
        let unknown = packet.unknown_enum_values();
        if unknown > 0 {
            self.warnings.unknown_enum_packets += 1;
            self.warnings.unknown_enum_values += unknown as u64;
            // Every event is worth a line; a periodic packet only the first time.
            let first = self.warnings.unknown_enum_packets == 1;
            let detail = match &packet {
                AnyPacket::TelemetryEvent(e) => Some(describe_event(e)),
                AnyPacket::TelemetryState(s) => first.then(|| format!("mode {}", s.mode)),
                _ => first.then(String::new),
            };
            if let Some(detail) = detail {
                tracing::warn!(
                    "{} seq {}: {unknown} undefined enum value(s) kept as UNKNOWN(n) \
                     (is fsw newer than this hs-ground?): {detail}",
                    packet.name(),
                    meta.seq_count,
                );
            }
        }
        let apid = hs_msgs::peek_apid(bytes).unwrap_or_default();
        let (_, tracker, times) = self
            .seq
            .entry(apid)
            .or_insert_with(|| (packet.name(), SequenceTracker::new(), VecDeque::new()));
        tracker.observe(meta.seq_count);
        times.push_back(rx);
        while times
            .front()
            .is_some_and(|t| rx.saturating_sub(*t) > Duration::from_secs(1))
        {
            times.pop_front();
        }

        let link = match source {
            Source::Telemetry => Some(&mut self.telemetry_link),
            Source::Truth => Some(&mut self.truth_link),
            Source::Uplink => None,
        };
        if let Some(link) = link {
            for t in link.on_valid(rx) {
                out.push(link_update(source, t));
            }
        }

        match packet {
            AnyPacket::TelemetryState(s) => {
                self.events_dropped_onboard = s.events_dropped;
                out.push(Update::State(StateView::new(&s, &meta, rx, &self.vehicle)));
                if let Some(v) = self.nav_error.on_state(&s, &meta, rx) {
                    out.push(Update::NavError(v));
                }
                Some(Decoded::State(s, meta))
            }
            AnyPacket::TelemetryEvent(e) => {
                self.event_ids.observe(e.event_id, meta.tick);
                out.push(Update::Event(EventView::new(&e, &meta, rx)));
                Some(Decoded::Event(e, meta))
            }
            AnyPacket::TruthState(t) => {
                out.push(Update::Truth(TruthView::new(&t, &meta, rx, &self.vehicle)));
                out.extend(
                    self.nav_error
                        .on_truth(&t, &meta, rx)
                        .into_iter()
                        .map(Update::NavError),
                );
                Some(Decoded::Other)
            }
            AnyPacket::GuidancePlan(p) => {
                let view = PlanView::new(&p, &meta, rx);
                if self.last_plan_id != Some(p.plan_id) {
                    self.last_plan_id = Some(p.plan_id);
                    let (tgo, end) = view
                        .points
                        .last()
                        .map_or((0.0, [0.0; 3]), |q| (q.t_s, q.position_m));
                    tracing::info!(
                        "guidance plan #{} to pad {} ({}): {} points, touchdown at \
                         E {:.2} N {:.2} m after {:.2} s",
                        p.plan_id,
                        p.target_pad_id,
                        p.status,
                        view.points.len(),
                        end[0],
                        end[1],
                        tgo
                    );
                }
                out.push(Update::Plan(view));
                Some(Decoded::Other)
            }
            AnyPacket::Command(c) => {
                out.push(Update::Uplink(UplinkView::new(&c, &meta, rx)));
                Some(Decoded::Other)
            }
            AnyPacket::SensorHealth(h) => {
                let view = SensorHealthView::new(&h, &meta, rx, self.vehicle.leg_count);
                // The set status and the (latched) isolations: unit health
                // moves between OK and NO_SAMPLE with the sample timing.
                let states: Vec<String> = view
                    .kinds
                    .iter()
                    .map(|k| {
                        let isolated: String = k
                            .units
                            .iter()
                            .filter(|u| u.isolation != "NONE")
                            .map(|u| format!(" {}:{}", u.unit, u.isolation))
                            .collect();
                        format!("{} {}{isolated}", k.kind, k.set_status)
                    })
                    .collect();
                if self.last_sensor_states.as_ref() != Some(&states) {
                    tracing::info!("sensor sets: {}", states.join(", "));
                    self.last_sensor_states = Some(states);
                }
                out.push(Update::SensorHealth(view));
                Some(Decoded::Other)
            }
            AnyPacket::VoterStatus(v) => {
                let view = VoterView::new(&v, &meta, rx);
                let states: Vec<String> = view
                    .channels
                    .iter()
                    .map(|c| format!("{} {} {}", c.channel, c.state, c.fault))
                    .collect();
                if self.last_channel_states.as_ref() != Some(&states) {
                    tracing::warn!(
                        "voter channels: {} (vote {}, relaying {})",
                        states.join(", "),
                        view.last_vote,
                        view.telemetry_channel
                    );
                    self.last_channel_states = Some(states);
                }
                out.push(Update::Voter(view));
                Some(Decoded::Other)
            }
            _ => Some(Decoded::Other),
        }
    }

    /// Checks link timeouts at `now`.
    pub fn poll(&mut self, now: Duration, out: &mut Vec<Update>) {
        if let Some(t) = self.telemetry_link.poll(now) {
            out.push(link_update(Source::Telemetry, t));
        }
        if let Some(t) = self.truth_link.poll(now) {
            out.push(link_update(Source::Truth, t));
        }
    }

    /// Statistics snapshot at `now`.
    pub fn stats(&self, now: Duration) -> LinkStats {
        LinkStats {
            rx_s: now.as_secs_f64(),
            telemetry: self.telemetry_link.status(now),
            truth: self.truth_link.status(now),
            datagrams: self.datagrams,
            bytes: self.bytes,
            rejected: self.rejected,
            warnings: self.warnings,
            apids: self
                .seq
                .iter()
                .map(|(&apid, (name, t, times))| ApidStats {
                    apid,
                    name,
                    seq: t.stats(),
                    rate_hz: times
                        .iter()
                        .filter(|x| now.saturating_sub(**x) <= Duration::from_secs(1))
                        .count() as f64,
                })
                .collect(),
            events_lost: self.event_ids.lost(),
            events_dropped_onboard: self.events_dropped_onboard,
        }
    }

    /// Sequence stats for one message type.
    pub fn seq_stats<M: Message>(&self) -> Option<SeqStats> {
        self.seq.get(&M::APID).map(|(_, t, _)| t.stats())
    }

    /// Events lost on the link (event-id gaps).
    pub fn events_lost(&self) -> u64 {
        self.event_ids.lost()
    }
}

fn link_update(link: Source, t: LinkTransition) -> Update {
    let (transition, at) = match t {
        LinkTransition::Aos(at) => ("AOS", at),
        LinkTransition::Los(at) => ("LOS", at),
    };
    Update::Link {
        link,
        transition,
        rx_s: at.as_secs_f64(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hs_msgs::{EventKind, PacketMeta, TruthState};

    fn state(seq: u16) -> Vec<u8> {
        TelemetryState::default()
            .encode(&PacketMeta {
                seq_count: seq,
                tick: u64::from(seq) * 20,
                met_us: u64::from(seq) * 20_000,
            })
            .to_vec()
    }

    fn event(seq: u16, id: u32) -> Vec<u8> {
        TelemetryEvent {
            event_id: id,
            kind: EventKind::Info.into(),
            ..Default::default()
        }
        .encode(&PacketMeta {
            seq_count: seq,
            ..Default::default()
        })
        .to_vec()
    }

    fn ms(v: u64) -> Duration {
        Duration::from_millis(v)
    }

    #[test]
    fn bad_crc_is_rejected_and_counted() {
        let mut p = Processor::default();
        let mut out = Vec::new();
        let mut b = state(0);
        let last = b.len() - 1;
        b[last] ^= 0xFF;
        assert!(p.ingest(Source::Telemetry, ms(0), &b, &mut out).is_none());
        assert!(out.is_empty(), "a bad packet produces no update and no AOS");
        assert_eq!(p.rejected().bad_crc, 1);
    }

    #[test]
    fn guidance_plan_and_nav_fields_are_shown() {
        use hs_msgs::{GuidancePlan, GuidanceStatus, NavStatus};
        let mut p = Processor::default();
        let mut out = Vec::new();
        let mut plan = GuidancePlan {
            plan_id: 7,
            target_pad_id: 2,
            status: GuidanceStatus::Solved.into(),
            plan_met_us: 12_500_000,
            point_count: 3,
            ..Default::default()
        };
        for i in 0..3 {
            plan.time_s[i] = 5.0 * i as f32;
            plan.position_e_m[i] = 20.0 * i as f32;
            plan.position_n_m[i] = 15.0 * i as f32;
            plan.position_u_m[i] = 23.0 - 10.0 * i as f32;
        }
        plan.time_s[5] = 99.0; // beyond point_count: ignored
        let meta = PacketMeta::default();
        p.ingest(Source::Telemetry, ms(0), &plan.encode(&meta), &mut out)
            .unwrap();
        let Some(Update::Plan(v)) = out.last() else {
            panic!("no plan update: {out:?}");
        };
        assert_eq!(
            (v.plan_id, v.target_pad_id, v.status.as_str()),
            (7, 2, "SOLVED")
        );
        assert_eq!(v.plan_met_s, 12.5);
        assert_eq!(v.points.len(), 3);
        assert_eq!(v.points[2].t_s, 10.0);
        assert_eq!(v.points[2].position_m, [40.0, 30.0, 3.0]);
        // Only fsw's downlink port carries plans.
        assert!(p
            .ingest(Source::Truth, ms(1), &plan.encode(&meta), &mut out)
            .is_none());

        let s = TelemetryState {
            nav_status: NavStatus::Nominal.into(),
            position_sigma_m: [0.1, 0.2, 0.3],
            gnss_pos_accepted: 40,
            gnss_pos_rejected: 1,
            target_pad_id: 2,
            guidance_status: GuidanceStatus::Suboptimal.into(),
            guidance_plan_id: 7,
            time_to_go_s: 9.5,
            predicted_touchdown_valid: true,
            predicted_touchdown_m: [40.1, 29.8],
            ..Default::default()
        };
        p.ingest(Source::Telemetry, ms(2), &s.encode(&meta), &mut out)
            .unwrap();
        let Some(Update::State(v)) = out.last() else {
            panic!("no state update");
        };
        assert_eq!(v.nav.status, "NOMINAL");
        assert_eq!(v.nav.position_sigma_m, [0.1, 0.2, 0.3]);
        assert_eq!(v.nav.gnss_pos, [40, 1]);
        assert_eq!(v.guidance.status, "SUBOPTIMAL");
        assert_eq!(v.guidance.predicted_touchdown_m, Some([40.1, 29.8]));
        let json = serde_json::to_value(v).unwrap();
        assert_eq!(json["guidance"]["target_pad_id"], 2);
        assert_eq!(json["nav"]["status"], "NOMINAL");
    }

    #[test]
    fn wrong_port_is_rejected() {
        let mut p = Processor::default();
        let mut out = Vec::new();
        let t = TruthState::default().encode(&PacketMeta::default());
        assert!(p.ingest(Source::Telemetry, ms(0), &t, &mut out).is_none());
        assert_eq!(p.rejected().unexpected_apid, 1);
        assert!(p.ingest(Source::Truth, ms(0), &t, &mut out).is_some());
    }

    #[test]
    fn stage3_downlink_is_accepted_and_counted() {
        let mut p = Processor::default();
        let mut out = Vec::new();
        let h = hs_msgs::SensorHealth::default().encode(&PacketMeta::default());
        let v = hs_msgs::VoterStatus::default().encode(&PacketMeta::default());
        assert!(p.ingest(Source::Telemetry, ms(0), &h, &mut out).is_some());
        assert!(p.ingest(Source::Telemetry, ms(0), &v, &mut out).is_some());
        assert!(p.ingest(Source::Truth, ms(0), &h, &mut out).is_none());
        assert_eq!(p.rejected().total(), 1);
    }

    #[test]
    fn garbage_is_rejected() {
        let mut p = Processor::default();
        let mut out = Vec::new();
        p.ingest(Source::Telemetry, ms(0), &[1, 2, 3], &mut out);
        p.ingest(
            Source::Telemetry,
            ms(0),
            &[0x0F, 0xFF, 0xC0, 0, 0, 0],
            &mut out,
        );
        let r = p.rejected();
        assert_eq!(r.wrong_size, 1);
        assert_eq!(r.unknown_apid, 1);
        assert_eq!(r.total(), 2);
    }

    #[test]
    fn loss_and_reorder_per_apid() {
        let mut p = Processor::default();
        let mut out = Vec::new();
        for (i, s) in [0u16, 1, 3, 2, 6, 7].iter().enumerate() {
            p.ingest(Source::Telemetry, ms(i as u64 * 20), &state(*s), &mut out);
        }
        // Event APID is tracked independently.
        p.ingest(Source::Telemetry, ms(200), &event(0, 0), &mut out);
        p.ingest(Source::Telemetry, ms(220), &event(1, 1), &mut out);
        let s = p.seq_stats::<TelemetryState>().unwrap();
        assert_eq!((s.received, s.lost, s.reordered), (6, 2, 1));
        let e = p.seq_stats::<TelemetryEvent>().unwrap();
        assert_eq!((e.received, e.lost), (2, 0));
    }

    #[test]
    fn event_id_gaps_count_lost_events() {
        let mut p = Processor::default();
        let mut out = Vec::new();
        for (seq, id) in [(0u16, 10u32), (1, 11), (2, 14), (3, 15)] {
            p.ingest(Source::Telemetry, ms(0), &event(seq, id), &mut out);
        }
        assert_eq!(p.events_lost(), 2);
    }

    #[test]
    fn reordered_events_are_not_lost() {
        // 10, 12, 11, 13 used to count 11 as lost twice (review of PR #2).
        let mut p = Processor::default();
        let mut out = Vec::new();
        for (seq, id) in [(0u16, 10u32), (1, 12), (2, 11), (3, 13)] {
            p.ingest(Source::Telemetry, ms(0), &event(seq, id), &mut out);
        }
        assert_eq!(p.events_lost(), 0);
        // Same packets swapped on the link: one reordered, nothing lost.
        let mut p = Processor::default();
        for (seq, id) in [(0u16, 10u32), (2, 12), (1, 11), (3, 13)] {
            p.ingest(Source::Telemetry, ms(0), &event(seq, id), &mut out);
        }
        assert_eq!(p.events_lost(), 0);
        let s = p.seq_stats::<TelemetryEvent>().unwrap();
        assert_eq!((s.lost, s.reordered), (0, 1));
    }

    #[test]
    fn event_id_tracker_late_duplicate_restart_and_wrap() {
        let mut t = EventIdTracker::default();
        let tick = 50_000;
        for id in [10, 14, 12, 12, 13, 15] {
            t.observe(id, tick + u64::from(id));
        }
        // 11 is still missing; 12 and 13 came late; the second 12 is a duplicate.
        assert_eq!(t.lost(), 1);
        // fsw restart (ticks start over): the new run's ids are tracked on
        // their own; only its own gap (6..=15) counts, not the old run's ids.
        for id in [0, 1, 2, 3, 4, 5, 16, 17, 18, 19, 20] {
            t.observe(id, 100 + u64::from(id));
        }
        assert_eq!(t.lost(), 1 + 10);
        // Late arrival across the u32 wrap.
        let mut t = EventIdTracker::default();
        for id in [u32::MAX, 1, 0] {
            t.observe(id, 0);
        }
        assert_eq!(t.lost(), 0);
    }

    #[test]
    fn link_aos_and_los() {
        let mut p = Processor::new(ms(500));
        let mut out = Vec::new();
        p.ingest(Source::Telemetry, ms(100), &state(0), &mut out);
        assert!(matches!(
            out[0],
            Update::Link {
                transition: "AOS",
                ..
            }
        ));
        assert!(matches!(out[1], Update::State(_)));
        out.clear();
        p.poll(ms(700), &mut out);
        assert_eq!(
            out,
            vec![Update::Link {
                link: Source::Telemetry,
                transition: "LOS",
                rx_s: 0.6
            }]
        );
        let st = p.stats(ms(700));
        assert_eq!(st.telemetry.los_count, 1);
        assert_eq!(st.truth.aos_count, 0);
    }

    #[test]
    fn rate_counts_last_second() {
        let mut p = Processor::default();
        let mut out = Vec::new();
        for i in 0..100u16 {
            p.ingest(
                Source::Telemetry,
                ms(u64::from(i) * 20),
                &state(i),
                &mut out,
            );
        }
        let st = p.stats(ms(99 * 20));
        assert_eq!(st.apids[0].rate_hz, 51.0);
        assert_eq!(st.apids[0].name, "TelemetryState");
    }

    #[test]
    fn undefined_enum_values_are_kept_and_counted() {
        use hs_msgs::Open;
        let mut p = Processor::default();
        let mut out = Vec::new();
        let e = TelemetryEvent {
            event_id: 1,
            kind: EventKind::Info.into(),
            code: Open::Unknown(250),
            ..Default::default()
        };
        let s = TelemetryState {
            mode: Open::Unknown(200),
            ..Default::default()
        };
        let meta = PacketMeta::default();
        assert!(p
            .ingest(Source::Telemetry, ms(0), &e.encode(&meta), &mut out)
            .is_some());
        assert!(p
            .ingest(Source::Telemetry, ms(1), &s.encode(&meta), &mut out)
            .is_some());
        let st = p.stats(ms(2));
        assert_eq!(st.rejected.total(), 0);
        assert_eq!(
            st.warnings,
            DecodeWarnings {
                unknown_enum_packets: 2,
                unknown_enum_values: 2
            }
        );
        let views: Vec<_> = out
            .iter()
            .filter_map(|u| match u {
                Update::Event(v) => Some(v.code.clone()),
                Update::State(v) => Some(Some(v.mode.clone())),
                _ => None,
            })
            .collect();
        assert_eq!(
            views,
            [
                Some("UNKNOWN(250)".to_owned()),
                Some("UNKNOWN(200)".to_owned())
            ]
        );
    }
}
