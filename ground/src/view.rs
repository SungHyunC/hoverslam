//! JSON views of decoded packets for the dashboard, logs and CSV export.
//!
//! `hs-msgs` is `no_std` without serde, so the ground station owns these
//! display types. Enum values are rendered by their ICD names; a value this
//! build does not define (open downlink messages, docs/icd.md section 7) is
//! rendered as `UNKNOWN(n)` with its decimal wire value.

use std::time::Duration;

use hs_msgs::{
    Command, EventKind, FaultCode, GuidancePlan, Open, PacketMeta, TelemetryEvent, TelemetryState,
    TruthState,
};
use serde::Serialize;

use crate::vehicle::VehicleConfig;

/// Header fields shared by every packet view.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Header {
    /// Receive time, seconds since the station (or recording) started.
    pub rx_s: f64,
    /// CCSDS sequence count.
    pub seq: u16,
    /// Simulation tick from the secondary header.
    pub tick: u64,
    /// Mission elapsed time in seconds.
    pub met_s: f64,
}

impl Header {
    /// From packet metadata and receive time.
    pub fn new(meta: &PacketMeta, rx: Duration) -> Self {
        Self {
            rx_s: rx.as_secs_f64(),
            seq: meta.seq_count,
            tick: meta.tick,
            met_s: meta.met_us as f64 * 1e-6,
        }
    }
}

/// Attitude derived from a body-to-world quaternion (w, x, y, z).
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Attitude {
    /// Angle between body +z and world +z, degrees.
    pub tilt_deg: f64,
    /// Tilt of the vehicle axis about world x (toward -y is positive), degrees.
    pub tilt_x_deg: f64,
    /// Tilt of the vehicle axis about world y (toward +x is positive), degrees.
    pub tilt_y_deg: f64,
    /// Rotation about the vehicle axis (z-y-x yaw), degrees.
    pub spin_deg: f64,
}

impl Attitude {
    /// Normalizes `q` first; a zero quaternion gives all zeros.
    pub fn from_quaternion(q: [f64; 4]) -> Self {
        let n = q.iter().map(|v| v * v).sum::<f64>().sqrt();
        if n <= f64::EPSILON || !n.is_finite() {
            return Self {
                tilt_deg: 0.0,
                tilt_x_deg: 0.0,
                tilt_y_deg: 0.0,
                spin_deg: 0.0,
            };
        }
        let [w, x, y, z] = q.map(|v| v / n);
        // Body +z expressed in world axes: third column of the rotation matrix.
        let zx = 2.0 * (x * z + w * y);
        let zy = 2.0 * (y * z - w * x);
        let zz = 1.0 - 2.0 * (x * x + y * y);
        Self {
            tilt_deg: zz.clamp(-1.0, 1.0).acos().to_degrees(),
            tilt_x_deg: (-zy).atan2(zz).to_degrees(),
            tilt_y_deg: zx.atan2(zz).to_degrees(),
            spin_deg: (2.0 * (w * z + x * y))
                .atan2(1.0 - 2.0 * (y * y + z * z))
                .to_degrees(),
        }
    }
}

/// Names of the faults set in an `active_faults` bitmask (bit = code - 1).
pub fn fault_names(mask: u32) -> Vec<String> {
    (0..32u8)
        .filter(|bit| mask & (1u32 << bit) != 0)
        .map(|bit| {
            let code = bit + 1;
            FaultCode::from_repr(u16::from(code))
                .map_or_else(|| format!("UNKNOWN({code})"), |f| f.name().to_owned())
        })
        .collect()
}

/// `TelemetryState` for display.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct StateView {
    /// Header.
    #[serde(flatten)]
    pub header: Header,
    /// Flight mode name, or `UNKNOWN(n)`.
    pub mode: String,
    /// Raw fault bitmask.
    pub active_faults: u32,
    /// Names of active faults (`UNKNOWN(code)` for a bit with no defined fault).
    pub faults: Vec<String>,
    /// Base altitude above the pad (docs/icd.md section 1), m. Reads 0 on the pad.
    pub altitude_m: f64,
    /// Estimated CoM position, world ENU, m (not the altitude).
    pub position_m: [f32; 3],
    /// Estimated base-center position (the point that touches down), world
    /// ENU, m: what the map draws and what `GuidancePlan` positions mean.
    pub base_position_m: [f64; 3],
    /// Estimated velocity, world ENU, m/s.
    pub velocity_mps: [f32; 3],
    /// Estimated attitude quaternion (w, x, y, z).
    pub attitude_q: [f32; 4],
    /// Derived attitude angles.
    pub attitude: Attitude,
    /// Estimated body rates, rad/s.
    pub body_rate_radps: [f32; 3],
    /// Commanded engine state.
    pub engine_on: bool,
    /// Commanded throttle, 0..1.
    pub throttle: f32,
    /// Commanded gimbal angles, degrees.
    pub gimbal_deg: [f64; 2],
    /// Estimated mass, kg.
    pub mass_kg: f32,
    /// Guidance target altitude, m.
    pub target_altitude_m: f32,
    /// GNC cycles since boot.
    pub cycle_count: u32,
    /// Last GNC execution time, us.
    pub exec_time_last_us: u32,
    /// Worst GNC execution time, us.
    pub exec_time_max_us: u32,
    /// Cycles over budget.
    pub overruns: u32,
    /// Highest processed uplink cmd_seq.
    pub last_cmd_seq: u32,
    /// Events lost to fsw queue overflow.
    pub events_dropped: u16,
    /// Navigation filter health and uncertainty.
    pub nav: NavView,
    /// Divert guidance.
    pub guidance: GuidanceView,
}

/// Navigation fields of `TelemetryState` (docs/nav.md).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct NavView {
    /// `NavStatus` name, or `UNKNOWN(n)`.
    pub status: String,
    /// 1-sigma CoM position, E N U, m.
    pub position_sigma_m: [f32; 3],
    /// 1-sigma velocity, E N U, m/s.
    pub velocity_sigma_mps: [f32; 3],
    /// 1-sigma attitude error about body x, y, z, rad.
    pub attitude_sigma_rad: [f32; 3],
    /// Accelerometer bias estimate, body, m/s^2.
    pub accel_bias_mps2: [f32; 3],
    /// Gyro bias estimate, body, rad/s.
    pub gyro_bias_radps: [f32; 3],
    /// GNSS position updates accepted / rejected.
    pub gnss_pos: [u32; 2],
    /// GNSS velocity updates accepted / rejected.
    pub gnss_vel: [u32; 2],
    /// Altimeter updates accepted / rejected.
    pub altimeter: [u32; 2],
    /// Measurements dropped for timing: GNSS fixes, altimeter samples.
    pub late: [u32; 2],
    /// Zero-velocity updates accepted / rejected.
    pub zupt: [u32; 2],
    /// GNSS resets of the filter.
    pub resets: u32,
}

/// Guidance fields of `TelemetryState`.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct GuidanceView {
    /// LAND_AT pad, 0 when none.
    pub target_pad_id: u8,
    /// `GuidanceStatus` name, or `UNKNOWN(n)`.
    pub status: String,
    /// Plan being flown, 0 when none.
    pub plan_id: u32,
    /// Planned time to touchdown, s.
    pub time_to_go_s: f32,
    /// Predicted touchdown point of the base center, E N, m; absent when not valid.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub predicted_touchdown_m: Option<[f32; 2]>,
}

impl StateView {
    /// Builds the view.
    pub fn new(
        s: &TelemetryState,
        meta: &PacketMeta,
        rx: Duration,
        vehicle: &VehicleConfig,
    ) -> Self {
        Self {
            altitude_m: vehicle.base_altitude(
                f64::from(s.position_est_m[2]),
                s.attitude_est_q.map(f64::from),
            ),
            header: Header::new(meta, rx),
            mode: s.mode.to_string(),
            active_faults: s.active_faults,
            faults: fault_names(s.active_faults),
            position_m: s.position_est_m,
            base_position_m: vehicle.base_position(
                s.position_est_m.map(f64::from),
                s.attitude_est_q.map(f64::from),
            ),
            velocity_mps: s.velocity_est_mps,
            attitude_q: s.attitude_est_q,
            attitude: Attitude::from_quaternion(s.attitude_est_q.map(f64::from)),
            body_rate_radps: s.body_rate_est_radps,
            engine_on: s.engine_on_cmd,
            throttle: s.throttle_cmd,
            gimbal_deg: s.gimbal_angle_cmd_rad.map(|a| f64::from(a).to_degrees()),
            mass_kg: s.mass_est_kg,
            target_altitude_m: s.target_altitude_m,
            cycle_count: s.cycle_count,
            exec_time_last_us: s.exec_time_last_us,
            exec_time_max_us: s.exec_time_max_us,
            overruns: s.overruns,
            last_cmd_seq: s.last_cmd_seq,
            events_dropped: s.events_dropped,
            nav: NavView {
                status: s.nav_status.to_string(),
                position_sigma_m: s.position_sigma_m,
                velocity_sigma_mps: s.velocity_sigma_mps,
                attitude_sigma_rad: s.attitude_sigma_rad,
                accel_bias_mps2: s.accel_bias_est_mps2,
                gyro_bias_radps: s.gyro_bias_est_radps,
                gnss_pos: [s.gnss_pos_accepted, s.gnss_pos_rejected],
                gnss_vel: [s.gnss_vel_accepted, s.gnss_vel_rejected],
                altimeter: [s.altimeter_accepted, s.altimeter_rejected],
                late: [s.gnss_late, s.altimeter_late],
                zupt: [s.zupt_accepted, s.zupt_rejected],
                resets: s.nav_resets,
            },
            guidance: GuidanceView {
                target_pad_id: s.target_pad_id,
                status: s.guidance_status.to_string(),
                plan_id: s.guidance_plan_id,
                time_to_go_s: s.time_to_go_s,
                predicted_touchdown_m: s
                    .predicted_touchdown_valid
                    .then_some(s.predicted_touchdown_m),
            },
        }
    }
}

/// One point of a [`PlanView`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct PlanPoint {
    /// Time after the plan start, s.
    pub t_s: f32,
    /// Planned base-center position (not the CoM), E N U, m.
    pub position_m: [f32; 3],
}

/// `GuidancePlan` for display: the valid points only.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct PlanView {
    /// Header.
    #[serde(flatten)]
    pub header: Header,
    /// Plan id.
    pub plan_id: u32,
    /// Target pad.
    pub target_pad_id: u8,
    /// `GuidanceStatus` name, or `UNKNOWN(n)`.
    pub status: String,
    /// MET of the plan's time origin, s.
    pub plan_met_s: f64,
    /// `point_count` as received (points beyond 20 do not exist).
    pub point_count: u8,
    /// The first `min(point_count, 20)` points.
    pub points: Vec<PlanPoint>,
}

impl PlanView {
    /// Builds the view.
    pub fn new(p: &GuidancePlan, meta: &PacketMeta, rx: Duration) -> Self {
        let n = usize::from(p.point_count).min(p.time_s.len());
        Self {
            header: Header::new(meta, rx),
            plan_id: p.plan_id,
            target_pad_id: p.target_pad_id,
            status: p.status.to_string(),
            plan_met_s: p.plan_met_us as f64 * 1e-6,
            point_count: p.point_count,
            points: (0..n)
                .map(|i| PlanPoint {
                    t_s: p.time_s[i],
                    position_m: [p.position_e_m[i], p.position_n_m[i], p.position_u_m[i]],
                })
                .collect(),
        }
    }
}

/// `TelemetryEvent` for display. Kind-specific fields are present only for
/// the kinds they belong to (docs/icd.md section 7); for a kind this build
/// does not define, all of them are present because their meaning is unknown.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct EventView {
    /// Header.
    #[serde(flatten)]
    pub header: Header,
    /// Event counter.
    pub event_id: u32,
    /// Event kind name.
    pub kind: String,
    /// Severity name.
    pub severity: String,
    /// One-line human-readable description.
    pub text: String,
    /// MODE_CHANGE: previous mode.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mode_from: Option<String>,
    /// MODE_CHANGE: new mode.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mode_to: Option<String>,
    /// FAULT_RAISED / FAULT_CLEARED: fault name.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub fault: Option<String>,
    /// CMD_ACK / CMD_NACK: command sequence number.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cmd_seq: Option<u32>,
    /// CMD_ACK / CMD_NACK: opcode name.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cmd_opcode: Option<String>,
    /// CMD_ACK / CMD_NACK: command source name.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cmd_source: Option<String>,
    /// CMD_NACK: reason name.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub nack_reason: Option<String>,
    /// INFO: code name (docs/icd.md section 7.1).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub code: Option<String>,
    /// Numeric detail (section 7.1; 0 where none is given).
    pub value: f32,
    /// Number of enum fields holding an undefined value (shown as `UNKNOWN(n)`).
    pub unknown_enum_values: usize,
}

/// Which kind-specific `TelemetryEvent` fields carry meaning for an event.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EventFields {
    /// `mode_from`, `mode_to`.
    pub mode: bool,
    /// `fault`.
    pub fault: bool,
    /// `cmd_seq`, `cmd_opcode`, `cmd_source`.
    pub cmd: bool,
    /// `nack_reason`.
    pub nack: bool,
    /// `code`.
    pub code: bool,
}

impl EventFields {
    /// Fields used by `kind` (docs/icd.md section 7). All of them for a kind
    /// this build does not define, so nothing a newer fsw sent is hidden.
    pub fn of(kind: Open<EventKind>) -> Self {
        let Some(kind) = kind.known() else {
            return Self {
                mode: true,
                fault: true,
                cmd: true,
                nack: true,
                code: true,
            };
        };
        Self {
            mode: kind == EventKind::ModeChange,
            fault: matches!(kind, EventKind::FaultRaised | EventKind::FaultCleared),
            cmd: matches!(kind, EventKind::CmdAck | EventKind::CmdNack),
            nack: kind == EventKind::CmdNack,
            code: kind == EventKind::Info,
        }
    }
}

/// `BOOT_COMPLETE` value sent by `hs-ground fake-vehicle`. fsw sends the
/// number of command-sequence entries it loaded (docs/icd.md §7.1), never
/// negative, so the value marks a test double in the events and every
/// recording of it.
pub const FAKE_VEHICLE_BOOT_VALUE: f32 = -1.0;

/// Human-readable one-liner for an event. `value` is printed with 3 decimals.
pub fn describe_event(e: &TelemetryEvent) -> String {
    let v = e.value;
    if e.kind.known() == Some(EventKind::Info)
        && e.code.known() == Some(hs_msgs::InfoCode::BootComplete)
        && v == FAKE_VEHICLE_BOOT_VALUE
    {
        return format!(
            "{}: FAKE VEHICLE (hs-ground fake-vehicle), not flight software",
            e.code
        );
    }
    match e.kind.known() {
        Some(EventKind::Info) => format!("{} (value {v:.3})", e.code),
        Some(EventKind::ModeChange) => format!("mode {} -> {}", e.mode_from, e.mode_to),
        Some(EventKind::FaultRaised) => format!("fault raised: {} (value {v:.3})", e.fault),
        Some(EventKind::FaultCleared) => format!("fault cleared: {} (value {v:.3})", e.fault),
        Some(EventKind::CmdAck) => {
            format!("ack {} #{} ({})", e.cmd_opcode, e.cmd_seq, e.cmd_source)
        }
        Some(EventKind::CmdNack) => format!(
            "nack {} #{} ({}): {}",
            e.cmd_opcode, e.cmd_seq, e.cmd_source, e.nack_reason
        ),
        None => format!("event {} (value {v:.3})", e.kind),
    }
}

impl EventView {
    /// Builds the view.
    pub fn new(e: &TelemetryEvent, meta: &PacketMeta, rx: Duration) -> Self {
        let f = EventFields::of(e.kind);
        let when = |used: bool, v: String| used.then_some(v);
        Self {
            header: Header::new(meta, rx),
            event_id: e.event_id,
            kind: e.kind.to_string(),
            severity: e.severity.to_string(),
            text: describe_event(e),
            mode_from: when(f.mode, e.mode_from.to_string()),
            mode_to: when(f.mode, e.mode_to.to_string()),
            fault: when(f.fault, e.fault.to_string()),
            cmd_seq: f.cmd.then_some(e.cmd_seq),
            cmd_opcode: when(f.cmd, e.cmd_opcode.to_string()),
            cmd_source: when(f.cmd, e.cmd_source.to_string()),
            nack_reason: when(f.nack, e.nack_reason.to_string()),
            code: when(f.code, e.code.to_string()),
            value: e.value,
            unknown_enum_values: hs_msgs::Message::unknown_enum_values(e),
        }
    }
}

/// `TruthState` for display.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct TruthView {
    /// Header.
    #[serde(flatten)]
    pub header: Header,
    /// Base altitude above the pad (docs/icd.md section 1), m.
    pub altitude_m: f64,
    /// CoM position, world ENU, m (not the altitude).
    pub position_m: [f64; 3],
    /// Base-center position, world ENU, m.
    pub base_position_m: [f64; 3],
    /// Velocity, world ENU, m/s.
    pub velocity_mps: [f64; 3],
    /// Attitude quaternion (w, x, y, z).
    pub attitude_q: [f64; 4],
    /// Derived attitude angles.
    pub attitude: Attitude,
    /// Body rates, rad/s.
    pub body_rate_radps: [f64; 3],
    /// Mass, kg.
    pub mass_kg: f64,
    /// Thrust, N.
    pub thrust_n: f64,
    /// Gimbal angles, degrees.
    pub gimbal_deg: [f64; 2],
    /// Gear on the ground.
    pub ground_contact: bool,
}

impl TruthView {
    /// Builds the view.
    pub fn new(t: &TruthState, meta: &PacketMeta, rx: Duration, vehicle: &VehicleConfig) -> Self {
        Self {
            altitude_m: vehicle.base_altitude(t.position_m[2], t.attitude_q),
            base_position_m: vehicle.base_position(t.position_m, t.attitude_q),
            header: Header::new(meta, rx),
            position_m: t.position_m,
            velocity_mps: t.velocity_mps,
            attitude_q: t.attitude_q,
            attitude: Attitude::from_quaternion(t.attitude_q),
            body_rate_radps: t.body_rate_radps,
            mass_kg: t.mass_kg,
            thrust_n: t.thrust_n,
            gimbal_deg: t.gimbal_angle_rad.map(f64::to_degrees),
            ground_contact: t.ground_contact,
        }
    }
}

/// An uplinked `Command` packet seen in a recording.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct UplinkView {
    /// Header.
    #[serde(flatten)]
    pub header: Header,
    /// Command sequence number.
    pub cmd_seq: u32,
    /// Opcode name.
    pub opcode: &'static str,
    /// LAUNCH target altitude, m.
    pub target_altitude_m: f32,
    /// LAUNCH hover duration, s.
    pub hover_duration_s: f32,
    /// LAND_AT pad id.
    pub pad_id: u8,
}

impl UplinkView {
    /// Builds the view.
    pub fn new(c: &Command, meta: &PacketMeta, rx: Duration) -> Self {
        Self {
            header: Header::new(meta, rx),
            cmd_seq: c.cmd_seq,
            opcode: c.opcode.name(),
            target_altitude_m: c.target_altitude_m,
            hover_duration_s: c.hover_duration_s,
            pad_id: c.pad_id,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    #[test]
    fn identity_is_upright() {
        let a = Attitude::from_quaternion([1.0, 0.0, 0.0, 0.0]);
        assert!(close(a.tilt_deg, 0.0) && close(a.tilt_x_deg, 0.0) && close(a.spin_deg, 0.0));
    }

    #[test]
    fn rotation_about_y_tilts_nose_east() {
        let h = 10f64.to_radians() / 2.0;
        let a = Attitude::from_quaternion([h.cos(), 0.0, h.sin(), 0.0]);
        assert!(close(a.tilt_deg, 10.0));
        assert!(close(a.tilt_y_deg, 10.0));
        assert!(close(a.tilt_x_deg, 0.0));
    }

    #[test]
    fn rotation_about_x() {
        let h = (-5f64).to_radians() / 2.0;
        let a = Attitude::from_quaternion([h.cos(), h.sin(), 0.0, 0.0]);
        assert!(close(a.tilt_deg, 5.0));
        assert!(close(a.tilt_x_deg, -5.0));
    }

    #[test]
    fn spin_about_axis_does_not_tilt() {
        let h = 30f64.to_radians() / 2.0;
        let a = Attitude::from_quaternion([h.cos(), 0.0, 0.0, h.sin()]);
        assert!(close(a.tilt_deg, 0.0));
        assert!(close(a.spin_deg, 30.0));
    }

    #[test]
    fn zero_quaternion_is_safe() {
        let a = Attitude::from_quaternion([0.0; 4]);
        assert_eq!(a.tilt_deg, 0.0);
    }

    #[test]
    fn info_events_are_named() {
        use hs_msgs::InfoCode;
        let e = TelemetryEvent {
            kind: EventKind::Info.into(),
            code: InfoCode::HardImpact.into(),
            value: 3.5,
            ..Default::default()
        };
        assert_eq!(describe_event(&e), "HARD_IMPACT (value 3.500)");
        let named: Vec<_> = InfoCode::ALL[1..].iter().map(|c| c.name()).collect();
        assert_eq!(
            named,
            [
                "BOOT_COMPLETE",
                "LOCKSTEP_GAP",
                "TOUCHDOWN",
                "ENGINE_CUTOFF",
                "STALE_SENSOR_FRAME",
                "HOVER_START",
                "PROPELLANT_DESCENT",
                "HARD_IMPACT",
                "IMU_DEGRADED",
                "DIVERT_ABANDONED",
                "NAV_RESET",
                "IMPACT_SINK_RATE",
                "IMPACT_HORIZONTAL_SPEED",
                "IMPACT_TILT",
                "IMPACT_TIP_OVER",
                "SENSOR_ISOLATED",
                "GNSS_CALIBRATED",
                "NAV_MONITOR_CHANGE",
                "LEG_CONTACT",
                "CHANNEL_REJOINED"
            ]
        );
    }

    /// A valid-CRC event whose `code` is set to `raw` on the wire.
    fn event_with_raw_code(raw: u8) -> Vec<u8> {
        use hs_msgs::{crc16_ccitt_false, InfoCode, PacketMeta};
        let e = TelemetryEvent {
            kind: EventKind::Info.into(),
            severity: hs_msgs::Severity::Info.into(),
            code: InfoCode::ImuDegraded.into(),
            value: 1.25,
            ..Default::default()
        };
        let mut buf = e.encode(&PacketMeta::default()).to_vec();
        let n = buf.len();
        // `code` is the u32 before the f32 `value` and the CRC; its low byte is 9.
        let at = n - 2 - 4 - 1;
        assert_eq!(buf[at], 9);
        buf[at] = raw;
        let crc = crc16_ccitt_false(&buf[..n - 2]);
        buf[n - 2..].copy_from_slice(&crc.to_be_bytes());
        buf
    }

    #[test]
    fn unknown_info_code_is_kept_and_shown() {
        use hs_msgs::{decode_any, AnyPacket, Message, PacketMeta};
        for raw in [21u8, 255] {
            let bytes = event_with_raw_code(raw);
            let (AnyPacket::TelemetryEvent(e), _) = decode_any(&bytes).unwrap() else {
                panic!("not an event");
            };
            assert_eq!(e.code, Open::Unknown(u32::from(raw)));
            assert_eq!(e.unknown_enum_values(), 1);
            // Re-encodes to the same bytes: the raw value is not lost.
            assert_eq!(e.encode(&PacketMeta::default()).to_vec(), bytes);

            let v = EventView::new(&e, &PacketMeta::default(), Duration::ZERO);
            let name = format!("UNKNOWN({raw})");
            assert_eq!(v.code.as_deref(), Some(name.as_str()));
            assert_eq!(v.text, format!("{name} (value 1.250)"));
            assert_eq!(v.unknown_enum_values, 1);
            let json = serde_json::to_value(&v).unwrap();
            assert_eq!(json["code"], name.as_str());
            assert_eq!(json["kind"], "INFO");
        }
    }

    #[test]
    fn unknown_event_kind_shows_every_field() {
        let e = TelemetryEvent {
            kind: Open::Unknown(42),
            cmd_seq: 7,
            value: 2.0,
            ..Default::default()
        };
        assert_eq!(describe_event(&e), "event UNKNOWN(42) (value 2.000)");
        let v = EventView::new(&e, &PacketMeta::default(), Duration::ZERO);
        assert_eq!(v.kind, "UNKNOWN(42)");
        assert_eq!(v.cmd_seq, Some(7));
        assert_eq!(v.code.as_deref(), Some("NONE"));
        assert_eq!(v.mode_to.as_deref(), Some("BOOT"));
    }

    #[test]
    fn fields_appear_only_for_their_kind() {
        use hs_msgs::{CommandOpcode, FlightMode, InfoCode};
        let mode = TelemetryEvent {
            kind: EventKind::ModeChange.into(),
            mode_from: FlightMode::Idle.into(),
            mode_to: FlightMode::Armed.into(),
            ..Default::default()
        };
        let v = EventView::new(&mode, &PacketMeta::default(), Duration::ZERO);
        assert_eq!(v.mode_to.as_deref(), Some("ARMED"));
        assert_eq!(
            (v.code, v.fault, v.cmd_seq, v.nack_reason),
            (None, None, None, None)
        );
        let json = serde_json::to_value(EventView::new(
            &mode,
            &PacketMeta::default(),
            Duration::ZERO,
        ))
        .unwrap();
        assert!(json.get("code").is_none() && json.get("cmd_opcode").is_none());

        let ack = TelemetryEvent {
            kind: EventKind::CmdAck.into(),
            cmd_opcode: CommandOpcode::Arm.into(),
            cmd_seq: 3,
            ..Default::default()
        };
        let v = EventView::new(&ack, &PacketMeta::default(), Duration::ZERO);
        assert_eq!(v.cmd_opcode.as_deref(), Some("ARM"));
        assert_eq!((v.code, v.nack_reason, v.mode_to), (None, None, None));

        let info = TelemetryEvent {
            kind: EventKind::Info.into(),
            code: InfoCode::Touchdown.into(),
            ..Default::default()
        };
        let v = EventView::new(&info, &PacketMeta::default(), Duration::ZERO);
        assert_eq!(v.code.as_deref(), Some("TOUCHDOWN"));
        assert_eq!((v.cmd_seq, v.fault, v.mode_from), (None, None, None));
    }

    #[test]
    fn faults_from_mask() {
        assert!(fault_names(0).is_empty());
        assert_eq!(fault_names(0b1), vec!["IMU_INVALID"]);
        assert_eq!(fault_names(1 << 7), vec!["PROPELLANT_LOW"]);
        assert_eq!(fault_names(1 << 31), vec!["UNKNOWN(32)"]);
    }
}
