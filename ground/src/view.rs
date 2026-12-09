//! JSON views of decoded packets for the dashboard, logs and CSV export.
//!
//! `hs-msgs` is `no_std` without serde, so the ground station owns these
//! display types. Enum values are rendered by their ICD names; a value this
//! build does not define (open downlink messages, docs/icd.md section 7) is
//! rendered as `UNKNOWN(n)` with its decimal wire value.

use std::time::Duration;

use hs_msgs::{
    Command, EventKind, FaultCode, GuidancePlan, InfoCode, IsolationReason, NackReason, Open,
    PacketMeta, SensorHealth, SensorSetStatus, TelemetryEvent, TelemetryState, TruthState,
    VoterStatus,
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
    /// `value` decoded, where the ICD gives it a structure (a nack's reason
    /// detail, a stage-3 code's kind and unit, flags or channels); also the
    /// end of `text`. See [`event_detail`].
    #[serde(skip_serializing_if = "Option::is_none")]
    pub detail: Option<String>,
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

/// Human-readable one-liner for an event. `value` is printed with 3 decimals;
/// where [`event_detail`] decodes it, the decoding follows after `": "`.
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
    let base = describe_event_base(e);
    match event_detail(e) {
        Some(d) => format!("{base}: {d}"),
        None => base,
    }
}

fn describe_event_base(e: &TelemetryEvent) -> String {
    let v = e.value;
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
            detail: event_detail(e),
            unknown_enum_values: hs_msgs::Message::unknown_enum_values(e),
        }
    }
}

// ---------------------------------------------------------------------------
// Stage 3: decoded event values, SensorHealth and VoterStatus
// (docs/fdir.md section 8, docs/icd.md section 7.1)
// ---------------------------------------------------------------------------

/// Sensor kinds in the order of `SensorHealth`'s per-kind arrays. The
/// `SENSOR_ISOLATED` kind number is the index + 1; kind 4 is a leg.
pub const SENSOR_KINDS: [&str; 3] = ["IMU", "GNSS", "ALTIMETER"];

/// Unit letters (sensor units and flight-software channels, A = 0).
pub const UNIT_NAMES: [&str; 3] = ["A", "B", "C"];

/// Names of the navigation-filter monitor flags, by bit (docs/nav.md
/// section 12.8): 0 `|b_p|` beyond its limit, 1 `|b_h|` beyond its limit,
/// 2 and 3 the windowed GNSS and altimeter innovation statistics too large.
pub const MONITOR_FLAGS: [&str; 4] = [
    "GNSS_BIAS",
    "ALTIMETER_BIAS",
    "GNSS_INNOVATIONS",
    "ALTIMETER_INNOVATIONS",
];

/// Bits of `TARGET_UNREACHABLE`'s `value` (fsw's `PdgReason`, docs/icd.md
/// section 7.1).
pub const PDG_REASONS: [(u32, &str); 7] = [
    (0x01, "invalid input"),
    (0x02, "unreachable"),
    (0x04, "glide slope"),
    (0x08, "propellant"),
    (0x10, "solver failure"),
    (0x20, "constraint check"),
    (0x40, "ceiling"),
];

/// An event `value` that carries an integer (a code, a mask, a count): the
/// integer if `v` is one exactly, within the f32 integer range.
fn as_integer(v: f32) -> Option<u32> {
    (v.is_finite() && v >= 0.0 && v.fract() == 0.0 && v <= 16_777_216.0).then_some(v as u32)
}

/// Unit letter for index `i` (0 = A), or `unit i` beyond C.
fn unit_name(i: u32) -> String {
    UNIT_NAMES
        .get(i as usize)
        .map_or_else(|| format!("unit {i}"), |s| (*s).to_owned())
}

/// Names of the set bits of `mask`; `names[bit]` where defined, else
/// `BIT(n)`.
pub fn bit_names(mask: u32, names: &[&str]) -> Vec<String> {
    (0..32u32)
        .filter(|b| mask & (1 << b) != 0)
        .map(|b| {
            names
                .get(b as usize)
                .map_or_else(|| format!("BIT({b})"), |s| (*s).to_owned())
        })
        .collect()
}

/// Names of the set monitor flags (bits of `SensorHealth.monitor_flags`).
pub fn monitor_flag_names(flags: u32) -> Vec<String> {
    bit_names(flags, &MONITOR_FLAGS)
}

fn list_or(items: Vec<String>, empty: &str) -> String {
    if items.is_empty() {
        empty.to_owned()
    } else {
        items.join(", ")
    }
}

/// Channel letters of the set bits of a channel mask (A = bit 0).
fn channel_list(mask: u32) -> String {
    list_or(
        (0..32u32)
            .filter(|b| mask & (1 << b) != 0)
            .map(unit_name)
            .collect(),
        "none",
    )
}

/// Leg indices of the set bits of a leg mask (leg k = bit k).
fn leg_list(mask: u32) -> String {
    list_or(
        (0..32u32)
            .filter(|b| mask & (1 << b) != 0)
            .map(|b| format!("leg {b}"))
            .collect(),
        "none",
    )
}

/// What a `CMD_NACK`'s `value` says about why the command was refused
/// (docs/icd.md section 7.1, NACK reasons), or `None` where the reason has
/// no detail in `value`.
pub fn nack_detail(reason: Open<NackReason>, value: f32) -> Option<String> {
    let int = as_integer(value);
    match reason.known()? {
        NackReason::TargetUnreachable => Some(match int {
            Some(bits) if bits > 0 => {
                let mut names: Vec<String> = PDG_REASONS
                    .iter()
                    .filter(|(b, _)| bits & b != 0)
                    .map(|(_, n)| (*n).to_owned())
                    .collect();
                let rest = PDG_REASONS.iter().fold(bits, |m, (b, _)| m & !b);
                if rest != 0 {
                    names.push(format!("other bits 0x{rest:02X}"));
                }
                names.join(", ")
            }
            _ => format!("reasons not given (value {value})"),
        }),
        NackReason::NavNotReady => Some(if !value.is_finite() || value < 0.0 {
            format!("undecodable value {value}")
        } else if value > 0.0 {
            format!("position estimate {value:.2} m from the nearest pad")
        } else {
            "navigation not NOMINAL".to_owned()
        }),
        NackReason::FaultActive => Some(match int {
            Some(mask) => format!("active: {}", list_or(fault_names(mask), "none")),
            None => format!("active faults not given (value {value})"),
        }),
        NackReason::SensorsNotReady => Some(match int {
            Some(1) => "a sensor kind is not TRIPLEX".to_owned(),
            Some(2) => "GNSS calibration not complete".to_owned(),
            Some(3) => "a leg sensor does not read closed or is disqualified".to_owned(),
            _ => format!("check UNKNOWN({value})"),
        }),
        _ => None,
    }
}

/// `SENSOR_ISOLATED`'s `value`, `reason × 100 + kind × 10 + unit`.
fn sensor_isolated_detail(value: f32) -> String {
    let Some(n) = as_integer(value) else {
        return format!("undecodable value {value}");
    };
    let (reason, kind, unit) = (n / 100, (n / 10) % 10, n % 10);
    let reason = u8::try_from(reason).map_or_else(
        |_| format!("UNKNOWN({reason})"),
        |r| Open::<IsolationReason>::from_repr(r).to_string(),
    );
    let what = match kind {
        1..=3 => format!("{} {}", SENSOR_KINDS[kind as usize - 1], unit_name(unit)),
        4 => format!("leg {unit}"),
        k => format!("kind UNKNOWN({k}) unit {unit}"),
    };
    format!("{what}, {reason}")
}

/// The decoded `value` of an event, where the ICD gives it a structure:
/// a nack's reason detail ([`nack_detail`]), the stage-3 INFO codes 16-20
/// and the faults 10-18 (docs/icd.md section 7.1). `None` for every other
/// event, whose `value` is a plain number already in the text.
pub fn event_detail(e: &TelemetryEvent) -> Option<String> {
    let v = e.value;
    let int = as_integer(v);
    match e.kind.known()? {
        EventKind::CmdNack => nack_detail(e.nack_reason, v),
        EventKind::Info => match e.code.known()? {
            InfoCode::SensorIsolated => Some(sensor_isolated_detail(v)),
            InfoCode::GnssCalibrated => Some(format!("largest offset {v:.2} m")),
            InfoCode::NavMonitorChange => Some(match int {
                Some(f) => format!("monitors: {}", list_or(monitor_flag_names(f), "none")),
                None => format!("undecodable flags {v}"),
            }),
            InfoCode::LegContact => Some(match int {
                Some(1) => "1 leg closed".to_owned(),
                Some(n) => format!("{n} legs closed"),
                None => format!("undecodable count {v}"),
            }),
            InfoCode::ChannelRejoined => Some(match int {
                Some(c) => format!("channel {}", unit_name(c)),
                None => format!("undecodable channel {v}"),
            }),
            _ => None,
        },
        EventKind::FaultRaised | EventKind::FaultCleared => match e.fault.known()? {
            FaultCode::PlannerOverrun => Some(match int {
                Some(1) => "first plan".to_owned(),
                Some(2) => "re-plan".to_owned(),
                _ => format!("UNKNOWN({v})"),
            }),
            FaultCode::SensorRedundancyLow => Some(match int.and_then(|s| u8::try_from(s).ok()) {
                Some(s) => format!("worst kind {}", Open::<SensorSetStatus>::from_repr(s)),
                None => format!("undecodable status {v}"),
            }),
            FaultCode::NavMonitor => Some(match int {
                Some(f) => format!("monitors: {}", list_or(monitor_flag_names(f), "none")),
                None => format!("undecodable flags {v}"),
            }),
            FaultCode::LegSensorFault => Some(match int {
                Some(m) => format!("disqualified: {}", leg_list(m)),
                None => format!("undecodable legs {v}"),
            }),
            FaultCode::TouchdownDisagree => Some(format!("estimated base height {v:.2} m")),
            FaultCode::ChannelIsolated => Some(match int {
                Some(m) => format!("isolated: {}", channel_list(m)),
                None => format!("undecodable channels {v}"),
            }),
            _ => None,
        },
        _ => None,
    }
}

/// One unit of a sensor kind in [`SensorHealthView`].
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct SensorUnitView {
    /// Unit letter, A first.
    pub unit: &'static str,
    /// `UnitHealth` name, or `UNKNOWN(n)`.
    pub health: String,
    /// `IsolationReason` name (`NONE` while not isolated), or `UNKNOWN(n)`.
    pub isolation: String,
    /// Largest cross-comparison statistic of a pair it belongs to, as a
    /// fraction of its threshold (1 = at the threshold); 0 when not compared.
    pub test_statistic: f32,
    /// Samples (fixes for GNSS) not used since boot.
    pub excluded: u32,
}

/// One sensor kind in [`SensorHealthView`].
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct SensorKindView {
    /// `IMU`, `GNSS` or `ALTIMETER`.
    pub kind: &'static str,
    /// `SensorSetStatus` name, or `UNKNOWN(n)`.
    pub set_status: String,
    /// Units A, B, C.
    pub units: Vec<SensorUnitView>,
}

/// One leg's touchdown switch.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct LegView {
    /// Leg index in the `[geometry]` layout (0 first).
    pub leg: u8,
    /// Raw switch state of the latest `SensorFrame`.
    pub contact: bool,
    /// Disqualified for the rest of the flight (`LEG_SENSOR_FAULT`).
    pub disqualified: bool,
    /// Past the vehicle's `leg_count`: not a leg, shown only because fsw
    /// set one of its flags.
    pub beyond_leg_count: bool,
}

/// `SensorHealth` for display (docs/fdir.md section 8).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct SensorHealthView {
    /// Header.
    #[serde(flatten)]
    pub header: Header,
    /// nav.toml `management.enabled`; false: unit A only, health reads
    /// `NOT_MANAGED`.
    pub management_enabled: bool,
    /// IMU, GNSS, altimeter.
    pub kinds: Vec<SensorKindView>,
    /// The receivers' relative calibration on the pad is complete.
    pub gnss_calibrated: bool,
    /// Per receiver (A, B, C): calibration offset E N U, m.
    pub gnss_calibration_m: [[f32; 3]; 3],
    /// Legs 0..`leg_count`, and any later entry fsw set.
    pub legs: Vec<LegView>,
    /// Debounced closed legs among those not disqualified.
    pub legs_closed: u8,
    /// The vehicle's `leg_count` (this station's vehicle file).
    pub leg_count: u8,
    /// Raw monitor flags.
    pub monitor_flags: u32,
    /// Names of the set monitor flags ([`MONITOR_FLAGS`]; `BIT(n)` beyond).
    pub monitors: Vec<String>,
    /// GNSS position bias estimate b_p, E N U, m.
    pub gnss_bias_m: [f32; 3],
    /// 1-sigma of b_p, m.
    pub gnss_bias_sigma_m: [f32; 3],
    /// Altimeter range bias estimate b_h, m.
    pub altimeter_bias_m: f32,
    /// 1-sigma of b_h, m.
    pub altimeter_bias_sigma_m: f32,
    /// Learned gimbal trim about body x, y, rad.
    pub gimbal_trim_rad: [f32; 2],
    /// Enum fields holding an undefined value (shown as `UNKNOWN(n)`).
    pub unknown_enum_values: usize,
}

impl SensorHealthView {
    /// Builds the view; `leg_count` limits the legs shown (8 at most).
    pub fn new(h: &SensorHealth, meta: &PacketMeta, rx: Duration, leg_count: u8) -> Self {
        let health = [h.imu_health, h.gnss_health, h.altimeter_health];
        let isolation = [h.imu_isolation, h.gnss_isolation, h.altimeter_isolation];
        let stat = [
            h.imu_test_statistic,
            h.gnss_test_statistic,
            h.altimeter_test_statistic,
        ];
        let excluded = [h.imu_excluded, h.gnss_excluded, h.altimeter_excluded];
        let kinds = (0..3)
            .map(|k| SensorKindView {
                kind: SENSOR_KINDS[k],
                set_status: h.set_status[k].to_string(),
                units: (0..3)
                    .map(|u| SensorUnitView {
                        unit: UNIT_NAMES[u],
                        health: health[k][u].to_string(),
                        isolation: isolation[k][u].to_string(),
                        test_statistic: stat[k][u],
                        excluded: excluded[k][u],
                    })
                    .collect(),
            })
            .collect();
        let n = h.leg_contact.len();
        let count = usize::from(leg_count).min(n);
        let shown = (0..n)
            .rev()
            .find(|&i| h.leg_contact[i] || h.leg_disqualified[i])
            .map_or(count, |i| count.max(i + 1));
        let c = h.gnss_calibration_m;
        Self {
            header: Header::new(meta, rx),
            management_enabled: h.management_enabled,
            kinds,
            gnss_calibrated: h.gnss_calibrated,
            gnss_calibration_m: [[c[0], c[1], c[2]], [c[3], c[4], c[5]], [c[6], c[7], c[8]]],
            legs: (0..shown)
                .map(|i| LegView {
                    leg: i as u8,
                    contact: h.leg_contact[i],
                    disqualified: h.leg_disqualified[i],
                    beyond_leg_count: i >= count,
                })
                .collect(),
            legs_closed: h.legs_closed,
            leg_count,
            monitor_flags: h.monitor_flags,
            monitors: monitor_flag_names(h.monitor_flags),
            gnss_bias_m: h.gnss_bias_est_m,
            gnss_bias_sigma_m: h.gnss_bias_sigma_m,
            altimeter_bias_m: h.altimeter_bias_est_m,
            altimeter_bias_sigma_m: h.altimeter_bias_sigma_m,
            gimbal_trim_rad: h.gimbal_trim_rad,
            unknown_enum_values: hs_msgs::Message::unknown_enum_values(h),
        }
    }
}

/// One flight-software channel in [`VoterView`].
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct ChannelView {
    /// Channel letter, A first.
    pub channel: &'static str,
    /// `ChannelState` name, or `UNKNOWN(n)`.
    pub state: String,
    /// `ChannelFault` of its last isolation (`NONE` if never), or `UNKNOWN(n)`.
    pub fault: String,
    /// Tick of the vote that isolated it last; 0 if never.
    pub isolated_tick: u64,
    /// Votes in which its command or digest differed from the majority.
    pub miscompares: u32,
    /// Frames it did not answer within the deadline.
    pub omissions: u32,
    /// Frames sent to it again after 20 ms without an answer.
    pub retransmissions: u32,
    /// Successful re-integrations.
    pub rejoins: u32,
    /// Frames behind the live tick.
    pub lag_frames: u32,
    /// Longest wall time from fan-out to its answer, us.
    pub answer_time_max_us: u32,
    /// Highest `CommandStamp.stamp_seq` it acknowledged.
    pub last_stamp_acked: u32,
    /// Its latest cycle overran the budget (`loop_overrun_mask`).
    pub loop_overrun: bool,
    /// Cycles over budget since boot.
    pub loop_overruns: u32,
    /// Longest planner wait, us.
    pub planner_wait_max_us: u32,
}

/// `VoterStatus` for display (docs/fdir.md sections 5.7 and 8).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct VoterView {
    /// Header.
    #[serde(flatten)]
    pub header: Header,
    /// Channels A, B, C.
    pub channels: Vec<ChannelView>,
    /// `ChannelId` whose downlink was relayed most recently, or `UNKNOWN(n)`.
    pub telemetry_channel: String,
    /// `VoteResult` of the latest vote, or `UNKNOWN(n)`.
    pub last_vote: String,
    /// Frames voted.
    pub votes: u32,
    /// Votes that ended `NO_MAJORITY`.
    pub no_majority_votes: u32,
    /// `PacingMode` name, or `UNKNOWN(n)`.
    pub pacing: String,
    /// Real time: votes every live channel answered after the deadline.
    pub host_overruns: u32,
    /// Raw `loop_overrun_mask` (bits past C included).
    pub loop_overrun_mask: u8,
    /// Enum fields holding an undefined value (shown as `UNKNOWN(n)`).
    pub unknown_enum_values: usize,
}

impl VoterView {
    /// Builds the view.
    pub fn new(v: &VoterStatus, meta: &PacketMeta, rx: Duration) -> Self {
        Self {
            header: Header::new(meta, rx),
            channels: (0..3)
                .map(|c| ChannelView {
                    channel: UNIT_NAMES[c],
                    state: v.channel_state[c].to_string(),
                    fault: v.channel_fault[c].to_string(),
                    isolated_tick: v.isolated_tick[c],
                    miscompares: v.miscompares[c],
                    omissions: v.omissions[c],
                    retransmissions: v.retransmissions[c],
                    rejoins: v.rejoins[c],
                    lag_frames: v.lag_frames[c],
                    answer_time_max_us: v.answer_time_max_us[c],
                    last_stamp_acked: v.last_stamp_acked[c],
                    loop_overrun: v.loop_overrun_mask & (1 << c) != 0,
                    loop_overruns: v.loop_overruns[c],
                    planner_wait_max_us: v.planner_wait_max_us[c],
                })
                .collect(),
            telemetry_channel: v.telemetry_channel.to_string(),
            last_vote: v.last_vote.to_string(),
            votes: v.votes,
            no_majority_votes: v.no_majority_votes,
            pacing: v.pacing.to_string(),
            host_overruns: v.host_overruns,
            loop_overrun_mask: v.loop_overrun_mask,
            unknown_enum_values: hs_msgs::Message::unknown_enum_values(v),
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

    // ---- stage 3 ----

    fn info(code: InfoCode, value: f32) -> TelemetryEvent {
        TelemetryEvent {
            kind: EventKind::Info.into(),
            code: code.into(),
            value,
            ..Default::default()
        }
    }

    fn fault(kind: EventKind, f: FaultCode, value: f32) -> TelemetryEvent {
        TelemetryEvent {
            kind: kind.into(),
            fault: f.into(),
            value,
            ..Default::default()
        }
    }

    fn nack(reason: NackReason, value: f32) -> TelemetryEvent {
        TelemetryEvent {
            kind: EventKind::CmdNack.into(),
            cmd_opcode: hs_msgs::CommandOpcode::Launch.into(),
            cmd_seq: 4,
            nack_reason: reason.into(),
            value,
            ..Default::default()
        }
    }

    #[test]
    fn stage3_info_events_are_decoded() {
        // reason 1 (CROSS_COMPARE) x 100 + kind 2 (GNSS) x 10 + unit 2 (C).
        let e = info(InfoCode::SensorIsolated, 122.0);
        assert_eq!(
            describe_event(&e),
            "SENSOR_ISOLATED (value 122.000): GNSS C, CROSS_COMPARE"
        );
        let cases = [
            (info(InfoCode::SensorIsolated, 211.0), "IMU B, IMPLAUSIBLE"),
            (
                info(InfoCode::SensorIsolated, 330.0),
                "ALTIMETER A, TIE_BREAK",
            ),
            (info(InfoCode::SensorIsolated, 422.0), "GNSS C, CALIBRATION"),
            (info(InfoCode::SensorIsolated, 547.0), "leg 7, STUCK_CLOSED"),
            (info(InfoCode::SensorIsolated, 640.0), "leg 0, OPEN_ON_PAD"),
            // A reason and a kind this build does not define.
            (
                info(InfoCode::SensorIsolated, 951.0),
                "kind UNKNOWN(5) unit 1, UNKNOWN(9)",
            ),
            (
                info(InfoCode::SensorIsolated, 12.5),
                "undecodable value 12.5",
            ),
            (
                info(InfoCode::GnssCalibrated, 0.4375),
                "largest offset 0.44 m",
            ),
            (
                info(InfoCode::NavMonitorChange, 5.0),
                "monitors: GNSS_BIAS, GNSS_INNOVATIONS",
            ),
            (info(InfoCode::NavMonitorChange, 0.0), "monitors: none"),
            (info(InfoCode::NavMonitorChange, 16.0), "monitors: BIT(4)"),
            (info(InfoCode::LegContact, 1.0), "1 leg closed"),
            (info(InfoCode::LegContact, 3.0), "3 legs closed"),
            (info(InfoCode::ChannelRejoined, 1.0), "channel B"),
            (info(InfoCode::ChannelRejoined, 3.0), "channel unit 3"),
        ];
        for (e, want) in cases {
            assert_eq!(event_detail(&e).as_deref(), Some(want), "{e:?}");
            let v = EventView::new(&e, &PacketMeta::default(), Duration::ZERO);
            assert_eq!(v.detail.as_deref(), Some(want));
            assert!(v.text.ends_with(want), "{}", v.text);
        }
    }

    #[test]
    fn stage2_events_keep_their_text() {
        // Codes before stage 3 carry no decoded detail: their text is as before.
        for code in [
            InfoCode::HardImpact,
            InfoCode::DivertAbandoned,
            InfoCode::Touchdown,
        ] {
            let e = info(code, 2.0);
            assert_eq!(event_detail(&e), None);
            assert_eq!(describe_event(&e), format!("{} (value 2.000)", code.name()));
            let json =
                serde_json::to_value(EventView::new(&e, &PacketMeta::default(), Duration::ZERO))
                    .unwrap();
            assert!(json.get("detail").is_none());
        }
        let e = fault(EventKind::FaultRaised, FaultCode::NavInvalid, 3.0);
        assert_eq!(
            describe_event(&e),
            "fault raised: NAV_INVALID (value 3.000)"
        );
        let e = nack(NackReason::InvalidInMode, 0.0);
        assert_eq!(
            describe_event(&e),
            "nack LAUNCH #4 (UPLINK): INVALID_IN_MODE"
        );
    }

    #[test]
    fn stage3_faults_and_planner_overrun_are_decoded() {
        use EventKind::{FaultCleared, FaultRaised};
        let named: Vec<_> = FaultCode::ALL[10..].iter().map(|c| c.name()).collect();
        assert_eq!(
            named,
            [
                "PLANNER_OVERRUN",
                "IMU_DISAGREE",
                "GNSS_DISAGREE",
                "ALTIMETER_DISAGREE",
                "SENSOR_REDUNDANCY_LOW",
                "NAV_MONITOR",
                "LEG_SENSOR_FAULT",
                "TOUCHDOWN_DISAGREE",
                "CHANNEL_ISOLATED"
            ]
        );
        let cases = [
            (
                fault(FaultRaised, FaultCode::PlannerOverrun, 1.0),
                Some("first plan"),
            ),
            (
                fault(FaultCleared, FaultCode::PlannerOverrun, 2.0),
                Some("re-plan"),
            ),
            (fault(FaultRaised, FaultCode::GnssDisagree, 1.7), None),
            (
                fault(FaultRaised, FaultCode::SensorRedundancyLow, 4.0),
                Some("worst kind SIMPLEX"),
            ),
            (
                fault(FaultRaised, FaultCode::SensorRedundancyLow, 9.0),
                Some("worst kind UNKNOWN(9)"),
            ),
            (
                fault(FaultRaised, FaultCode::NavMonitor, 1.0),
                Some("monitors: GNSS_BIAS"),
            ),
            (
                fault(FaultRaised, FaultCode::LegSensorFault, 5.0),
                Some("disqualified: leg 0, leg 2"),
            ),
            (
                fault(FaultRaised, FaultCode::TouchdownDisagree, 0.42),
                Some("estimated base height 0.42 m"),
            ),
            (
                fault(FaultRaised, FaultCode::ChannelIsolated, 2.0),
                Some("isolated: B"),
            ),
            (
                fault(FaultCleared, FaultCode::ChannelIsolated, 5.0),
                Some("isolated: A, C"),
            ),
        ];
        for (e, want) in cases {
            assert_eq!(event_detail(&e).as_deref(), want, "{e:?}");
        }
        let e = fault(FaultRaised, FaultCode::ChannelIsolated, 2.0);
        assert_eq!(
            describe_event(&e),
            "fault raised: CHANNEL_ISOLATED (value 2.000): isolated: B"
        );
        let e = fault(FaultRaised, FaultCode::PlannerOverrun, 1.0);
        assert_eq!(
            describe_event(&e),
            "fault raised: PLANNER_OVERRUN (value 1.000): first plan"
        );
        // A raised fault this build does not define has no detail.
        let mut e = fault(FaultRaised, FaultCode::None, 1.0);
        e.fault = Open::Unknown(19);
        assert_eq!(event_detail(&e), None);
        assert_eq!(
            describe_event(&e),
            "fault raised: UNKNOWN(19) (value 1.000)"
        );
    }

    #[test]
    fn nack_values_say_why() {
        let fa = (1u32 << (FaultCode::NavInvalid.to_repr() - 1))
            | (1 << (FaultCode::PropellantLow.to_repr() - 1));
        let cases = [
            (
                NackReason::FaultActive,
                fa as f32,
                Some("active: PROPELLANT_LOW, NAV_INVALID"),
            ),
            (NackReason::FaultActive, 0.0, Some("active: none")),
            (
                NackReason::TargetUnreachable,
                0x0C as f32,
                Some("glide slope, propellant"),
            ),
            (
                NackReason::TargetUnreachable,
                0x81 as f32,
                Some("invalid input, other bits 0x80"),
            ),
            (
                NackReason::TargetUnreachable,
                0.0,
                Some("reasons not given (value 0)"),
            ),
            (NackReason::NavNotReady, 0.0, Some("navigation not NOMINAL")),
            (
                NackReason::NavNotReady,
                12.25,
                Some("position estimate 12.25 m from the nearest pad"),
            ),
            (
                NackReason::NavNotReady,
                f32::NAN,
                Some("undecodable value NaN"),
            ),
            (
                NackReason::NavNotReady,
                f32::INFINITY,
                Some("undecodable value inf"),
            ),
            (NackReason::NavNotReady, -2.0, Some("undecodable value -2")),
            (
                NackReason::SensorsNotReady,
                1.0,
                Some("a sensor kind is not TRIPLEX"),
            ),
            (
                NackReason::SensorsNotReady,
                2.0,
                Some("GNSS calibration not complete"),
            ),
            (
                NackReason::SensorsNotReady,
                3.0,
                Some("a leg sensor does not read closed or is disqualified"),
            ),
            (NackReason::SensorsNotReady, 7.0, Some("check UNKNOWN(7)")),
            (NackReason::InvalidInMode, 0.0, None),
            (NackReason::UnknownPad, 0.0, None),
        ];
        for (reason, value, want) in cases {
            assert_eq!(
                nack_detail(reason.into(), value).as_deref(),
                want,
                "{reason:?}"
            );
        }
        assert_eq!(nack_detail(Open::Unknown(200), 3.0), None);
        let v = EventView::new(
            &nack(NackReason::FaultActive, fa as f32),
            &PacketMeta::default(),
            Duration::ZERO,
        );
        assert_eq!(
            v.text,
            "nack LAUNCH #4 (UPLINK): FAULT_ACTIVE: active: PROPELLANT_LOW, NAV_INVALID"
        );
        assert_eq!(v.nack_reason.as_deref(), Some("FAULT_ACTIVE"));
    }

    fn health() -> SensorHealth {
        use hs_msgs::UnitHealth;
        let mut h = SensorHealth {
            management_enabled: true,
            set_status: [
                SensorSetStatus::Triplex.into(),
                SensorSetStatus::Duplex.into(),
                SensorSetStatus::Simplex.into(),
            ],
            gnss_calibrated: true,
            gnss_calibration_m: [0.1, 0.2, 0.3, 1.1, 1.2, 1.3, 2.1, 2.2, 2.3],
            legs_closed: 3,
            monitor_flags: 0b1001,
            gnss_bias_est_m: [0.5, -0.25, 1.0],
            gnss_bias_sigma_m: [0.3, 0.3, 0.6],
            altimeter_bias_est_m: 0.02,
            altimeter_bias_sigma_m: 0.01,
            gimbal_trim_rad: [0.001, -0.002],
            ..Default::default()
        };
        h.gnss_health[2] = UnitHealth::Isolated.into();
        h.gnss_isolation[2] = IsolationReason::CrossCompare.into();
        h.gnss_test_statistic = [0.2, 1.4, 0.0];
        h.gnss_excluded = [1, 0, 57];
        h.leg_contact[..3].fill(true);
        h.leg_disqualified[3] = true;
        h
    }

    #[test]
    fn sensor_health_view() {
        let v = SensorHealthView::new(&health(), &PacketMeta::default(), Duration::ZERO, 4);
        assert!(v.management_enabled);
        let kinds: Vec<_> = v
            .kinds
            .iter()
            .map(|k| (k.kind, k.set_status.as_str()))
            .collect();
        assert_eq!(
            kinds,
            [
                ("IMU", "TRIPLEX"),
                ("GNSS", "DUPLEX"),
                ("ALTIMETER", "SIMPLEX")
            ]
        );
        let c = &v.kinds[1].units[2];
        assert_eq!(
            (
                c.unit,
                c.health.as_str(),
                c.isolation.as_str(),
                c.test_statistic,
                c.excluded
            ),
            ("C", "ISOLATED", "CROSS_COMPARE", 0.0, 57)
        );
        assert_eq!(v.kinds[1].units[1].test_statistic, 1.4);
        assert_eq!(v.kinds[0].units[0].health, "NOT_MANAGED");
        assert_eq!(v.kinds[0].units[0].isolation, "NONE");
        assert_eq!(v.gnss_calibration_m[1], [1.1, 1.2, 1.3]);
        assert_eq!(v.monitors, ["GNSS_BIAS", "ALTIMETER_INNOVATIONS"]);
        assert_eq!(v.legs.len(), 4);
        assert!(v.legs[..3].iter().all(|l| l.contact && !l.disqualified));
        assert!(!v.legs[3].contact && v.legs[3].disqualified);
        assert_eq!(v.legs_closed, 3);
        let json = serde_json::to_value(&v).unwrap();
        assert_eq!(json["kinds"][1]["units"][2]["isolation"], "CROSS_COMPARE");
        assert_eq!(json["gnss_bias_m"][2], 1.0);
        // Each estimate with its own sigma, not swapped.
        assert_eq!(v.gnss_bias_m, [0.5, -0.25, 1.0]);
        assert_eq!(v.gnss_bias_sigma_m, [0.3, 0.3, 0.6]);
        assert_eq!((v.altimeter_bias_m, v.altimeter_bias_sigma_m), (0.02, 0.01));
        assert_eq!(json["unknown_enum_values"], 0);

        // A leg flag past leg_count is shown, marked as not a leg.
        let mut h = health();
        h.leg_contact[6] = true;
        let v = SensorHealthView::new(&h, &PacketMeta::default(), Duration::ZERO, 4);
        assert_eq!(v.legs.len(), 7);
        assert!(v.legs[6].contact && v.legs[6].beyond_leg_count);
        assert!(!v.legs[3].beyond_leg_count && v.legs[4].beyond_leg_count);
    }

    /// Encodes `m`, sets the `from_end`-th byte before the CRC (1 = the last
    /// one) to `raw`, fixes the CRC and decodes it again.
    fn with_raw_byte<M: hs_msgs::Message>(m: &M, from_end: usize, raw: u8) -> (Vec<u8>, M) {
        use hs_msgs::crc16_ccitt_false;
        let mut buf = vec![0u8; M::PACKET_SIZE];
        m.encode_into(&PacketMeta::default(), &mut buf).unwrap();
        let n = buf.len();
        buf[n - 2 - from_end] = raw;
        let crc = crc16_ccitt_false(&buf[..n - 2]);
        buf[n - 2..].copy_from_slice(&crc.to_be_bytes());
        let (d, _) = M::decode(&buf).expect("open message accepts an undefined enum value");
        (buf, d)
    }

    #[test]
    fn sensor_health_unknown_values_are_shown() {
        use hs_msgs::{Message, UnitHealth};
        let mut h = health();
        h.set_status[0] = Open::Unknown(17);
        h.imu_health[1] = Open::Unknown(250);
        h.altimeter_isolation[0] = Open::Unknown(7);
        // Through the wire: the open decoder keeps the raw values.
        let bytes = h.encode(&PacketMeta::default()).to_vec();
        let (d, _) = SensorHealth::decode(&bytes).unwrap();
        assert_eq!(d.unknown_enum_values(), 3);
        assert_eq!(d.encode(&PacketMeta::default()).to_vec(), bytes);
        let v = SensorHealthView::new(&d, &PacketMeta::default(), Duration::ZERO, 4);
        assert_eq!(v.kinds[0].set_status, "UNKNOWN(17)");
        assert_eq!(v.kinds[0].units[1].health, "UNKNOWN(250)");
        assert_eq!(v.kinds[2].units[0].isolation, "UNKNOWN(7)");
        assert_eq!(v.kinds[1].units[2].health, UnitHealth::Isolated.name());
        assert_eq!(v.unknown_enum_values, 3);
    }

    fn voter() -> VoterStatus {
        use hs_msgs::{ChannelFault, ChannelId, ChannelState, PacingMode, VoteResult};
        VoterStatus {
            channel_state: [
                ChannelState::Live.into(),
                ChannelState::Isolated.into(),
                ChannelState::CatchingUp.into(),
            ],
            channel_fault: [
                ChannelFault::None.into(),
                ChannelFault::Exited.into(),
                ChannelFault::DigestMiscompare.into(),
            ],
            isolated_tick: [0, 41_230, 20_000],
            miscompares: [0, 0, 1],
            omissions: [0, 3, 0],
            retransmissions: [2, 0, 1],
            rejoins: [0, 0, 1],
            lag_frames: [0, 120, 9],
            answer_time_max_us: [812, 920, 15_000],
            telemetry_channel: ChannelId::A.into(),
            last_vote: VoteResult::DuplexAgree.into(),
            votes: 4123,
            no_majority_votes: 0,
            pacing: PacingMode::Realtime.into(),
            last_stamp_acked: [5, 3, 5],
            loop_overrun_mask: 0b001,
            loop_overruns: [2, 0, 0],
            host_overruns: 1,
            planner_wait_max_us: [31_000, 0, 44_000],
        }
    }

    #[test]
    fn voter_view() {
        let v = VoterView::new(&voter(), &PacketMeta::default(), Duration::ZERO);
        let ch: Vec<_> = v
            .channels
            .iter()
            .map(|c| {
                (
                    c.channel,
                    c.state.as_str(),
                    c.fault.as_str(),
                    c.isolated_tick,
                )
            })
            .collect();
        assert_eq!(
            ch,
            [
                ("A", "LIVE", "NONE", 0),
                ("B", "ISOLATED", "EXITED", 41_230),
                ("C", "CATCHING_UP", "DIGEST_MISCOMPARE", 20_000)
            ]
        );
        assert!(v.channels[0].loop_overrun && !v.channels[1].loop_overrun);
        assert_eq!(v.channels[2].planner_wait_max_us, 44_000);
        assert_eq!(v.channels[1].lag_frames, 120);
        assert_eq!(v.channels[1].last_stamp_acked, 3);
        assert_eq!(
            (
                v.last_vote.as_str(),
                v.pacing.as_str(),
                v.telemetry_channel.as_str()
            ),
            ("DUPLEX_AGREE", "REALTIME", "A")
        );
        assert_eq!((v.votes, v.host_overruns), (4123, 1));
        let json = serde_json::to_value(&v).unwrap();
        assert_eq!(json["channels"][1]["fault"], "EXITED");
        assert_eq!(json["channels"][0]["loop_overrun"], true);
    }

    #[test]
    fn voter_unknown_values_are_shown() {
        // Bytes after pacing, before the CRC: last_stamp_acked 12,
        // loop_overrun_mask 1, loop_overruns 12, host_overruns 4,
        // planner_wait_max_us 12. Before pacing: votes and
        // no_majority_votes (u32 each), and before them last_vote.
        let tail = 12 + 1 + 12 + 4 + 12;
        let (bytes, d) = with_raw_byte(&voter(), tail + 1, 9);
        assert_eq!(d.pacing, Open::Unknown(9));
        let (_, d2) = with_raw_byte(&d, tail + 1 + 4 + 4 + 1, 200);
        assert_eq!(d2.last_vote, Open::Unknown(200));
        let mut s = d2;
        s.channel_state[2] = Open::Unknown(4);
        s.telemetry_channel = Open::Unknown(3);
        let v = VoterView::new(&s, &PacketMeta::default(), Duration::ZERO);
        assert_eq!(v.pacing, "UNKNOWN(9)");
        assert_eq!(v.last_vote, "UNKNOWN(200)");
        assert_eq!(v.channels[2].state, "UNKNOWN(4)");
        assert_eq!(v.telemetry_channel, "UNKNOWN(3)");
        assert_eq!(v.unknown_enum_values, 4);
        // The raw value survives a re-encode.
        assert_eq!(d.encode(&PacketMeta::default()).to_vec(), bytes);
    }
}
