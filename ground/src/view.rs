//! JSON views of decoded packets for the dashboard, logs and CSV export.
//!
//! `hs-msgs` is `no_std` without serde, so the ground station owns these
//! display types. Enum values are rendered by their ICD names.

use std::time::Duration;

use hs_msgs::{
    Command, EventKind, FaultCode, PacketMeta, TelemetryEvent, TelemetryState, TruthState,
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
pub fn fault_names(mask: u32) -> Vec<&'static str> {
    FaultCode::ALL
        .iter()
        .filter(|f| f.to_repr() > 0 && f.to_repr() <= 32)
        .filter(|f| mask & (1u32 << (f.to_repr() - 1)) != 0)
        .map(|f| f.name())
        .collect()
}

/// `TelemetryState` for display.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct StateView {
    /// Header.
    #[serde(flatten)]
    pub header: Header,
    /// Flight mode name.
    pub mode: &'static str,
    /// Raw fault bitmask.
    pub active_faults: u32,
    /// Names of active faults.
    pub faults: Vec<&'static str>,
    /// Base altitude above the pad (docs/icd.md section 1), m. Reads 0 on the pad.
    pub altitude_m: f64,
    /// Estimated CoM position, world ENU, m (not the altitude).
    pub position_m: [f32; 3],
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
            mode: s.mode.name(),
            active_faults: s.active_faults,
            faults: fault_names(s.active_faults),
            position_m: s.position_est_m,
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
        }
    }
}

/// `TelemetryEvent` for display.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct EventView {
    /// Header.
    #[serde(flatten)]
    pub header: Header,
    /// Event counter.
    pub event_id: u32,
    /// Event kind name.
    pub kind: &'static str,
    /// Severity name.
    pub severity: &'static str,
    /// One-line human-readable description.
    pub text: String,
    /// MODE_CHANGE: previous mode.
    pub mode_from: &'static str,
    /// MODE_CHANGE: new mode.
    pub mode_to: &'static str,
    /// Fault name.
    pub fault: &'static str,
    /// Command sequence number.
    pub cmd_seq: u32,
    /// Command opcode name.
    pub cmd_opcode: &'static str,
    /// Command source name.
    pub cmd_source: &'static str,
    /// Nack reason name.
    pub nack_reason: &'static str,
    /// INFO code name (`NONE` for other kinds; docs/icd.md section 7.1).
    pub code: &'static str,
    /// Numeric detail.
    pub value: f32,
}

/// Human-readable one-liner for an event.
pub fn describe_event(e: &TelemetryEvent) -> String {
    match e.kind {
        EventKind::Info => format!("{} (value {})", e.code, e.value),
        EventKind::ModeChange => format!("mode {} -> {}", e.mode_from, e.mode_to),
        EventKind::FaultRaised => format!("fault raised: {} (value {})", e.fault, e.value),
        EventKind::FaultCleared => format!("fault cleared: {}", e.fault),
        EventKind::CmdAck => format!("ack {} #{} ({})", e.cmd_opcode, e.cmd_seq, e.cmd_source),
        EventKind::CmdNack => format!(
            "nack {} #{} ({}): {}",
            e.cmd_opcode, e.cmd_seq, e.cmd_source, e.nack_reason
        ),
    }
}

impl EventView {
    /// Builds the view.
    pub fn new(e: &TelemetryEvent, meta: &PacketMeta, rx: Duration) -> Self {
        Self {
            header: Header::new(meta, rx),
            event_id: e.event_id,
            kind: e.kind.name(),
            severity: e.severity.name(),
            text: describe_event(e),
            mode_from: e.mode_from.name(),
            mode_to: e.mode_to.name(),
            fault: e.fault.name(),
            cmd_seq: e.cmd_seq,
            cmd_opcode: e.cmd_opcode.name(),
            cmd_source: e.cmd_source.name(),
            nack_reason: e.nack_reason.name(),
            code: e.code.name(),
            value: e.value,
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
            kind: EventKind::Info,
            code: InfoCode::HardImpact,
            value: 3.5,
            ..Default::default()
        };
        assert_eq!(describe_event(&e), "HARD_IMPACT (value 3.5)");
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
                "IMU_DEGRADED"
            ]
        );
    }

    #[test]
    fn unknown_info_code_is_rejected_on_decode() {
        use hs_msgs::{crc16_ccitt_false, decode_any, InfoCode, PacketMeta};
        let e = TelemetryEvent {
            kind: EventKind::Info,
            code: InfoCode::ImuDegraded,
            ..Default::default()
        };
        let mut buf = e.encode(&PacketMeta::default());
        let n = buf.len();
        assert!(decode_any(&buf).is_ok());
        // `code` is the u32 before the f32 `value` and the CRC; 9 -> 10 is undefined.
        let at = n - 2 - 4 - 1;
        assert_eq!(buf[at], 9);
        buf[at] = 10;
        let crc = crc16_ccitt_false(&buf[..n - 2]);
        buf[n - 2..].copy_from_slice(&crc.to_be_bytes());
        assert!(decode_any(&buf).is_err());
    }

    #[test]
    fn faults_from_mask() {
        assert!(fault_names(0).is_empty());
        assert_eq!(fault_names(0b1), vec!["IMU_INVALID"]);
        assert_eq!(fault_names(1 << 7), vec!["PROPELLANT_LOW"]);
    }
}
