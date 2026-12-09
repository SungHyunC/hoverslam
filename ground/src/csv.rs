//! CSV export of a recording: one file per packet type.
//!
//! `export` decodes every record and writes `state.csv`, `events.csv`,
//! `truth.csv`, `uplink.csv`, `plans.csv` (one row per `GuidancePlan`
//! point) and `nav_error.csv` (navigation estimate minus truth with the
//! filter's sigmas, one row per state that has truth; see [`crate::naverr`];
//! `err_*` = estimate − truth = −δx of docs/nav.md §2, which
//! `tools/nav/check_flight.py` also uses, so its errors have the other sign),
//! `sensor_health.csv` (`SensorHealth`) and `voter.csv` (`VoterStatus`)
//! into a directory. Rejected datagrams are
//! counted, not exported. Enum columns hold the ICD name, or `UNKNOWN(n)` for
//! a value this build does not define; kind-specific event columns are empty
//! for kinds they do not belong to (docs/icd.md section 7).

use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::Path;

use hs_msgs::{decode_any, AnyPacket};

use crate::naverr::{NavErrorTracker, NavErrorView};
use crate::recording::Record;
use crate::vehicle::VehicleConfig;
use crate::view::{describe_event, Attitude, EventFields};

/// Row counts written by [`export`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ExportSummary {
    /// `TelemetryState` rows.
    pub states: u64,
    /// `TelemetryEvent` rows.
    pub events: u64,
    /// `TruthState` rows.
    pub truths: u64,
    /// Uplinked `Command` rows.
    pub uplinks: u64,
    /// `GuidancePlan` packets (each writes one row per valid point).
    pub plans: u64,
    /// `nav_error.csv` rows (states paired with truth).
    pub nav_errors: u64,
    /// `sensor_health.csv` rows (`SensorHealth`).
    pub sensor_health: u64,
    /// `voter.csv` rows (`VoterStatus`).
    pub voter: u64,
    /// Records that failed to decode.
    pub rejected: u64,
    /// Undefined enum values written as `UNKNOWN(n)` (open messages).
    pub unknown_enum_values: u64,
}

const STATE_HEADER: &str =
    "rx_s,seq,tick,met_s,mode,active_faults,altitude_m,com_x_m,com_y_m,com_z_m,\
vel_x_mps,vel_y_mps,vel_z_mps,q_w,q_x,q_y,q_z,tilt_deg,rate_x_radps,rate_y_radps,rate_z_radps,\
engine_on,throttle,gimbal_x_rad,gimbal_y_rad,mass_kg,target_altitude_m,cycle_count,\
exec_time_last_us,exec_time_max_us,overruns,last_cmd_seq,events_dropped,nav_status,\
pos_sigma_e_m,pos_sigma_n_m,pos_sigma_u_m,vel_sigma_e_mps,vel_sigma_n_mps,vel_sigma_u_mps,\
att_sigma_x_rad,att_sigma_y_rad,att_sigma_z_rad,accel_bias_x_mps2,accel_bias_y_mps2,\
accel_bias_z_mps2,gyro_bias_x_radps,gyro_bias_y_radps,gyro_bias_z_radps,gnss_pos_accepted,\
gnss_pos_rejected,gnss_vel_accepted,gnss_vel_rejected,altimeter_accepted,altimeter_rejected,\
gnss_late,altimeter_late,zupt_accepted,zupt_rejected,nav_resets,target_pad_id,guidance_status,guidance_plan_id,time_to_go_s,predicted_touchdown_valid,\
predicted_touchdown_e_m,predicted_touchdown_n_m";
const EVENT_HEADER: &str = "rx_s,seq,tick,met_s,event_id,kind,severity,mode_from,mode_to,fault,\
cmd_seq,cmd_opcode,cmd_source,nack_reason,code,value,text";
const TRUTH_HEADER: &str =
    "rx_s,seq,tick,met_s,altitude_m,com_x_m,com_y_m,com_z_m,vel_x_mps,vel_y_mps,\
vel_z_mps,q_w,q_x,q_y,q_z,rate_x_radps,rate_y_radps,rate_z_radps,mass_kg,thrust_n,\
gimbal_x_rad,gimbal_y_rad,ground_contact";
const UPLINK_HEADER: &str =
    "rx_s,seq,tick,met_s,cmd_seq,opcode,target_altitude_m,hover_duration_s,pad_id";
const NAV_ERROR_HEADER: &str = "rx_s,seq,tick,met_s,mode,nav_status,err_pos_e_m,err_pos_n_m,err_pos_u_m,err_vel_e_mps,err_vel_n_mps,err_vel_u_mps,err_att_x_rad,err_att_y_rad,err_att_z_rad,pos_sigma_e_m,pos_sigma_n_m,pos_sigma_u_m,vel_sigma_e_mps,vel_sigma_n_mps,vel_sigma_u_mps,att_sigma_x_rad,att_sigma_y_rad,att_sigma_z_rad,truth_offset_ticks";
const PLAN_HEADER: &str = "rx_s,seq,tick,met_s,plan_id,target_pad_id,status,plan_met_s,\
point_count,point,t_s,pos_e_m,pos_n_m,pos_u_m";

/// `sensor_health.csv` header: per kind the set status, per unit its
/// health, isolation reason, test statistic and excluded count, then the
/// calibration, the legs, the monitors and the bias estimates.
pub fn sensor_health_header() -> String {
    let mut h = vec!["rx_s,seq,tick,met_s,management_enabled".to_owned()];
    let kinds = ["imu", "gnss", "alt"];
    h.extend(kinds.iter().map(|k| format!("{k}_set")));
    for k in kinds {
        for u in ["a", "b", "c"] {
            h.push(format!(
                "{k}_{u}_health,{k}_{u}_isolation,{k}_{u}_stat,{k}_{u}_excluded"
            ));
        }
    }
    h.push("gnss_calibrated".to_owned());
    for u in ["a", "b", "c"] {
        h.push(format!(
            "gnss_cal_{u}_e_m,gnss_cal_{u}_n_m,gnss_cal_{u}_u_m"
        ));
    }
    h.extend((0..8).map(|l| format!("leg{l}_contact")));
    h.extend((0..8).map(|l| format!("leg{l}_disqualified")));
    h.push(
        "legs_closed,monitor_flags,gnss_bias_e_m,gnss_bias_n_m,gnss_bias_u_m,\
gnss_bias_sigma_e_m,gnss_bias_sigma_n_m,gnss_bias_sigma_u_m,alt_bias_m,alt_bias_sigma_m,\
gimbal_trim_x_rad,gimbal_trim_y_rad"
            .to_owned(),
    );
    h.join(",")
}

/// `voter.csv` header: per channel its state and counters, then the vote.
pub fn voter_header() -> String {
    let mut h = vec!["rx_s,seq,tick,met_s".to_owned()];
    for c in ["a", "b", "c"] {
        h.push(format!(
            "{c}_state,{c}_fault,{c}_isolated_tick,{c}_miscompares,{c}_omissions,\
{c}_retransmissions,{c}_rejoins,{c}_lag_frames,{c}_answer_time_max_us,{c}_last_stamp_acked,\
{c}_loop_overruns,{c}_planner_wait_max_us"
        ));
    }
    h.push(
        "telemetry_channel,last_vote,votes,no_majority_votes,pacing,loop_overrun_mask,host_overruns"
            .to_owned(),
    );
    h.join(",")
}

fn join<T: std::fmt::Display>(v: &[T]) -> String {
    v.iter()
        .map(ToString::to_string)
        .collect::<Vec<_>>()
        .join(",")
}

/// Empty for "not provided".
fn opt3(v: &[Option<f32>; 3]) -> String {
    v.iter()
        .map(|x| x.map(|x| x.to_string()).unwrap_or_default())
        .collect::<Vec<_>>()
        .join(",")
}

fn write_nav_error<W: Write>(w: &mut W, e: &NavErrorView) -> io::Result<()> {
    writeln!(
        w,
        "{},{},{},{},{},{},{},{},{},{},{},{},{}",
        e.header.rx_s,
        e.header.seq,
        e.header.tick,
        e.header.met_s,
        e.mode,
        e.nav_status,
        join(&e.position_m),
        join(&e.velocity_mps),
        join(&e.attitude_rad),
        opt3(&e.position_sigma_m),
        opt3(&e.velocity_sigma_mps),
        opt3(&e.attitude_sigma_rad),
        e.truth_offset_ticks,
    )
}

/// Quotes a field if needed (RFC 4180).
fn quote(s: &str) -> String {
    if s.contains([',', '"', '\n']) {
        format!("\"{}\"", s.replace('"', "\"\""))
    } else {
        s.to_owned()
    }
}

/// Writes the five CSV files into `dir` (created if missing). Altitude is
/// the base height above the pad (docs/icd.md section 1) using `vehicle`;
/// `com_*` columns are the CoM position.
pub fn export(
    records: &[Record],
    dir: &Path,
    vehicle: &VehicleConfig,
) -> io::Result<ExportSummary> {
    std::fs::create_dir_all(dir)?;
    let open = |name: &str, header: &str| -> io::Result<BufWriter<File>> {
        let mut w = BufWriter::new(File::create(dir.join(name))?);
        writeln!(w, "{header}")?;
        Ok(w)
    };
    let mut state = open("state.csv", STATE_HEADER)?;
    let mut events = open("events.csv", EVENT_HEADER)?;
    let mut truth = open("truth.csv", TRUTH_HEADER)?;
    let mut uplink = open("uplink.csv", UPLINK_HEADER)?;
    let mut plans = open("plans.csv", PLAN_HEADER)?;
    let mut nav_error = open("nav_error.csv", NAV_ERROR_HEADER)?;
    let mut health = open("sensor_health.csv", &sensor_health_header())?;
    let mut voter = open("voter.csv", &voter_header())?;
    let mut tracker = NavErrorTracker::new();
    let mut errors = Vec::new();
    let mut sum = ExportSummary::default();

    for r in records {
        let Ok((packet, m)) = decode_any(&r.bytes) else {
            sum.rejected += 1;
            continue;
        };
        sum.unknown_enum_values += packet.unknown_enum_values() as u64;
        let head = format!(
            "{},{},{},{}",
            r.rx.as_secs_f64(),
            m.seq_count,
            m.tick,
            m.met_us as f64 * 1e-6
        );
        match packet {
            AnyPacket::TelemetryState(s) => {
                let tilt = Attitude::from_quaternion(s.attitude_est_q.map(f64::from)).tilt_deg;
                writeln!(
                    state,
                    "{head},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}\
                     ,{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
                    s.mode,
                    s.active_faults,
                    vehicle.base_altitude(
                        f64::from(s.position_est_m[2]),
                        s.attitude_est_q.map(f64::from)
                    ),
                    join(&s.position_est_m),
                    join(&s.velocity_est_mps),
                    join(&s.attitude_est_q),
                    tilt,
                    join(&s.body_rate_est_radps),
                    u8::from(s.engine_on_cmd),
                    s.throttle_cmd,
                    join(&s.gimbal_angle_cmd_rad),
                    s.mass_est_kg,
                    s.target_altitude_m,
                    s.cycle_count,
                    s.exec_time_last_us,
                    s.exec_time_max_us,
                    s.overruns,
                    s.last_cmd_seq,
                    s.events_dropped,
                    s.nav_status,
                    join(&s.position_sigma_m),
                    join(&s.velocity_sigma_mps),
                    join(&s.attitude_sigma_rad),
                    join(&s.accel_bias_est_mps2),
                    join(&s.gyro_bias_est_radps),
                    s.gnss_pos_accepted,
                    s.gnss_pos_rejected,
                    s.gnss_vel_accepted,
                    s.gnss_vel_rejected,
                    s.altimeter_accepted,
                    s.altimeter_rejected,
                    s.gnss_late,
                    s.altimeter_late,
                    s.zupt_accepted,
                    s.zupt_rejected,
                    s.nav_resets,
                    s.target_pad_id,
                    s.guidance_status,
                    s.guidance_plan_id,
                    s.time_to_go_s,
                    u8::from(s.predicted_touchdown_valid),
                    join(&s.predicted_touchdown_m),
                )?;
                sum.states += 1;
                errors.extend(tracker.on_state(&s, &m, r.rx));
            }
            AnyPacket::TelemetryEvent(e) => {
                // Kind-specific columns are empty where they do not apply.
                let f = EventFields::of(e.kind);
                let when = |used: bool, v: &dyn std::fmt::Display| {
                    if used {
                        v.to_string()
                    } else {
                        String::new()
                    }
                };
                writeln!(
                    events,
                    "{head},{},{},{},{},{},{},{},{},{},{},{},{},{}",
                    e.event_id,
                    e.kind,
                    e.severity,
                    when(f.mode, &e.mode_from),
                    when(f.mode, &e.mode_to),
                    when(f.fault, &e.fault),
                    when(f.cmd, &e.cmd_seq),
                    when(f.cmd, &e.cmd_opcode),
                    when(f.cmd, &e.cmd_source),
                    when(f.nack, &e.nack_reason),
                    when(f.code, &e.code),
                    e.value,
                    quote(&describe_event(&e)),
                )?;
                sum.events += 1;
            }
            AnyPacket::TruthState(t) => {
                errors.extend(tracker.on_truth(&t, &m, r.rx));
                writeln!(
                    truth,
                    "{head},{},{},{},{},{},{},{},{},{}",
                    vehicle.base_altitude(t.position_m[2], t.attitude_q),
                    join(&t.position_m),
                    join(&t.velocity_mps),
                    join(&t.attitude_q),
                    join(&t.body_rate_radps),
                    t.mass_kg,
                    t.thrust_n,
                    join(&t.gimbal_angle_rad),
                    u8::from(t.ground_contact),
                )?;
                sum.truths += 1;
            }
            AnyPacket::Command(c) => {
                writeln!(
                    uplink,
                    "{head},{},{},{},{},{}",
                    c.cmd_seq, c.opcode, c.target_altitude_m, c.hover_duration_s, c.pad_id
                )?;
                sum.uplinks += 1;
            }
            AnyPacket::GuidancePlan(p) => {
                let n = usize::from(p.point_count).min(p.time_s.len());
                for i in 0..n {
                    writeln!(
                        plans,
                        "{head},{},{},{},{},{},{i},{},{},{},{}",
                        p.plan_id,
                        p.target_pad_id,
                        p.status,
                        p.plan_met_us as f64 * 1e-6,
                        p.point_count,
                        p.time_s[i],
                        p.position_e_m[i],
                        p.position_n_m[i],
                        p.position_u_m[i],
                    )?;
                }
                sum.plans += 1;
            }
            AnyPacket::SensorHealth(h) => {
                let mut cols = vec![u8::from(h.management_enabled).to_string()];
                cols.extend(h.set_status.iter().map(ToString::to_string));
                let health_k = [h.imu_health, h.gnss_health, h.altimeter_health];
                let iso = [h.imu_isolation, h.gnss_isolation, h.altimeter_isolation];
                let stat = [
                    h.imu_test_statistic,
                    h.gnss_test_statistic,
                    h.altimeter_test_statistic,
                ];
                let excl = [h.imu_excluded, h.gnss_excluded, h.altimeter_excluded];
                for k in 0..3 {
                    for u in 0..3 {
                        cols.push(format!(
                            "{},{},{},{}",
                            health_k[k][u], iso[k][u], stat[k][u], excl[k][u]
                        ));
                    }
                }
                cols.push(u8::from(h.gnss_calibrated).to_string());
                cols.push(join(&h.gnss_calibration_m));
                cols.push(join(&h.leg_contact.map(u8::from)));
                cols.push(join(&h.leg_disqualified.map(u8::from)));
                cols.push(format!(
                    "{},{},{},{},{},{},{}",
                    h.legs_closed,
                    h.monitor_flags,
                    join(&h.gnss_bias_est_m),
                    join(&h.gnss_bias_sigma_m),
                    h.altimeter_bias_est_m,
                    h.altimeter_bias_sigma_m,
                    join(&h.gimbal_trim_rad),
                ));
                writeln!(health, "{head},{}", cols.join(","))?;
                sum.sensor_health += 1;
            }
            AnyPacket::VoterStatus(v) => {
                let mut cols = Vec::new();
                for c in 0..3 {
                    cols.push(format!(
                        "{},{},{},{},{},{},{},{},{},{},{},{}",
                        v.channel_state[c],
                        v.channel_fault[c],
                        v.isolated_tick[c],
                        v.miscompares[c],
                        v.omissions[c],
                        v.retransmissions[c],
                        v.rejoins[c],
                        v.lag_frames[c],
                        v.answer_time_max_us[c],
                        v.last_stamp_acked[c],
                        v.loop_overruns[c],
                        v.planner_wait_max_us[c],
                    ));
                }
                cols.push(format!(
                    "{},{},{},{},{},{},{}",
                    v.telemetry_channel,
                    v.last_vote,
                    v.votes,
                    v.no_majority_votes,
                    v.pacing,
                    v.loop_overrun_mask,
                    v.host_overruns,
                ));
                writeln!(voter, "{head},{}", cols.join(","))?;
                sum.voter += 1;
            }
            _ => sum.rejected += 1,
        }
        for e in errors.drain(..) {
            write_nav_error(&mut nav_error, &e)?;
            sum.nav_errors += 1;
        }
    }
    for w in [
        &mut state,
        &mut events,
        &mut truth,
        &mut uplink,
        &mut plans,
        &mut nav_error,
        &mut health,
        &mut voter,
    ] {
        w.flush()?;
    }
    Ok(sum)
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use hs_msgs::{PacketMeta, TelemetryState, TruthState};

    use super::*;

    /// A stage-1 state (sigmas 0) paired with truth: the error is there, the
    /// sigmas are "not provided" (null in the JSON, empty in the CSV).
    #[test]
    fn sigmas_not_provided_are_null_and_empty() {
        let meta = PacketMeta {
            seq_count: 0,
            tick: 20,
            met_us: 20_000,
        };
        let mut t = NavErrorTracker::new();
        t.on_truth(
            &TruthState {
                attitude_q: [1.0, 0.0, 0.0, 0.0],
                ..Default::default()
            },
            &meta,
            Duration::ZERO,
        );
        let s = TelemetryState {
            position_est_m: [0.5, 0.0, 0.0],
            attitude_est_q: [1.0, 0.0, 0.0, 0.0],
            ..Default::default()
        };
        let e = t.on_state(&s, &meta, Duration::ZERO).unwrap();
        assert_eq!(e.position_m[0], 0.5);
        assert_eq!(e.position_sigma_m, [None; 3]);
        let json = serde_json::to_value(&e).unwrap();
        assert!(json["position_sigma_m"]
            .as_array()
            .unwrap()
            .iter()
            .all(|v| v.is_null()));

        let mut out = Vec::new();
        write_nav_error(&mut out, &e).unwrap();
        let line = String::from_utf8(out).unwrap();
        let cols: Vec<&str> = line.trim_end().split(',').collect();
        assert_eq!(cols.len(), NAV_ERROR_HEADER.split(',').count());
        assert_eq!(cols[6], "0.5");
        assert!(cols[15..24].iter().all(|c| c.is_empty()), "{line}");
    }
}
