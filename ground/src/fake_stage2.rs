//! Stage-2 extension of the fake vehicle (`hs-ground fake-vehicle --stage2`):
//! sim truth, a synthetic navigation filter and a `LAND_AT` divert, so the
//! map, the navigation error view and the LAND_AT command can be developed
//! and tested before the C++ filter and guidance exist.
//!
//! Like the rest of the fake it is a test double, not GNC:
//! * **Truth** is the fake's own state, sent as `TruthState` on the same ticks
//!   as `TelemetryState`.
//! * **Navigation**: the estimate is truth plus first-order Gauss-Markov
//!   errors whose steady-state 1-sigma is what the state reports, so a
//!   consistent filter is what the error view should show (about 99.7 % of
//!   samples inside ±3 sigma). Yaw has a constant offset inside its large,
//!   unobservable sigma (docs/nav.md section 7.5). Biases converge to fixed
//!   values; the eleven counters follow GNSS at 10 Hz, the altimeter at
//!   50 Hz below 40 m and ZUPT on the ground, with a few gate rejections and
//!   late measurements.
//! * **NAV_INVALID** (`--nav-invalid-at s`): for 3 s the position error runs
//!   away, `nav_status` is `INVALID`, GNSS positions are rejected and the
//!   `NAV_INVALID` fault is raised; in flight the vehicle aborts (icd.md
//!   section 9.1). Then a GNSS reset (`NAV_RESET` event, `nav_resets` + 1)
//!   brings the status back to `NOMINAL`.
//! * **LAND_AT** in ASCENT or HOVER (pad known, nav `NOMINAL`) goes to
//!   DIVERT along a minimum-jerk path to a gate 5 m above the pad, then
//!   TERMINAL_DESCENT straight down at 1 m/s. `GuidancePlan` is re-sent at
//!   2 Hz as a fresh plan from where the vehicle is, which absorbs the
//!   simulated wind.
//!
//! Where it is simpler than fsw (fine for a test double, wrong for judging
//! fsw from its output):
//! * plans go out every 50 cycles counted from cycle 0, not on the ICD
//!   schedule `(tick / 10) % 50 == 25`;
//! * INVALID clears exactly `NAV_INVALID_S` after it starts, with no GNSS
//!   reset logic behind it;
//! * a pad that is not in the site is nacked `UNKNOWN_PAD`; pad 0 is
//!   nacked `BAD_ARGUMENT` by the common argument check, as fsw does;
//! * its `BOOT_COMPLETE` carries `FAKE_VEHICLE_BOOT_VALUE`, so the events
//!   and its recordings say it is the fake.

use hs_msgs::{
    EventKind, FaultCode, FlightMode, GuidancePlan, GuidanceStatus, InfoCode, NackReason,
    NavStatus, PacketMeta, Severity, TelemetryEvent, TelemetryState, TruthState,
};

use super::{FakeVehicle, CYCLE};

/// Divert ends this far (base height, m) above the pad; terminal descent follows.
pub const GATE_HEIGHT_M: f64 = 5.0;
/// Terminal descent speed, m/s.
pub const TERMINAL_SPEED_MPS: f64 = 1.0;
/// How long an injected NAV_INVALID lasts, s.
pub const NAV_INVALID_S: f64 = 3.0;

/// Steady-state 1-sigma of the synthetic filter.
const POS_SIGMA: [f64; 3] = [0.35, 0.35, 0.15];
const VEL_SIGMA: [f64; 3] = [0.08, 0.08, 0.05];
const ATT_SIGMA: [f64; 3] = [0.004, 0.004, 0.05];
const TAU_S: [f64; 3] = [4.0, 1.0, 2.0];
const WIND_MPS2: [f64; 2] = [0.25, -0.1];

/// Stage-2 options.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Stage2Config {
    /// Pads of the site file: id and center (ENU, m).
    pub pads: Vec<(u8, [f64; 3])>,
    /// Inject a NAV_INVALID episode at this MET, s.
    pub nav_invalid_at_s: Option<f64>,
}

#[derive(Debug, Clone, Copy)]
struct Divert {
    pad_id: u8,
    start: [f64; 3],
    target: [f64; 3],
    t0_us: u64,
    divert_s: f64,
    plan_id: u32,
}

impl Divert {
    fn total_s(&self) -> f64 {
        self.divert_s + GATE_HEIGHT_M / TERMINAL_SPEED_MPS
    }

    /// Reference base-center position `tau` seconds after the start.
    fn reference(&self, tau: f64) -> [f64; 3] {
        let gate_h = self.target[2] + GATE_HEIGHT_M;
        if tau <= self.divert_s {
            let s = min_jerk(tau / self.divert_s);
            [
                self.start[0] + s * (self.target[0] - self.start[0]),
                self.start[1] + s * (self.target[1] - self.start[1]),
                self.start[2] + s * (gate_h - self.start[2]),
            ]
        } else {
            let h = (gate_h - (tau - self.divert_s) * TERMINAL_SPEED_MPS).max(self.target[2]);
            [self.target[0], self.target[1], h]
        }
    }
}

fn min_jerk(s: f64) -> f64 {
    let s = s.clamp(0.0, 1.0);
    s * s * s * (10.0 - 15.0 * s + 6.0 * s * s)
}

/// State of the synthetic filter and guidance.
#[derive(Debug, Clone)]
pub struct Stage2 {
    cfg: Stage2Config,
    pos_err: [f64; 3],
    vel_err: [f64; 3],
    att_err: [f64; 3],
    accel_bias: [f64; 3],
    gyro_bias: [f64; 3],
    counts: [u32; 11],
    status: NavStatus,
    invalid_since_us: Option<u64>,
    invalid_done: bool,
    divert: Option<Divert>,
    plans: u32,
    seq_truth: u16,
    seq_plan: u16,
    guidance_status: GuidanceStatus,
}

impl Stage2 {
    /// New synthetic filter, not yet initialized.
    pub fn new(cfg: Stage2Config) -> Self {
        Self {
            cfg,
            pos_err: [0.0; 3],
            vel_err: [0.0; 3],
            att_err: [0.0, 0.0, 0.6 * ATT_SIGMA[2]],
            accel_bias: [0.0; 3],
            gyro_bias: [0.0; 3],
            counts: [0; 11],
            status: NavStatus::Uninitialized,
            invalid_since_us: None,
            invalid_done: false,
            divert: None,
            plans: 0,
            seq_truth: 0,
            seq_plan: 0,
            guidance_status: GuidanceStatus::None,
        }
    }
}

const GNSS_POS_ACC: usize = 0;
const GNSS_POS_REJ: usize = 1;
const GNSS_VEL_ACC: usize = 2;
const GNSS_VEL_REJ: usize = 3;
const ALT_ACC: usize = 4;
const ALT_REJ: usize = 5;
const GNSS_LATE: usize = 6;
const ALT_LATE: usize = 7;
const ZUPT_ACC: usize = 8;
const ZUPT_REJ: usize = 9;
const RESETS: usize = 10;

impl FakeVehicle {
    /// Turns on the stage-2 behaviour (truth, synthetic nav, LAND_AT divert).
    pub fn with_stage2(mut self, cfg: Stage2Config) -> Self {
        self.stage2 = Some(Box::new(Stage2::new(cfg)));
        self
    }

    fn gauss(&mut self) -> f64 {
        let u1 = self.rng.unit().max(1e-12);
        let u2 = self.rng.unit();
        (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
    }

    /// LAND_AT with stage 2 on: `None` if stage 2 is off.
    pub(super) fn stage2_land_at(&mut self, pad_id: u8) -> Option<NackReason> {
        let base = self.base_position();
        let met_us = self.met_us();
        let s2 = self.stage2.as_mut()?;
        if !matches!(self.mode, FlightMode::Ascent | FlightMode::Hover) {
            return Some(NackReason::InvalidInMode);
        }
        let Some(&(_, target)) = s2.cfg.pads.iter().find(|(id, _)| *id == pad_id) else {
            return Some(NackReason::UnknownPad);
        };
        if s2.status != NavStatus::Nominal {
            return Some(NackReason::NavNotReady);
        }
        let dist = ((target[0] - base[0]).powi(2) + (target[1] - base[1]).powi(2)).sqrt();
        if dist > 200.0 {
            return Some(NackReason::TargetUnreachable);
        }
        s2.plans += 1;
        s2.divert = Some(Divert {
            pad_id,
            start: base,
            target,
            t0_us: met_us,
            divert_s: (dist / 3.5).clamp(8.0, 25.0),
            plan_id: s2.plans,
        });
        s2.guidance_status = GuidanceStatus::Solved;
        self.set_mode(FlightMode::Divert);
        Some(NackReason::None)
    }

    fn base_position(&self) -> [f64; 3] {
        self.vehicle
            .base_position([self.xy[0], self.xy[1], self.z], self.quaternion_f64())
    }

    /// Divert guidance: sets the horizontal velocity and returns the vertical
    /// speed demand while in DIVERT or TERMINAL_DESCENT.
    pub(super) fn stage2_guidance(&mut self) -> Option<f64> {
        let met_us = self.met_us();
        let base = self.base_position();
        let mode = self.mode;
        let d = self.stage2.as_ref()?.divert?;
        if !matches!(mode, FlightMode::Divert | FlightMode::TerminalDescent) {
            return None;
        }
        let tau = (met_us - d.t0_us) as f64 * 1e-6;
        let dt = 0.05;
        let r0 = d.reference(tau);
        let r1 = d.reference(tau + dt);
        for i in 0..2 {
            let ff = (r1[i] - r0[i]) / dt;
            self.vxy[i] = ff + 0.8 * (r0[i] - base[i]);
        }
        if mode == FlightMode::Divert && tau >= d.divert_s {
            self.set_mode(FlightMode::TerminalDescent);
        }
        let vz_ff = (r1[2] - r0[2]) / dt;
        Some(vz_ff + 0.8 * (r0[2] - base[2]))
    }

    /// One cycle of the synthetic filter, after the dynamics. Raises and
    /// clears NAV_INVALID and emits NAV_RESET.
    pub(super) fn stage2_nav(&mut self) {
        let Some(mut s2) = self.stage2.take() else {
            return;
        };
        let dt = CYCLE.as_secs_f64();
        let met_us = self.met_us();
        let met_s = met_us as f64 * 1e-6;
        let on_ground = matches!(
            self.mode,
            FlightMode::Boot | FlightMode::Idle | FlightMode::Armed | FlightMode::Landed
        );
        // Status through alignment.
        if s2.status == NavStatus::Uninitialized && self.cycle >= 10 {
            s2.status = NavStatus::Aligning;
        }
        if s2.status == NavStatus::Aligning && self.cycle >= 45 {
            s2.status = NavStatus::Nominal;
        }
        let running = matches!(s2.status, NavStatus::Nominal | NavStatus::Invalid);

        // Error processes.
        for k in 0..3 {
            let a = dt / TAU_S[k];
            let pn = self.gauss();
            let vn = self.gauss();
            s2.pos_err[k] += -a * s2.pos_err[k] + POS_SIGMA[k] * (2.0 * a).sqrt() * pn;
            s2.vel_err[k] += -a * s2.vel_err[k] + VEL_SIGMA[k] * (2.0 * a).sqrt() * vn;
            if k < 2 {
                let n = self.gauss();
                s2.att_err[k] += -a * s2.att_err[k] + ATT_SIGMA[k] * (2.0 * a).sqrt() * n;
            }
        }
        let conv = 1.0 - (-dt / 20.0f64).exp();
        for (b, t) in s2.accel_bias.iter_mut().zip([0.02, -0.015, 0.03]) {
            *b += conv * (t - *b);
        }
        for (b, t) in s2.gyro_bias.iter_mut().zip([1.0e-4, -2.0e-4, 5.0e-5]) {
            *b += conv * (t - *b);
        }

        // Injected divergence.
        let inject = s2.cfg.nav_invalid_at_s.is_some_and(|t| met_s >= t) && !s2.invalid_done;
        if inject && s2.invalid_since_us.is_none() && running {
            s2.invalid_since_us = Some(met_us);
            s2.status = NavStatus::Invalid;
            self.fault_event(EventKind::FaultRaised, FaultCode::NavInvalid);
            if matches!(
                self.mode,
                FlightMode::Ascent
                    | FlightMode::Hover
                    | FlightMode::Descent
                    | FlightMode::Divert
                    | FlightMode::TerminalDescent
            ) {
                s2.divert = None;
                s2.guidance_status = GuidanceStatus::None;
                self.set_mode(FlightMode::Abort);
            }
        }
        if let Some(since) = s2.invalid_since_us {
            s2.pos_err[0] += 2.0 * dt;
            s2.pos_err[1] -= 1.2 * dt;
            if met_us - since >= (NAV_INVALID_S * 1e6) as u64 {
                let jump = (s2.pos_err.iter().map(|e| e * e).sum::<f64>()).sqrt();
                s2.pos_err = s2.pos_err.map(|e| 0.1 * e.signum() * e.abs().min(1.0));
                s2.invalid_since_us = None;
                s2.invalid_done = true;
                s2.status = NavStatus::Nominal;
                s2.counts[RESETS] += 1;
                self.event(TelemetryEvent {
                    kind: EventKind::Info.into(),
                    severity: Severity::Warning.into(),
                    code: InfoCode::NavReset.into(),
                    value: jump as f32,
                    ..Default::default()
                });
                self.fault_event(EventKind::FaultCleared, FaultCode::NavInvalid);
            }
        }

        // Measurement counters.
        if running {
            if self.cycle % 10 == 0 {
                let r = self.rng.unit();
                if r < 0.01 {
                    s2.counts[GNSS_LATE] += 1;
                } else if s2.status == NavStatus::Invalid || r < 0.03 {
                    s2.counts[GNSS_POS_REJ] += 1;
                    s2.counts[GNSS_VEL_ACC] += 1;
                } else {
                    s2.counts[GNSS_POS_ACC] += 1;
                    if self.rng.unit() < 0.015 {
                        s2.counts[GNSS_VEL_REJ] += 1;
                    } else {
                        s2.counts[GNSS_VEL_ACC] += 1;
                    }
                }
            }
            if self.cycle % 2 == 0 && !on_ground && self.altitude() < 40.0 {
                let r = self.rng.unit();
                if r < 0.002 {
                    s2.counts[ALT_LATE] += 1;
                } else if r < 0.007 {
                    s2.counts[ALT_REJ] += 1;
                } else {
                    s2.counts[ALT_ACC] += 1;
                }
            }
            if on_ground {
                if self.rng.unit() < 0.001 {
                    s2.counts[ZUPT_REJ] += 1;
                } else {
                    s2.counts[ZUPT_ACC] += 1;
                }
            }
        }

        // Horizontal hold outside the divert, so the track stays readable.
        if !matches!(self.mode, FlightMode::Divert | FlightMode::TerminalDescent) {
            for v in &mut self.vxy {
                *v -= 1.0 * *v * dt;
            }
            if s2.divert.is_some() {
                s2.divert = None;
                s2.guidance_status = GuidanceStatus::None;
            }
        }
        self.stage2 = Some(s2);
    }

    /// Wind on the horizontal motion while airborne (stage 2 only).
    pub(super) fn stage2_wind(&mut self, dt: f64) {
        if self.stage2.is_some() && self.z > self.vehicle.com_height_above_base_m + 0.01 {
            for (v, w) in self.vxy.iter_mut().zip(WIND_MPS2) {
                *v += w * dt;
            }
        }
    }

    fn fault_event(&mut self, kind: EventKind, fault: FaultCode) {
        self.event(TelemetryEvent {
            kind: kind.into(),
            severity: if kind == EventKind::FaultRaised {
                Severity::Critical
            } else {
                Severity::Info
            }
            .into(),
            fault: fault.into(),
            ..Default::default()
        });
    }

    /// Fills the nav and guidance fields and adds the estimation error.
    pub(super) fn stage2_fill_state(&self, s: &mut TelemetryState) {
        let Some(s2) = self.stage2.as_deref() else {
            return;
        };
        s.nav_status = s2.status.into();
        let valid = matches!(
            s2.status,
            NavStatus::Nominal | NavStatus::Degraded | NavStatus::Invalid
        );
        if valid {
            for k in 0..3 {
                s.position_est_m[k] += s2.pos_err[k] as f32;
                s.velocity_est_mps[k] += s2.vel_err[k] as f32;
            }
            let q = quat_mul(self.quaternion_f64(), exp_rv(s2.att_err));
            s.attitude_est_q = q.map(|v| v as f32);
            s.position_sigma_m = POS_SIGMA.map(|v| v as f32);
            s.velocity_sigma_mps = VEL_SIGMA.map(|v| v as f32);
            s.attitude_sigma_rad = ATT_SIGMA.map(|v| v as f32);
            if s2.status == NavStatus::Invalid {
                // The covariance does not know it diverged.
                s.active_faults |= 1 << (FaultCode::NavInvalid.to_repr() - 1);
            }
        }
        s.accel_bias_est_mps2 = s2.accel_bias.map(|v| v as f32);
        s.gyro_bias_est_radps = s2.gyro_bias.map(|v| v as f32);
        let c = s2.counts;
        s.gnss_pos_accepted = c[GNSS_POS_ACC];
        s.gnss_pos_rejected = c[GNSS_POS_REJ];
        s.gnss_vel_accepted = c[GNSS_VEL_ACC];
        s.gnss_vel_rejected = c[GNSS_VEL_REJ];
        s.altimeter_accepted = c[ALT_ACC];
        s.altimeter_rejected = c[ALT_REJ];
        s.gnss_late = c[GNSS_LATE];
        s.altimeter_late = c[ALT_LATE];
        s.zupt_accepted = c[ZUPT_ACC];
        s.zupt_rejected = c[ZUPT_REJ];
        s.nav_resets = c[RESETS];
        if let Some(d) = s2.divert {
            let tau = (self.met_us() - d.t0_us) as f64 * 1e-6;
            let base = self.base_position();
            let dev = [base[0] - d.reference(tau)[0], base[1] - d.reference(tau)[1]];
            s.target_pad_id = d.pad_id;
            s.guidance_status = s2.guidance_status.into();
            s.guidance_plan_id = s2.plans;
            s.time_to_go_s = (d.total_s() - tau).max(0.0) as f32;
            s.predicted_touchdown_valid = true;
            s.predicted_touchdown_m = [
                (d.target[0] + 0.15 * dev[0]) as f32,
                (d.target[1] + 0.15 * dev[1]) as f32,
            ];
        }
    }

    /// Truth packet and (at 2 Hz during a divert) a fresh plan.
    pub(super) fn stage2_packets(&mut self, tick: u64, met_us: u64, out: &mut Vec<Vec<u8>>) {
        let base = self.base_position();
        let q = self.quaternion_f64();
        let mass = self.mass();
        let thrust = if self.engine_on {
            self.throttle * self.vehicle.max_thrust_n
        } else {
            0.0
        };
        let on_ground = self.z <= self.vehicle.com_height_above_base_m + 1e-3;
        let truth = TruthState {
            position_m: [self.xy[0], self.xy[1], self.z],
            velocity_mps: [self.vxy[0], self.vxy[1], self.vz],
            attitude_q: q,
            body_rate_radps: [self.tilt_rate[0], self.tilt_rate[1], 0.0],
            mass_kg: mass,
            thrust_n: thrust,
            gimbal_angle_rad: self.gimbal,
            ground_contact: on_ground,
        };
        let cycle = self.cycle;
        let Some(s2) = self.stage2.as_deref_mut() else {
            return;
        };
        if cycle % 2 == 0 {
            let meta = PacketMeta {
                seq_count: s2.seq_truth,
                tick,
                met_us,
            };
            s2.seq_truth = (s2.seq_truth + 1) & 0x3FFF;
            out.push(truth.encode(&meta).to_vec());
        }
        let Some(d) = s2.divert.as_mut() else {
            return;
        };
        if cycle % 50 != 0 {
            return;
        }
        // Re-plan from where the vehicle is: blend the deviation out.
        let tau = (met_us - d.t0_us) as f64 * 1e-6;
        let total = d.total_s();
        if tau >= total {
            return;
        }
        s2.plans += 1;
        d.plan_id = s2.plans;
        let r_now = d.reference(tau);
        let dev = [base[0] - r_now[0], base[1] - r_now[1], base[2] - r_now[2]];
        let mut p = GuidancePlan {
            plan_id: d.plan_id,
            target_pad_id: d.pad_id,
            status: s2.guidance_status.into(),
            plan_met_us: met_us,
            point_count: 20,
            ..Default::default()
        };
        for i in 0..20 {
            let f = i as f64 / 19.0;
            let t = f * (total - tau);
            let r = d.reference(tau + t);
            // Blend out over 4 s, and always by the planned touchdown.
            let w = 1.0 - min_jerk(t / 4.0f64.min(total - tau));
            p.time_s[i] = t as f32;
            p.position_e_m[i] = (r[0] + w * dev[0]) as f32;
            p.position_n_m[i] = (r[1] + w * dev[1]) as f32;
            p.position_u_m[i] = (r[2] + w * dev[2]).max(0.0) as f32;
        }
        p.position_u_m[19] = 0.0;
        let meta = PacketMeta {
            seq_count: s2.seq_plan,
            tick,
            met_us,
        };
        s2.seq_plan = (s2.seq_plan + 1) & 0x3FFF;
        out.push(p.encode(&meta).to_vec());
    }
}

fn exp_rv(v: [f64; 3]) -> [f64; 4] {
    let a = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if a < 1e-12 {
        return [1.0, v[0] / 2.0, v[1] / 2.0, v[2] / 2.0];
    }
    let s = (a / 2.0).sin() / a;
    [(a / 2.0).cos(), v[0] * s, v[1] * s, v[2] * s]
}

fn quat_mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let [aw, ax, ay, az] = a;
    let [bw, bx, by, bz] = b;
    [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::naverr::NavErrorTracker;
    use hs_msgs::{decode_any, AnyPacket, Command, CommandOpcode};

    fn site() -> Stage2Config {
        Stage2Config {
            pads: vec![(1, [0.0, 0.0, 0.0]), (2, [40.0, 30.0, 0.0])],
            nav_invalid_at_s: None,
        }
    }

    fn send(v: &mut FakeVehicle, seq: u32, opcode: CommandOpcode, pad_id: u8) {
        let c = Command {
            cmd_seq: seq,
            opcode,
            pad_id,
            target_altitude_m: if opcode == CommandOpcode::Launch {
                20.0
            } else {
                0.0
            },
            hover_duration_s: if opcode == CommandOpcode::Launch {
                30.0
            } else {
                0.0
            },
        };
        v.receive(&c.encode(&PacketMeta::default()));
    }

    struct Run {
        states: Vec<TelemetryState>,
        truths: usize,
        plans: Vec<GuidancePlan>,
        events: Vec<TelemetryEvent>,
        errors: Vec<crate::naverr::NavErrorView>,
    }

    fn fly(v: &mut FakeVehicle, cycles: usize) -> Run {
        let mut r = Run {
            states: Vec::new(),
            truths: 0,
            plans: Vec::new(),
            events: Vec::new(),
            errors: Vec::new(),
        };
        let mut tr = NavErrorTracker::new();
        let rx = std::time::Duration::ZERO;
        for _ in 0..cycles {
            for p in v.step() {
                match decode_any(&p).expect("ICD-valid") {
                    (AnyPacket::TelemetryState(s), m) => {
                        r.errors.extend(tr.on_state(&s, &m, rx));
                        r.states.push(s);
                    }
                    (AnyPacket::TruthState(t), m) => {
                        r.truths += 1;
                        r.errors.extend(tr.on_truth(&t, &m, rx));
                    }
                    (AnyPacket::GuidancePlan(p), _) => r.plans.push(p),
                    (AnyPacket::TelemetryEvent(e), _) => r.events.push(e),
                    _ => {}
                }
            }
        }
        r
    }

    fn nack(r: &Run) -> Option<NackReason> {
        r.events
            .iter()
            .rev()
            .find(|e| e.kind == EventKind::CmdNack || e.kind == EventKind::CmdAck)
            .and_then(|e| e.nack_reason.known())
    }

    #[test]
    fn divert_lands_on_the_target_pad_with_plans_and_consistent_nav() {
        let mut v = FakeVehicle::new(3, Vec::new()).with_stage2(site());
        fly(&mut v, 60);
        send(&mut v, 1, CommandOpcode::Arm, 0);
        send(&mut v, 2, CommandOpcode::Launch, 0);
        fly(&mut v, 1500);
        assert_eq!(v.mode(), FlightMode::Hover);
        send(&mut v, 3, CommandOpcode::LandAt, 9);
        assert_eq!(nack(&fly(&mut v, 1)), Some(NackReason::UnknownPad));
        send(&mut v, 4, CommandOpcode::LandAt, 2);
        let r = fly(&mut v, 6000);
        assert_eq!(v.mode(), FlightMode::Landed);
        let modes: Vec<_> = r.states.iter().filter_map(|s| s.mode.known()).collect();
        assert!(modes.contains(&FlightMode::Divert));
        assert!(modes.contains(&FlightMode::TerminalDescent));
        let b = v.base_position();
        let miss = ((b[0] - 40.0).powi(2) + (b[1] - 30.0).powi(2)).sqrt();
        assert!(miss < 1.0, "landed {miss} m from the pad center");
        // 2 Hz plans with increasing ids, each ending on the pad at height 0.
        assert!(r.plans.len() >= 30, "{}", r.plans.len());
        assert!(r.plans.windows(2).all(|w| w[1].plan_id > w[0].plan_id));
        let last = r.plans.last().unwrap();
        assert_eq!(last.target_pad_id, 2);
        assert_eq!(last.position_u_m[19], 0.0);
        assert!((last.position_e_m[19] - 40.0).abs() < 1e-3);
        // Truth on every state tick, so every state pairs.
        assert_eq!(r.truths, r.states.len());
        assert_eq!(r.errors.len(), r.states.len());
        // Consistent synthetic filter: horizontal position error inside 3 sigma
        // nearly always.
        let inside = r
            .errors
            .iter()
            .filter(|e| e.position_m[0].abs() <= 3.0 * f64::from(e.position_sigma_m[0].unwrap()))
            .count();
        assert!(inside as f64 >= 0.98 * r.errors.len() as f64);
    }

    #[test]
    fn injected_nav_invalid_aborts_and_recovers_with_a_reset() {
        let mut cfg = site();
        cfg.nav_invalid_at_s = Some(25.0);
        let mut v = FakeVehicle::new(5, Vec::new()).with_stage2(cfg);
        fly(&mut v, 60);
        send(&mut v, 1, CommandOpcode::Arm, 0);
        send(&mut v, 2, CommandOpcode::Launch, 0);
        fly(&mut v, 1500);
        send(&mut v, 3, CommandOpcode::LandAt, 2);
        let r = fly(&mut v, 1500);
        let st: Vec<_> = r
            .states
            .iter()
            .filter_map(|s| s.nav_status.known())
            .collect();
        assert!(st.contains(&NavStatus::Invalid));
        assert_eq!(st.last(), Some(&NavStatus::Nominal));
        assert!(r
            .states
            .iter()
            .any(|s| s.active_faults & (1 << (FaultCode::NavInvalid.to_repr() - 1)) != 0));
        assert_eq!(r.states.last().unwrap().nav_resets, 1);
        assert!(r.events.iter().any(|e| e.code == InfoCode::NavReset));
        assert!(r
            .states
            .iter()
            .any(|s| s.mode == FlightMode::Abort && s.guidance_plan_id == 0));
    }

    #[test]
    fn without_stage2_nothing_new_is_sent() {
        let mut v = FakeVehicle::new(1, Vec::new());
        let r = fly(&mut v, 200);
        assert_eq!(r.truths, 0);
        assert!(r.plans.is_empty());
        assert!(r.errors.is_empty());
        assert!(r.states.iter().all(|s| s.position_sigma_m == [0.0; 3]));
    }
}
