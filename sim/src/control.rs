//! What flies the vehicle: the [`FlightComputer`] trait, and the two
//! standalone implementations used when no flight software is attached.
//!
//! * [`BuiltinController`]: a simple truth-feedback hover controller flying
//!   the scenario's `[mission]` with the same mode sequence fsw uses
//!   (IDLE, ARMED, ASCENT, HOVER, DESCENT, LANDED). It exists to exercise
//!   the simulator end to end; it is deliberately not the flight software's
//!   GNC (it reads truth, not sensors).
//! * [`ScriptedProfile`]: an open-loop, piecewise-constant actuator profile.
//!
//! The lockstep link to real flight software implements the same trait
//! (see [`crate::lockstep`]), so every mode runs through one loop.

use hs_msgs::{ActuatorCommand, FlightMode, SensorFrame};

use crate::config::VehicleConfig;
use crate::math::Vec3;
use crate::scenario::{Mission, ScriptStep};
use crate::sim::Truth;

/// Why a flight computer could not produce a command.
#[derive(Debug)]
pub enum CycleError {
    /// fsw did not answer within the lockstep timeout.
    FswTimeout {
        /// Tick of the unanswered frame.
        tick: u64,
    },
    /// Socket error.
    Io(std::io::Error),
}

impl std::fmt::Display for CycleError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::FswTimeout { tick } => {
                write!(
                    f,
                    "fsw did not answer SensorFrame({tick}) after all retransmissions"
                )
            }
            Self::Io(e) => write!(f, "lockstep socket error: {e}"),
        }
    }
}

impl std::error::Error for CycleError {}

/// One GNC cycle per `SensorFrame`.
pub trait FlightComputer {
    /// Computes the actuator command answering the frame at `truth.tick`.
    /// Standalone controllers may read `truth`; flight software only sees `frame`.
    fn cycle(&mut self, frame: &SensorFrame, truth: &Truth) -> Result<ActuatorCommand, CycleError>;
}

/// Gains and limits of the built-in controller.
#[derive(Debug, Clone, Copy)]
struct Gains {
    /// Altitude error to velocity command [1/s].
    k_alt: f64,
    /// Vertical velocity error to acceleration [1/s].
    k_vz: f64,
    /// Vertical velocity integral gain in HOVER [1/s^2].
    ki_vz: f64,
    /// Horizontal position loop natural frequency [rad/s].
    wn_xy: f64,
    /// Attitude loop natural frequency [rad/s].
    wn_att: f64,
    /// Attitude loop damping ratio.
    zeta_att: f64,
    /// Largest commanded tilt [rad].
    max_tilt: f64,
}

const GAINS: Gains = Gains {
    k_alt: 0.8,
    k_vz: 2.0,
    ki_vz: 1.0,
    wn_xy: 0.6,
    wn_att: 4.0,
    zeta_att: 0.9,
    max_tilt: 0.12,
};

/// Built-in truth-feedback hover controller.
#[derive(Debug, Clone)]
pub struct BuiltinController {
    mission: Mission,
    g0: f64,
    max_thrust: f64,
    throttle_min: f64,
    gimbal_limit: f64,
    gimbal_arm: f64,
    dry_inertia: Vec3,
    full_inertia: Vec3,
    dry_mass: f64,
    propellant: f64,
    mode: FlightMode,
    hover_start_s: f64,
    vz_integral: f64,
}

impl BuiltinController {
    /// Controller for a vehicle and mission.
    pub fn new(v: &VehicleConfig, mission: &Mission) -> Self {
        Self {
            mission: mission.clone(),
            g0: v.environment.g0_mps2,
            max_thrust: v.engine.max_thrust_n,
            throttle_min: v.engine.throttle_min,
            gimbal_limit: v.engine.gimbal_limit_rad,
            gimbal_arm: -v.engine.gimbal_point_body_m[2],
            dry_inertia: Vec3::from_array(v.inertia.dry_kg_m2),
            full_inertia: Vec3::from_array(v.inertia.full_kg_m2),
            dry_mass: v.mass.dry_kg,
            propellant: v.mass.propellant_kg,
            mode: FlightMode::Idle,
            hover_start_s: 0.0,
            vz_integral: 0.0,
        }
    }

    /// Current mode.
    pub fn mode(&self) -> FlightMode {
        self.mode
    }

    fn inertia(&self, mass: f64) -> Vec3 {
        let f = ((mass - self.dry_mass) / self.propellant.max(1e-9)).clamp(0.0, 1.0);
        self.dry_inertia + (self.full_inertia - self.dry_inertia) * f
    }

    fn advance_mode(&mut self, t: &Truth) {
        let met = t.met_s();
        let m = &self.mission;
        self.mode = match self.mode {
            FlightMode::Boot | FlightMode::Idle if met >= m.arm_met_s => FlightMode::Armed,
            FlightMode::Armed if met >= m.launch_met_s => FlightMode::Ascent,
            FlightMode::Ascent if t.altitude_m >= m.target_altitude_m - 0.3 => {
                self.hover_start_s = met;
                self.vz_integral = 0.0;
                FlightMode::Hover
            }
            FlightMode::Hover if met - self.hover_start_s >= m.hover_duration_s => {
                FlightMode::Descent
            }
            FlightMode::Descent if t.legs_in_contact > 0 => FlightMode::Landed,
            mode => mode,
        };
    }

    fn vertical_velocity_ref(&self, t: &Truth) -> f64 {
        let m = &self.mission;
        match self.mode {
            FlightMode::Ascent | FlightMode::Hover => (GAINS.k_alt
                * (m.target_altitude_m - t.altitude_m))
                .clamp(-m.descent_rate_mps, m.climb_rate_mps),
            FlightMode::Descent => {
                if t.altitude_m > m.final_descent_height_m {
                    // Blend smoothly into the final descent rate.
                    let above = t.altitude_m - m.final_descent_height_m;
                    -(m.final_descent_rate_mps + GAINS.k_alt * above).min(m.descent_rate_mps)
                } else {
                    -m.final_descent_rate_mps
                }
            }
            _ => 0.0,
        }
    }

    fn fly(&mut self, t: &Truth) -> ActuatorCommand {
        let s = &t.state;
        let dt = f64::from(crate::FSW_RATE_DIVIDER) / f64::from(crate::PHYSICS_RATE_HZ);
        let on_ground = t.legs_in_contact > 0;

        // Vertical: velocity loop, acceleration command. The integrator only
        // runs in HOVER (reset on entry) so the climb cannot wind it up.
        let vz_err = self.vertical_velocity_ref(t) - s.vel.z;
        if self.mode == FlightMode::Hover {
            self.vz_integral = (self.vz_integral + vz_err * dt).clamp(-1.0, 1.0);
        }
        let az = GAINS.k_vz * vz_err + GAINS.ki_vz * self.vz_integral;

        // Horizontal: PD to the pad center, only once off the ground.
        let (kp, kd) = (GAINS.wn_xy * GAINS.wn_xy, 2.0 * GAINS.wn_xy);
        let a_xy = if on_ground {
            Vec3::ZERO
        } else {
            let a = Vec3::new(
                -kp * s.pos.x - kd * s.vel.x,
                -kp * s.pos.y - kd * s.vel.y,
                0.0,
            );
            let lim = self.g0 * GAINS.max_tilt.tan();
            let n = a.norm();
            if n > lim {
                a * (lim / n)
            } else {
                a
            }
        };
        let a_total = Vec3::new(a_xy.x, a_xy.y, self.g0 + az);
        let z_des = a_total / a_total.norm();
        let z_body = s.q.rotate(Vec3::Z);
        let thrust = (s.mass * a_total.dot(z_body)).max(0.0);
        let throttle = (thrust / self.max_thrust).clamp(self.throttle_min, 1.0);

        // Attitude: PD on the tilt error, torque mapped to gimbal angles.
        let z_des_b = s.q.rotate_inv(z_des);
        let err = Vec3::Z.cross(z_des_b);
        let (kp_a, kd_a) = (
            GAINS.wn_att * GAINS.wn_att,
            2.0 * GAINS.zeta_att * GAINS.wn_att,
        );
        let alpha = err * kp_a - s.omega * kd_a;
        let torque = self.inertia(s.mass).hadamard(alpha);
        // Small-angle gimbal: τx = −L T δx, τy = −L T δy.
        let lt = self.gimbal_arm * t.thrust_n.max(0.25 * self.max_thrust);
        let gimbal = if on_ground && self.mode != FlightMode::Descent {
            [0.0, 0.0]
        } else {
            [
                (-torque.x / lt).clamp(-self.gimbal_limit, self.gimbal_limit),
                (-torque.y / lt).clamp(-self.gimbal_limit, self.gimbal_limit),
            ]
        };

        ActuatorCommand {
            engine_on: true,
            throttle,
            gimbal_angle_cmd_rad: gimbal,
            mode: self.mode,
        }
    }
}

impl FlightComputer for BuiltinController {
    fn cycle(
        &mut self,
        _frame: &SensorFrame,
        truth: &Truth,
    ) -> Result<ActuatorCommand, CycleError> {
        self.advance_mode(truth);
        let cmd = match self.mode {
            FlightMode::Ascent | FlightMode::Hover | FlightMode::Descent => self.fly(truth),
            mode => ActuatorCommand {
                mode,
                ..Default::default()
            },
        };
        Ok(cmd)
    }
}

/// Open-loop scripted actuator profile.
#[derive(Debug, Clone)]
pub struct ScriptedProfile {
    steps: Vec<ScriptStep>,
}

impl ScriptedProfile {
    /// Profile from scenario steps (sorted by time).
    pub fn new(steps: &[ScriptStep]) -> Self {
        Self {
            steps: steps.to_vec(),
        }
    }
}

impl FlightComputer for ScriptedProfile {
    fn cycle(
        &mut self,
        _frame: &SensorFrame,
        truth: &Truth,
    ) -> Result<ActuatorCommand, CycleError> {
        let met = truth.met_s();
        let step = self.steps.iter().rev().find(|s| s.t_s <= met + 1e-9);
        Ok(match step {
            Some(s) => ActuatorCommand {
                engine_on: s.engine_on,
                throttle: s.throttle,
                gimbal_angle_cmd_rad: s.gimbal_rad,
                mode: if s.engine_on {
                    FlightMode::Ascent
                } else {
                    FlightMode::Idle
                },
            },
            None => ActuatorCommand {
                mode: FlightMode::Idle,
                ..Default::default()
            },
        })
    }
}
