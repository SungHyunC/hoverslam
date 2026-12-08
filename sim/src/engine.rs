//! Engine and gimbal actuator models.
//!
//! The engine turns an [`ActuatorCommand`] into actual thrust and gimbal
//! angles, once per physics tick (zero-order hold inside the tick):
//!
//! * **Ignition**: `engine_on` starts an ignition timer; thrust begins to
//!   rise `ignition_delay_s` later. `engine_on = false` shuts down at once
//!   (thrust then decays through the throttle lag).
//! * **Throttle**: while running, the command is clamped to
//!   `[throttle_min, throttle_max]`; actual throttle follows it through an
//!   exact first-order lag `throttle_time_constant_s`.
//! * **Gimbal**: each axis is clamped to `±gimbal_limit_rad`, followed through
//!   a first-order servo lag `gimbal_time_constant_s`, whose per-tick motion is
//!   limited to `gimbal_rate_limit_radps`.
//! * **Propellant**: when it runs out the engine flames out (thrust 0 at once).
//!
//! Out-of-range or non-finite commands are clamped (never rejected) and
//! counted, per docs/icd.md section 6.2.

use hs_msgs::ActuatorCommand;

use crate::config::VehicleConfig;

/// Counts of commands the plant had to clamp.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ClampCounts {
    /// Throttle outside its range (or non-finite).
    pub throttle: u64,
    /// Gimbal outside its angle limit (or non-finite), per command and axis.
    pub gimbal: u64,
}

/// Engine run state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum EnginePhase {
    /// Not commanded on.
    #[default]
    Off,
    /// Commanded on, waiting out the ignition delay.
    Igniting,
    /// Producing thrust.
    Running,
    /// Propellant exhausted; stays here until commanded off.
    FlamedOut,
}

/// Actuator state of the engine and gimbal.
#[derive(Debug, Clone)]
pub struct Engine {
    max_thrust_n: f64,
    throttle_min: f64,
    throttle_max: f64,
    throttle_tau_s: f64,
    ignition_delay_s: f64,
    gimbal_limit: f64,
    gimbal_rate_limit: f64,
    gimbal_tau_s: f64,
    /// Actual thrust per unit of nominal thrust (1 + thrust-bias dispersion).
    thrust_scale: f64,
    /// Run state.
    pub phase: EnginePhase,
    ignition_elapsed_s: f64,
    /// Actual throttle (fraction of max thrust) after the lag.
    pub throttle: f64,
    /// Actual gimbal angles about body x and y [rad].
    pub gimbal: [f64; 2],
    /// Clamp counters.
    pub clamps: ClampCounts,
    /// Last command after clamping (held between commands).
    held: HeldCommand,
}

#[derive(Debug, Clone, Copy, Default)]
struct HeldCommand {
    engine_on: bool,
    throttle: f64,
    gimbal: [f64; 2],
}

fn sanitize(v: f64, lo: f64, hi: f64, counter: &mut u64) -> f64 {
    if !v.is_finite() {
        *counter += 1;
        return lo.max(0.0).min(hi);
    }
    if v < lo || v > hi {
        *counter += 1;
    }
    v.clamp(lo, hi)
}

impl Engine {
    /// Engine at rest (off, zero gimbal) for the given vehicle.
    pub fn new(v: &VehicleConfig) -> Self {
        let e = &v.engine;
        Self {
            max_thrust_n: e.max_thrust_n,
            throttle_min: e.throttle_min,
            throttle_max: e.throttle_max,
            throttle_tau_s: e.throttle_time_constant_s,
            ignition_delay_s: e.ignition_delay_s,
            gimbal_limit: e.gimbal_limit_rad,
            gimbal_rate_limit: e.gimbal_rate_limit_radps,
            gimbal_tau_s: e.gimbal_time_constant_s,
            thrust_scale: 1.0,
            phase: EnginePhase::Off,
            ignition_elapsed_s: 0.0,
            throttle: 0.0,
            gimbal: [0.0; 2],
            clamps: ClampCounts::default(),
            held: HeldCommand::default(),
        }
    }

    /// Engine already running at steady `throttle` (tests and in-flight starts).
    pub fn running(v: &VehicleConfig, throttle: f64) -> Self {
        let mut e = Self::new(v);
        e.phase = EnginePhase::Running;
        e.throttle = throttle;
        e.held = HeldCommand {
            engine_on: true,
            throttle,
            gimbal: [0.0; 2],
        };
        e
    }

    /// Scales the actual thrust by `scale` (thrust-bias dispersion).
    pub fn set_thrust_scale(&mut self, scale: f64) {
        self.thrust_scale = scale;
    }

    /// Latches a new command (clamped and counted). It acts from the next tick on.
    pub fn command(&mut self, cmd: &ActuatorCommand) {
        let throttle = if cmd.engine_on {
            sanitize(
                cmd.throttle,
                self.throttle_min,
                self.throttle_max,
                &mut self.clamps.throttle,
            )
        } else {
            // Off: throttle is ignored, but count garbage anyway.
            sanitize(cmd.throttle, 0.0, 1.0, &mut self.clamps.throttle);
            0.0
        };
        let lim = self.gimbal_limit;
        let gimbal = [
            sanitize(
                cmd.gimbal_angle_cmd_rad[0],
                -lim,
                lim,
                &mut self.clamps.gimbal,
            ),
            sanitize(
                cmd.gimbal_angle_cmd_rad[1],
                -lim,
                lim,
                &mut self.clamps.gimbal,
            ),
        ];
        self.held = HeldCommand {
            engine_on: cmd.engine_on,
            throttle,
            gimbal,
        };
    }

    /// Advances the actuators by `dt` with the held command.
    /// `propellant_kg` is the propellant left at the start of the tick.
    pub fn update(&mut self, dt: f64, propellant_kg: f64) {
        let cmd = self.held;
        // Run state.
        self.phase = match (self.phase, cmd.engine_on) {
            (_, false) => EnginePhase::Off,
            (EnginePhase::Off, true) => {
                self.ignition_elapsed_s = 0.0;
                EnginePhase::Igniting
            }
            (p, true) => p,
        };
        if self.phase == EnginePhase::Igniting {
            self.ignition_elapsed_s += dt;
            // Small epsilon so a delay that is a whole number of ticks is
            // not lost to rounding in the running sum.
            if self.ignition_elapsed_s >= self.ignition_delay_s - 1e-9 {
                self.phase = EnginePhase::Running;
            }
        }
        if self.phase == EnginePhase::Running && propellant_kg <= 0.0 {
            self.phase = EnginePhase::FlamedOut;
        }

        // Throttle: exact discretization of the first-order lag.
        match self.phase {
            EnginePhase::FlamedOut => self.throttle = 0.0,
            phase => {
                let target = if phase == EnginePhase::Running {
                    cmd.throttle
                } else {
                    0.0
                };
                let a = if self.throttle_tau_s > 0.0 {
                    (-dt / self.throttle_tau_s).exp()
                } else {
                    0.0
                };
                self.throttle = target + (self.throttle - target) * a;
                if self.throttle < 1e-12 {
                    self.throttle = 0.0;
                }
            }
        }

        // Gimbal: first-order servo lag inside a rate limit, then the angle limit.
        let a = if self.gimbal_tau_s > 0.0 {
            (-dt / self.gimbal_tau_s).exp()
        } else {
            0.0
        };
        let max_step = self.gimbal_rate_limit * dt;
        for (g, c) in self.gimbal.iter_mut().zip(cmd.gimbal) {
            let lagged = c + (*g - c) * a;
            let step = (lagged - *g).clamp(-max_step, max_step);
            *g = (*g + step).clamp(-self.gimbal_limit, self.gimbal_limit);
        }
    }

    /// Actual thrust [N].
    pub fn thrust_n(&self) -> f64 {
        if self.thrust_scale == 1.0 {
            self.throttle * self.max_thrust_n
        } else {
            self.throttle * self.max_thrust_n * self.thrust_scale
        }
    }

    /// True while the held command asks for the engine to run.
    pub fn commanded_on(&self) -> bool {
        self.held.engine_on
    }

    /// Held (clamped) throttle command.
    pub fn throttle_cmd(&self) -> f64 {
        self.held.throttle
    }

    /// Held (clamped) gimbal command [rad].
    pub fn gimbal_cmd(&self) -> [f64; 2] {
        self.held.gimbal
    }
}

/// Thrust direction in body axes for gimbal angles `(δx, δy)` (docs/icd.md §1):
/// `d = (sin δy cos δx, −sin δx, cos δy cos δx)`.
pub fn thrust_direction(gimbal: [f64; 2]) -> crate::math::Vec3 {
    let (sx, cx) = gimbal[0].sin_cos();
    let (sy, cy) = gimbal[1].sin_cos();
    crate::math::Vec3::new(sy * cx, -sx, cy * cx)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cmd(on: bool, throttle: f64, g: [f64; 2]) -> ActuatorCommand {
        ActuatorCommand {
            engine_on: on,
            throttle,
            gimbal_angle_cmd_rad: g,
            ..Default::default()
        }
    }

    const DT: f64 = 0.001;

    #[test]
    fn ignition_delay_then_first_order_rise() {
        let v = VehicleConfig::baseline();
        let mut e = Engine::new(&v);
        e.command(&cmd(true, 1.0, [0.0; 2]));
        // 200 ticks of ignition delay: no thrust.
        for _ in 0..199 {
            e.update(DT, 100.0);
            assert_eq!(e.thrust_n(), 0.0);
        }
        e.update(DT, 100.0);
        assert_eq!(e.phase, EnginePhase::Running);
        // One time constant (100 ticks) later: 1 - 1/e of the target.
        for _ in 0..100 {
            e.update(DT, 100.0);
        }
        let expected = 1.0 - (-1.0f64).exp();
        assert!(
            (e.throttle - expected).abs() < 0.011,
            "throttle {}",
            e.throttle
        );
    }

    #[test]
    fn throttle_is_clamped_and_counted() {
        let v = VehicleConfig::baseline();
        let mut e = Engine::running(&v, 0.5);
        e.command(&cmd(true, 0.1, [0.0; 2]));
        assert_eq!(e.throttle_cmd(), 0.4);
        e.command(&cmd(true, f64::NAN, [0.0; 2]));
        assert_eq!(e.throttle_cmd(), 0.4);
        e.command(&cmd(true, 0.7, [0.0; 2]));
        assert_eq!(e.clamps.throttle, 2);
    }

    #[test]
    fn gimbal_respects_rate_and_angle_limits() {
        let v = VehicleConfig::baseline();
        let mut e = Engine::new(&v);
        e.command(&cmd(false, 0.0, [1.0, -1.0]));
        assert_eq!(e.clamps.gimbal, 2);
        let rate = v.engine.gimbal_rate_limit_radps;
        e.update(DT, 0.0);
        assert!((e.gimbal[0] - rate * DT).abs() < 1e-15);
        assert!((e.gimbal[1] + rate * DT).abs() < 1e-15);
        for _ in 0..2000 {
            e.update(DT, 0.0);
        }
        assert!((e.gimbal[0] - v.engine.gimbal_limit_rad).abs() < 1e-12);
    }

    #[test]
    fn flameout_when_propellant_runs_out() {
        let v = VehicleConfig::baseline();
        let mut e = Engine::running(&v, 0.8);
        e.update(DT, 0.0);
        assert_eq!(e.phase, EnginePhase::FlamedOut);
        assert_eq!(e.thrust_n(), 0.0);
    }

    #[test]
    fn shutdown_decays_through_lag() {
        let v = VehicleConfig::baseline();
        let mut e = Engine::running(&v, 1.0);
        e.command(&cmd(false, 0.0, [0.0; 2]));
        e.update(DT, 100.0);
        assert_eq!(e.phase, EnginePhase::Off);
        assert!(e.throttle > 0.98 && e.throttle < 1.0);
    }

    #[test]
    fn thrust_direction_matches_icd() {
        let d = thrust_direction([0.0, 0.0]);
        assert_eq!(d.to_array(), [0.0, 0.0, 1.0]);
        let d = thrust_direction([0.1, 0.0]);
        assert!(d.y < 0.0 && d.x == 0.0);
        let d = thrust_direction([0.0, 0.1]);
        assert!(d.x > 0.0 && d.y == 0.0);
        assert!((d.norm() - 1.0).abs() < 1e-15);
    }
}
