//! Scenario files (`sim/scenarios/*.toml`): everything about a run that is not
//! the vehicle itself: mission profile, initial state, wind, sensor error
//! parameters beyond the vehicle file, ground contact, limits, outputs and
//! pass criteria.
//!
//! Every section and key except `[scenario]` has a default, so a scenario
//! states only what it changes. Unknown keys are errors.

use std::path::Path;

use anyhow::{ensure, Context, Result};
use serde::Deserialize;

/// A complete scenario.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Scenario {
    /// `[scenario]`: identity, seed and duration.
    pub scenario: ScenarioMeta,
    /// `[mission]`: the flight profile (built-in controller and scoring).
    #[serde(default)]
    pub mission: Mission,
    /// `[initial]`: initial vehicle state.
    #[serde(default)]
    pub initial: Initial,
    /// `[wind]`: steady wind plus seeded gusts.
    #[serde(default)]
    pub wind: Wind,
    /// `[sensors]`: sensor parameters not in `vehicle.toml`.
    #[serde(default)]
    pub sensors: SensorParams,
    /// `[contact]`: landing-leg contact model.
    #[serde(default)]
    pub contact: Contact,
    /// `[limits]`: out-of-bounds limits.
    #[serde(default)]
    pub limits: Limits,
    /// `[output]`: log rates.
    #[serde(default)]
    pub output: Output,
    /// `[pass]`: pass/fail criteria for the run summary.
    #[serde(default)]
    pub pass: PassCriteria,
    /// `[standalone]`: what flies the vehicle without flight software.
    #[serde(default)]
    pub standalone: Standalone,
    /// `[lockstep]`: link options.
    #[serde(default)]
    pub lockstep: LockstepParams,
    /// `[dispersions]`: per-seed parameter dispersions (off by default).
    #[serde(default)]
    pub dispersions: crate::dispersion::DispersionParams,
    /// `[[faults]]`: sensor faults (none by default; [`crate::faults`]).
    #[serde(default)]
    pub faults: Vec<crate::faults::FaultSpec>,
    /// The landing pads (`config/site.toml`, ICD section 11): the built-in
    /// copy until [`Scenario::with_site`] binds the file the run uses.
    #[serde(skip, default = "hs_site::SiteConfig::baseline")]
    pub site: hs_site::SiteConfig,
}

/// `[scenario]`
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ScenarioMeta {
    /// Short name, used in output file names.
    pub name: String,
    /// Free text.
    #[serde(default)]
    pub description: String,
    /// Default seed (the `--seed` option overrides it).
    #[serde(default = "one")]
    pub seed: u64,
    /// Simulated time limit [s]; reaching it ends the run with `COMPLETE`.
    pub duration_s: f64,
    /// The run ends early once the vehicle has landed and stayed settled this long [s].
    #[serde(default = "two")]
    pub settle_time_s: f64,
}

/// `[mission]`: matches `config/sequences/hover_demo.toml` by default.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Mission {
    /// MET of the ARM command [s].
    pub arm_met_s: f64,
    /// MET of the LAUNCH command [s].
    pub launch_met_s: f64,
    /// Hover altitude: height of the landing-gear base above the pad [m].
    pub target_altitude_m: f64,
    /// Time to hold the target altitude [s].
    pub hover_duration_s: f64,
    /// Built-in controller: climb rate [m/s].
    pub climb_rate_mps: f64,
    /// Built-in controller: descent rate [m/s].
    pub descent_rate_mps: f64,
    /// Built-in controller: final descent rate below `final_descent_height_m` [m/s].
    pub final_descent_rate_mps: f64,
    /// Built-in controller: height where the final descent starts [m].
    pub final_descent_height_m: f64,
    /// Pad the vehicle must land on (a `[[pad]]` id of the site file); 0
    /// means the launch pad. Touchdown position and miss distance are
    /// measured from its center.
    pub target_pad_id: u8,
    /// MET of the `LAND_AT target_pad_id` command [s]; negative: none (the
    /// mission lands where it launched). Must match the fsw sequence file.
    pub land_at_met_s: f64,
    /// Built-in controller: largest horizontal speed of the divert [m/s].
    pub divert_speed_mps: f64,
    /// Built-in controller: horizontal distance from the target pad center
    /// below which the divert hands over to the terminal descent [m].
    pub terminal_gate_radius_m: f64,
    /// Center of the target pad, world [m]: resolved from the site file
    /// (not a scenario key).
    #[serde(skip)]
    pub target_pad_position_m: [f64; 3],
}

impl Default for Mission {
    fn default() -> Self {
        Self {
            arm_met_s: 1.0,
            launch_met_s: 2.0,
            target_altitude_m: 20.0,
            hover_duration_s: 10.0,
            climb_rate_mps: 3.0,
            descent_rate_mps: 2.0,
            final_descent_rate_mps: 0.6,
            final_descent_height_m: 3.0,
            target_pad_id: 0,
            land_at_met_s: -1.0,
            divert_speed_mps: 4.0,
            terminal_gate_radius_m: 0.3,
            target_pad_position_m: [0.0; 3],
        }
    }
}

impl Mission {
    /// True if the mission commands a `LAND_AT`.
    pub fn has_land_at(&self) -> bool {
        self.land_at_met_s >= 0.0
    }
}

/// `[initial]`
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Initial {
    /// Start resting on the pad in static equilibrium (ignores `position_m[2]`).
    pub on_pad: bool,
    /// CoM position, world [m].
    pub position_m: [f64; 3],
    /// CoM velocity, world [m/s].
    pub velocity_mps: [f64; 3],
    /// Initial attitude as a rotation vector (axis times angle), body to world [rad].
    pub attitude_rotvec_rad: [f64; 3],
    /// Body angular rate [rad/s].
    pub body_rate_radps: [f64; 3],
    /// Propellant at t = 0 [kg]; negative means the vehicle file's full load.
    pub propellant_kg: f64,
}

impl Default for Initial {
    fn default() -> Self {
        Self {
            on_pad: true,
            position_m: [0.0; 3],
            velocity_mps: [0.0; 3],
            attitude_rotvec_rad: [0.0; 3],
            body_rate_radps: [0.0; 3],
            propellant_kg: -1.0,
        }
    }
}

/// Heading of the initial attitude [rad]: the yaw of its
/// yaw-pitch-roll (z-y-x) decomposition, `atan2(R21, R11)`, in (-pi, pi]
/// (docs/nav.md section 1).
pub fn initial_yaw_rad(init: &Initial) -> f64 {
    let q = crate::math::Quat::from_rotation_vector(crate::math::Vec3::from_array(
        init.attitude_rotvec_rad,
    ));
    let x = q.rotate(crate::math::Vec3::new(1.0, 0.0, 0.0));
    x.y.atan2(x.x)
}

/// `[wind]`: steady wind plus first-order Gauss-Markov gusts per axis.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Wind {
    /// Steady wind velocity, world [m/s].
    pub steady_mps: [f64; 3],
    /// Stationary 1-sigma gust speed per axis, world [m/s].
    pub gust_sigma_mps: [f64; 3],
    /// Gust correlation time [s].
    pub gust_time_constant_s: f64,
    /// `[wind.turbulence]`: continuous turbulence (off by default).
    pub turbulence: TurbulenceParams,
}

impl Default for Wind {
    fn default() -> Self {
        Self {
            steady_mps: [0.0; 3],
            gust_sigma_mps: [0.0; 3],
            gust_time_constant_s: 2.0,
            turbulence: TurbulenceParams::default(),
        }
    }
}

/// Continuous-turbulence model.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum TurbulenceModel {
    /// No turbulence.
    #[default]
    None,
    /// Dryden spectra, MIL-F-8785C / MIL-HDBK-1797 low-altitude form
    /// (see [`crate::wind`]).
    Dryden,
}

/// `[wind.turbulence]`
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct TurbulenceParams {
    /// Model.
    pub model: TurbulenceModel,
    /// Mean wind speed 20 ft (6.1 m) above ground, which sets the intensity
    /// `σ_w = 0.1 W20`. MIL-F-8785C: light 15 kt (7.7 m/s), moderate 30 kt
    /// (15.4 m/s), severe 45 kt (23.2 m/s) [m/s].
    pub w20_mps: f64,
    /// Floor on the speed through the air mass used to turn spatial into
    /// temporal frequency (Taylor hypothesis) [m/s].
    pub min_airspeed_mps: f64,
}

impl Default for TurbulenceParams {
    fn default() -> Self {
        Self {
            model: TurbulenceModel::None,
            w20_mps: 7.7,
            min_airspeed_mps: 1.0,
        }
    }
}

/// `[sensors]`
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct SensorParams {
    /// Multiplies every noise and bias term (0 gives perfect sensors).
    pub noise_scale: f64,
    /// Re-seeds the sensor noise without touching the dispersions or the
    /// wind: the IMU, GNSS, altimeter (and its dropouts), chamber-pressure and
    /// resolver streams draw from the seed mixed with this salt. 0 (the
    /// default) leaves every stream as it was. Used to check that bounds hold
    /// under other noise (docs/sil.md, Precision-landing bounds); `hs-sim
    /// --sensor-noise-salt` sets it.
    pub noise_salt: u64,
    /// `[sensors.imu]`
    pub imu: ImuParams,
    /// `[sensors.gnss]`
    pub gnss: GnssParams,
    /// `[sensors.gimbal_resolver]`
    pub gimbal_resolver: ResolverParams,
}

impl Default for SensorParams {
    fn default() -> Self {
        Self {
            noise_scale: 1.0,
            noise_salt: 0,
            imu: ImuParams::default(),
            gnss: GnssParams::default(),
            gimbal_resolver: ResolverParams::default(),
        }
    }
}

/// `[sensors.imu]`: bias random walk (the vehicle file gives white noise and
/// bias instability, used as the turn-on bias sigma).
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct ImuParams {
    /// Accelerometer bias random walk [m/s^2/sqrt(s)].
    pub accel_bias_random_walk_mps2_rts: f64,
    /// Gyro bias random walk [rad/s/sqrt(s)].
    pub gyro_bias_random_walk_radps_rts: f64,
}

impl Default for ImuParams {
    fn default() -> Self {
        Self {
            accel_bias_random_walk_mps2_rts: 1.0e-5,
            gyro_bias_random_walk_radps_rts: 1.0e-6,
        }
    }
}

/// `[sensors.gnss]`
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct GnssParams {
    /// Delay from the measurement instant to the fix being available [s],
    /// for every receiver; absent: each receiver's `[sensors.gnss]
    /// latency_s` of vehicle.toml.
    pub latency_s: Option<f64>,
    /// MET of the first fix [s] (time to first fix).
    pub first_fix_s: f64,
}

impl Default for GnssParams {
    fn default() -> Self {
        Self {
            latency_s: None,
            first_fix_s: 0.0,
        }
    }
}

/// `[sensors.gimbal_resolver]`
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct ResolverParams {
    /// 1-sigma resolver noise [rad].
    pub sigma_rad: f64,
}

impl Default for ResolverParams {
    fn default() -> Self {
        Self { sigma_rad: 1.0e-4 }
    }
}

/// `[contact]`: the landing legs (their layout is the vehicle's, `[geometry]`
/// of `config/vehicle.toml`), each a vertical spring-damper with viscous
/// friction capped by Coulomb friction. `leg_count` and `first_leg_azimuth_rad`
/// moved from here to vehicle.toml `[geometry]` (vehicle schema 3); a scenario
/// that still gives them is refused as an unknown key.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Contact {
    /// Vertical stiffness per leg [N/m].
    pub stiffness_npm: f64,
    /// Vertical damping per leg [N s/m].
    pub damping_nspm: f64,
    /// Horizontal viscous friction per leg [N s/m].
    pub friction_damping_nspm: f64,
    /// Coulomb friction coefficient (caps the horizontal force at mu N).
    pub friction_coefficient: f64,
    /// Leg compression beyond which the gear fails (crash) [m].
    pub max_compression_m: f64,
    /// Tilt while on the ground beyond which the vehicle has tipped over [rad].
    pub tip_over_tilt_rad: f64,
}

impl Default for Contact {
    fn default() -> Self {
        Self {
            stiffness_npm: 3.0e5,
            damping_nspm: 1.5e4,
            friction_damping_nspm: 2.0e4,
            friction_coefficient: 0.8,
            max_compression_m: 0.15,
            tip_over_tilt_rad: 0.4363323129985824, // 25 deg
        }
    }
}

/// `[limits]`
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Limits {
    /// Horizontal distance from the pad beyond which the vehicle is lost [m].
    pub max_horizontal_distance_m: f64,
    /// Altitude beyond which the vehicle is lost [m].
    pub max_altitude_m: f64,
}

impl Default for Limits {
    fn default() -> Self {
        Self {
            max_horizontal_distance_m: 200.0,
            max_altitude_m: 200.0,
        }
    }
}

/// `[output]`
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Output {
    /// Truth CSV rate [Hz]; must divide 1000. 0 disables the CSV.
    pub truth_log_hz: u32,
}

impl Default for Output {
    fn default() -> Self {
        Self { truth_log_hz: 100 }
    }
}

/// `[pass]`: pass/fail thresholds (landing limits come from `vehicle.toml`).
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct PassCriteria {
    /// Ignore this much of the start of HOVER when computing hover error [s].
    pub hover_settle_s: f64,
    /// Largest allowed |altitude error| during the settled hover [m].
    pub max_hover_altitude_error_m: f64,
    /// Largest allowed horizontal distance from the target pad center at
    /// touchdown [m]; absent: the pad's `landing_zone_radius_m`
    /// ([`Scenario::landing_position_limit_m`]).
    pub max_landing_position_error_m: Option<f64>,
    /// The vehicle must land (not just survive until the time limit).
    pub require_landing: bool,
    /// `[pass.landing]`: precision-landing score against the target pad.
    /// Absent: the touchdown is still scored in the summary, but the score
    /// does not enter the verdict.
    pub landing: Option<LandingLimits>,
}

impl Default for PassCriteria {
    fn default() -> Self {
        Self {
            hover_settle_s: 2.0,
            max_hover_altitude_error_m: 0.5,
            max_landing_position_error_m: None,
            require_landing: true,
            landing: None,
        }
    }
}

/// `[pass.landing]`: limits of the precision-landing score. The speed and
/// tilt limits default to the `[landing]` limits of `vehicle.toml`.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize, serde::Serialize)]
#[serde(deny_unknown_fields, default)]
pub struct LandingLimits {
    /// Largest horizontal distance of the base center from the target pad
    /// center at touchdown [m].
    pub max_miss_distance_m: f64,
    /// Largest touchdown vertical speed [m/s].
    pub max_vertical_speed_mps: Option<f64>,
    /// Largest touchdown lateral speed [m/s].
    pub max_lateral_speed_mps: Option<f64>,
    /// Largest touchdown tilt [rad].
    pub max_tilt_rad: Option<f64>,
    /// Least propellant left at touchdown [kg].
    pub min_propellant_remaining_kg: f64,
}

impl Default for LandingLimits {
    fn default() -> Self {
        Self {
            max_miss_distance_m: 1.0,
            max_vertical_speed_mps: None,
            max_lateral_speed_mps: None,
            max_tilt_rad: None,
            min_propellant_remaining_kg: 0.0,
        }
    }
}

/// What flies the vehicle in `--standalone` mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum StandaloneController {
    /// Built-in truth-feedback hover controller flying `[mission]`.
    #[default]
    Builtin,
    /// Open-loop scripted actuator profile (`[[standalone.script]]`).
    Script,
}

/// `[standalone]`
#[derive(Debug, Clone, Deserialize, Default)]
#[serde(deny_unknown_fields, default)]
pub struct Standalone {
    /// Controller kind.
    pub controller: StandaloneController,
    /// Piecewise-constant actuator profile, sorted by `t_s`.
    pub script: Vec<ScriptStep>,
}

/// One step of a scripted actuator profile, held from `t_s` until the next step.
#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ScriptStep {
    /// Start time (MET) [s].
    pub t_s: f64,
    /// Engine run command.
    pub engine_on: bool,
    /// Throttle command [-].
    #[serde(default)]
    pub throttle: f64,
    /// Gimbal command about body x and y [rad].
    #[serde(default)]
    pub gimbal_rad: [f64; 2],
}

/// `[lockstep]`
#[derive(Debug, Clone, Deserialize, Default)]
#[serde(deny_unknown_fields, default)]
pub struct LockstepParams {
    /// Extra actuator transport delay in whole physics ticks (ICD 6.2 step 3).
    pub transport_delay_ticks: u32,
}

fn one() -> u64 {
    1
}
fn two() -> f64 {
    2.0
}

impl Scenario {
    /// Reads and validates a scenario file.
    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("reading scenario {}", path.display()))?;
        Self::parse(&text).with_context(|| format!("in scenario {}", path.display()))
    }

    /// Parses and validates scenario TOML text.
    /// The target pad is resolved against the built-in site copy; bind the
    /// site file of the run with [`Scenario::with_site`].
    pub fn parse(text: &str) -> Result<Self> {
        let mut s: Self = toml::from_str(text)?;
        s.resolve_target_pad()?;
        s.validate()?;
        Ok(s)
    }

    /// Binds the site file of the run and resolves the target pad in it.
    pub fn with_site(mut self, site: hs_site::SiteConfig) -> Result<Self> {
        self.site = site;
        self.resolve_target_pad()?;
        Ok(self)
    }

    /// The pad the mission lands on.
    pub fn target_pad(&self) -> &hs_site::Pad {
        match self.mission.target_pad_id {
            0 => self.site.launch_pad(),
            id => self
                .site
                .pad(id)
                .expect("target_pad_id is checked against the site when bound"),
        }
    }

    /// `[pass] max_landing_position_error_m`, or the target pad's landing
    /// zone radius when the scenario does not set it [m].
    pub fn landing_position_limit_m(&self) -> f64 {
        self.pass
            .max_landing_position_error_m
            .unwrap_or(self.target_pad().landing_zone_radius_m)
    }

    fn resolve_target_pad(&mut self) -> Result<()> {
        let id = self.mission.target_pad_id;
        ensure!(
            id == 0 || self.site.pad(id).is_some(),
            "mission.target_pad_id = {id} is not a pad of site {:?}",
            self.site.site.name
        );
        self.mission.target_pad_position_m = self.target_pad().position_m;
        Ok(())
    }

    /// The bundled hover scenario (`sim/scenarios/hover.toml`).
    pub fn hover() -> Self {
        Self::parse(include_str!("../scenarios/hover.toml")).expect("bundled hover scenario")
    }

    /// Range checks.
    pub fn validate(&self) -> Result<()> {
        ensure!(
            !self.scenario.name.is_empty(),
            "scenario.name must not be empty"
        );
        ensure!(
            self.scenario.duration_s > 0.0 && self.scenario.duration_s <= 3600.0,
            "scenario.duration_s must be in (0, 3600]"
        );
        ensure!(
            self.scenario.settle_time_s >= 0.0,
            "settle_time_s must be >= 0"
        );
        let hz = self.output.truth_log_hz;
        ensure!(
            hz == 0 || (hz <= 1000 && 1000 % hz == 0),
            "output.truth_log_hz must be 0 or divide 1000, got {hz}"
        );
        ensure!(
            self.wind.gust_time_constant_s > 0.0,
            "gust time constant must be > 0"
        );
        ensure!(
            self.wind.gust_sigma_mps.iter().all(|&s| s >= 0.0),
            "gust sigma must be >= 0"
        );
        let t = &self.wind.turbulence;
        ensure!(
            t.w20_mps >= 0.0 && t.w20_mps.is_finite(),
            "wind.turbulence.w20_mps must be >= 0"
        );
        ensure!(
            t.min_airspeed_mps >= 0.1 && t.min_airspeed_mps.is_finite(),
            "wind.turbulence.min_airspeed_mps must be >= 0.1"
        );
        self.dispersions.validate()?;
        ensure!(self.sensors.noise_scale >= 0.0, "noise_scale must be >= 0");
        ensure!(
            self.sensors
                .gnss
                .latency_s
                .is_none_or(|l| l >= 0.0 && l.is_finite()),
            "gnss latency must be >= 0"
        );
        crate::faults::validate_all(&self.faults)?;
        ensure!(
            self.contact.stiffness_npm > 0.0,
            "contact stiffness must be > 0"
        );
        ensure!(self.mission.climb_rate_mps > 0.0, "climb rate must be > 0");
        ensure!(
            self.mission.descent_rate_mps > 0.0,
            "descent rate must be > 0"
        );
        ensure!(
            self.mission.final_descent_rate_mps > 0.0,
            "final descent rate must be > 0"
        );
        let m = &self.mission;
        ensure!(
            m.target_pad_id == 0 || m.has_land_at(),
            "mission.target_pad_id = {} needs mission.land_at_met_s: only a LAND_AT takes the              vehicle to another pad (without one it lands where it launched; leave              target_pad_id at 0)",
            m.target_pad_id
        );
        if let Some(e) = self.pass.max_landing_position_error_m {
            ensure!(
                e > 0.0 && e.is_finite(),
                "pass.max_landing_position_error_m must be > 0"
            );
        }
        if m.has_land_at() {
            ensure!(
                m.land_at_met_s.is_finite() && m.land_at_met_s >= m.launch_met_s,
                "mission.land_at_met_s must be at or after launch_met_s"
            );
            ensure!(
                m.target_pad_id != 0,
                "mission.land_at_met_s needs a mission.target_pad_id (LAND_AT names a pad)"
            );
        }
        ensure!(
            m.divert_speed_mps > 0.0 && m.divert_speed_mps.is_finite(),
            "mission.divert_speed_mps must be > 0"
        );
        ensure!(
            m.terminal_gate_radius_m > 0.0 && m.terminal_gate_radius_m.is_finite(),
            "mission.terminal_gate_radius_m must be > 0"
        );
        if let Some(l) = &self.pass.landing {
            let positive = |v: Option<f64>| v.is_none_or(|v| v > 0.0 && v.is_finite());
            ensure!(
                l.max_miss_distance_m > 0.0
                    && l.max_miss_distance_m.is_finite()
                    && positive(l.max_vertical_speed_mps)
                    && positive(l.max_lateral_speed_mps)
                    && positive(l.max_tilt_rad)
                    && l.min_propellant_remaining_kg >= 0.0,
                "[pass.landing] limits must be > 0 (min_propellant_remaining_kg >= 0)"
            );
        }
        ensure!(
            self.standalone
                .script
                .windows(2)
                .all(|w| w[0].t_s <= w[1].t_s),
            "standalone.script must be sorted by t_s"
        );
        ensure!(
            self.standalone.controller != StandaloneController::Script
                || !self.standalone.script.is_empty(),
            "standalone.controller = \"script\" needs at least one [[standalone.script]] step"
        );
        Ok(())
    }

    /// The checks that need the vehicle: every leg fault names a leg of
    /// its layout.
    pub fn check_vehicle(&self, v: &crate::config::VehicleConfig) -> Result<()> {
        for (i, f) in self.faults.iter().enumerate() {
            if let (crate::faults::Sensor::Leg, crate::faults::Units::One(leg)) = (f.sensor, f.unit)
            {
                ensure!(
                    leg < v.geometry.leg_count as usize,
                    "faults[{i}] ({}): leg {leg} is not a leg of the {}-leg layout",
                    f.id,
                    v.geometry.leg_count
                );
            }
        }
        Ok(())
    }

    /// Simulated duration in physics ticks.
    pub fn duration_ticks(&self) -> u64 {
        (self.scenario.duration_s * f64::from(crate::PHYSICS_RATE_HZ)).round() as u64
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bundled_hover_scenario_parses() {
        let s = Scenario::hover();
        assert_eq!(s.scenario.name, "hover");
        assert_eq!(s.mission.target_altitude_m, 20.0);
        assert_eq!(s.mission.hover_duration_s, 10.0);
    }

    #[test]
    fn minimal_scenario_uses_defaults() {
        let s = Scenario::parse("[scenario]\nname = \"x\"\nduration_s = 5.0\n").unwrap();
        assert_eq!(s.scenario.seed, 1);
        assert!(s.initial.on_pad);
        assert_eq!(s.output.truth_log_hz, 100);
        assert_eq!(s.duration_ticks(), 5000);
    }

    #[test]
    fn initial_yaw_is_the_zyx_heading() {
        let mut init = Initial::default();
        assert_eq!(initial_yaw_rad(&init), 0.0);
        init.attitude_rotvec_rad = [0.0, 0.0, 0.7];
        assert!((initial_yaw_rad(&init) - 0.7).abs() < 1e-15);
        // A pure tilt has no heading.
        init.attitude_rotvec_rad = [0.05, -0.03, 0.0];
        assert!(initial_yaw_rad(&init).abs() < 1e-3);
    }

    #[test]
    fn bundled_scenarios_fit_the_nav_filter() {
        let nav = hs_navcfg::NavConfig::baseline();
        let s = Scenario::hover();
        let v = crate::config::VehicleConfig::baseline();
        for u in 0..crate::config::SENSOR_UNITS {
            assert!(
                crate::sensors::gnss_latency_s(&v, &s.sensors, u) <= nav.fusion.max_gnss_latency_s
            );
        }
        assert_eq!(initial_yaw_rad(&s.initial), nav.alignment.initial_yaw_rad);
    }

    #[test]
    fn unknown_key_is_rejected() {
        let err =
            Scenario::parse("[scenario]\nname = \"x\"\nduration_s = 5.0\n[wind]\nspeed = 3\n")
                .unwrap_err();
        assert!(format!("{err:#}").contains("speed"));
    }

    #[test]
    fn bad_log_rate_is_rejected() {
        let s = "[scenario]\nname = \"x\"\nduration_s = 5.0\n[output]\ntruth_log_hz = 300\n";
        assert!(Scenario::parse(s).is_err());
    }
}
