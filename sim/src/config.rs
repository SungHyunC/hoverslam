//! `config/vehicle.toml`: the vehicle parameters shared with flight software.
//!
//! Unknown and missing keys are errors (`deny_unknown_fields`, no defaults),
//! so the simulator and fsw can never silently read different vehicles.

use std::path::Path;

use anyhow::{bail, ensure, Context, Result};
use serde::Deserialize;

use crate::math::Vec3;

/// `[vehicle] schema_version` this reader understands.
pub const VEHICLE_SCHEMA_VERSION: u32 = 4;
/// Fewest landing legs `[geometry] leg_count` may give (fsw's `VehicleConfig::kMinLegs`).
pub const MIN_LEGS: u32 = 3;
/// Most landing legs `[geometry] leg_count` may give (fsw's `VehicleConfig::kMaxLegs`).
pub const MAX_LEGS: u32 = 8;

/// Units of each redundant sensor kind (A, B, C; docs/fdir.md section 3).
pub const SENSOR_UNITS: usize = 3;

/// The whole vehicle file.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VehicleConfig {
    /// `[vehicle]`
    pub vehicle: VehicleSection,
    /// `[mass]`
    pub mass: MassSection,
    /// `[geometry]`
    pub geometry: GeometrySection,
    /// `[inertia]`
    pub inertia: InertiaSection,
    /// `[engine]`
    pub engine: EngineSection,
    /// `[aero]`
    pub aero: AeroSection,
    /// `[environment]`
    pub environment: EnvironmentSection,
    /// `[sensors.*]`
    pub sensors: SensorsSection,
    /// `[landing]`
    pub landing: LandingSection,
}

/// `[vehicle]`
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VehicleSection {
    /// Vehicle name.
    pub name: String,
    /// File schema version; this reader understands [`VEHICLE_SCHEMA_VERSION`].
    pub schema_version: u32,
}

/// `[mass]`
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MassSection {
    /// Dry mass [kg].
    pub dry_kg: f64,
    /// Usable propellant at liftoff [kg].
    pub propellant_kg: f64,
    /// Landing reserve [kg] (fsw uses it; the sim only reports against it).
    pub propellant_reserve_kg: f64,
}

/// `[geometry]`
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GeometrySection {
    /// Body diameter [m].
    pub diameter_m: f64,
    /// Base-to-nose length [m].
    pub length_m: f64,
    /// CoM height above the landing-gear base [m].
    pub com_height_above_base_m: f64,
    /// Radius of the leg contact circle [m].
    pub leg_footprint_radius_m: f64,
    /// Number of landing legs, evenly spaced on the footprint circle.
    pub leg_count: u32,
    /// Azimuth of the first leg from body +x toward +y [rad].
    pub first_leg_azimuth_rad: f64,
}

/// `[inertia]`
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct InertiaSection {
    /// Principal moments at dry mass [kg m^2].
    pub dry_kg_m2: [f64; 3],
    /// Principal moments at full mass [kg m^2].
    pub full_kg_m2: [f64; 3],
}

/// `[engine]`
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EngineSection {
    /// Thrust at throttle 1 [N].
    pub max_thrust_n: f64,
    /// Lowest running throttle [-].
    pub throttle_min: f64,
    /// Highest throttle [-].
    pub throttle_max: f64,
    /// Specific impulse [s].
    pub isp_s: f64,
    /// First-order thrust lag [s].
    pub throttle_time_constant_s: f64,
    /// Chamber pressure at max thrust [Pa].
    pub chamber_pressure_max_pa: f64,
    /// Delay from `engine_on` to start of thrust rise [s].
    pub ignition_delay_s: f64,
    /// Gimbal angle limit per axis [rad].
    pub gimbal_limit_rad: f64,
    /// Gimbal rate limit per axis [rad/s].
    pub gimbal_rate_limit_radps: f64,
    /// First-order gimbal servo lag [s].
    pub gimbal_time_constant_s: f64,
    /// Gimbal pivot relative to the CoM, body frame [m].
    pub gimbal_point_body_m: [f64; 3],
}

/// `[aero]`
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AeroSection {
    /// Drag coefficient [-].
    pub drag_coefficient: f64,
    /// Reference area [m^2].
    pub reference_area_m2: f64,
    /// Air density [kg/m^3].
    pub air_density_kgpm3: f64,
}

/// `[environment]`
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EnvironmentSection {
    /// Standard gravity [m/s^2].
    pub g0_mps2: f64,
}

/// `[sensors]`
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SensorsSection {
    /// `[sensors.imu]`
    pub imu: ImuSection,
    /// `[sensors.gnss]`
    pub gnss: GnssSection,
    /// `[sensors.altimeter]`
    pub altimeter: AltimeterSection,
    /// `[sensors.legs]`
    pub legs: LegsSection,
    /// `[sensors.chamber_pressure]`
    pub chamber_pressure: ChamberPressureSection,
}

/// `[sensors.legs]`: one touchdown switch per landing leg.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LegsSection {
    /// Leg compression beyond which the switch closes [m].
    pub closure_compression_m: f64,
}

/// `[sensors.imu]`
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImuSection {
    /// Gyro white noise [rad/s/sqrt(Hz)].
    pub gyro_noise_density_radps_rthz: f64,
    /// Gyro bias instability [rad/s].
    pub gyro_bias_instability_radps: f64,
    /// Accelerometer white noise [m/s^2/sqrt(Hz)].
    pub accel_noise_density_mps2_rthz: f64,
    /// Accelerometer bias instability [m/s^2].
    pub accel_bias_instability_mps2: f64,
    /// Gyro measurement range per axis [rad/s].
    pub gyro_range_radps: f64,
    /// Accelerometer measurement range per axis [m/s^2].
    pub accel_range_mps2: f64,
    /// Per unit: position relative to the CoM, body frame [m].
    pub mount_body_m: [[f64; 3]; SENSOR_UNITS],
    /// Per unit: rotation vector from body axes to the unit's axes [rad].
    pub misalignment_rad: [[f64; 3]; SENSOR_UNITS],
}

/// `[sensors.gnss]`
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct GnssSection {
    /// Fix rate [Hz].
    pub rate_hz: f64,
    /// 1-sigma position noise, world E, N, U [m].
    pub position_sigma_m: [f64; 3],
    /// 1-sigma velocity noise per axis [m/s].
    pub velocity_sigma_mps: f64,
    /// 1-sigma of a receiver's position bias, E N U [m].
    pub position_bias_sigma_m: [f64; 3],
    /// Largest plausible |component| of a fix [m].
    pub position_range_m: f64,
    /// Largest plausible |component| of a velocity [m/s].
    pub velocity_range_mps: f64,
    /// Per receiver: antenna position relative to the CoM, body frame [m].
    pub antenna_body_m: [[f64; 3]; SENSOR_UNITS],
    /// Per receiver: nominal latency [s].
    pub latency_s: [f64; SENSOR_UNITS],
}

/// `[sensors.altimeter]`: downward laser rangefinder, beam along body -z.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AltimeterSection {
    /// Sample rate [Hz]; divides the 100 Hz frame rate.
    pub rate_hz: f64,
    /// Maximum valid range [m].
    pub max_range_m: f64,
    /// Largest beam angle from vertical that still returns [rad].
    pub max_incidence_rad: f64,
    /// 1-sigma noise [m].
    pub sigma_m: f64,
    /// 1-sigma of a unit's range bias [m].
    pub bias_sigma_m: f64,
    /// Probability that an in-range sample returns nothing [-].
    pub dropout_probability: f64,
    /// Per unit: sensor position relative to the CoM, body frame [m].
    pub mount_body_m: [[f64; 3]; SENSOR_UNITS],
}

/// `[sensors.chamber_pressure]`
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ChamberPressureSection {
    /// 1-sigma noise [Pa].
    pub sigma_pa: f64,
}

/// `[landing]`
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LandingSection {
    /// Vertical touchdown speed limit [m/s].
    pub max_touchdown_speed_mps: f64,
    /// Horizontal touchdown speed limit [m/s].
    pub max_touchdown_lateral_mps: f64,
    /// Tilt limit at touchdown [rad].
    pub max_touchdown_tilt_rad: f64,
}

impl VehicleConfig {
    /// Reads and validates a vehicle file.
    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("reading vehicle file {}", path.display()))?;
        Self::parse(&text).with_context(|| format!("in vehicle file {}", path.display()))
    }

    /// Parses and validates vehicle TOML text.
    pub fn parse(text: &str) -> Result<Self> {
        // The schema first, so an old file says it is old rather than which key it lacks.
        let raw: toml::Value = toml::from_str(text)?;
        if let Some(found) = raw
            .get("vehicle")
            .and_then(|v| v.get("schema_version"))
            .and_then(toml::Value::as_integer)
        {
            if found != i64::from(VEHICLE_SCHEMA_VERSION) {
                let mut why = format!(
                    "unsupported vehicle schema_version {found} (this build reads {VEHICLE_SCHEMA_VERSION})"
                );
                if found == 2 {
                    why.push_str(
                        ": schema 2 is no longer supported; the leg layout (leg_count, \
                         first_leg_azimuth_rad) moved from the scenario's [contact] to [geometry]",
                    );
                }
                bail!(why);
            }
        }
        let cfg: Self = toml::from_str(text)?;
        cfg.validate()?;
        Ok(cfg)
    }

    /// The repository's `config/vehicle.toml`, embedded at compile time (tests, defaults).
    pub fn baseline() -> Self {
        Self::parse(include_str!("../../config/vehicle.toml"))
            .expect("config/vehicle.toml in the repository is valid")
    }

    /// Range and consistency checks.
    pub fn validate(&self) -> Result<()> {
        if self.vehicle.schema_version != VEHICLE_SCHEMA_VERSION {
            bail!(
                "unsupported vehicle schema_version {}",
                self.vehicle.schema_version
            );
        }
        let m = &self.mass;
        ensure!(m.dry_kg > 0.0, "mass.dry_kg must be > 0");
        ensure!(m.propellant_kg >= 0.0, "mass.propellant_kg must be >= 0");
        let e = &self.engine;
        ensure!(e.max_thrust_n >= 0.0, "engine.max_thrust_n must be >= 0");
        ensure!(
            0.0 <= e.throttle_min && e.throttle_min <= e.throttle_max && e.throttle_max <= 1.0,
            "engine throttle limits must satisfy 0 <= min <= max <= 1"
        );
        ensure!(e.isp_s > 0.0, "engine.isp_s must be > 0");
        ensure!(
            e.throttle_time_constant_s >= 0.0,
            "throttle time constant must be >= 0"
        );
        ensure!(
            e.gimbal_time_constant_s >= 0.0,
            "gimbal time constant must be >= 0"
        );
        ensure!(e.ignition_delay_s >= 0.0, "ignition delay must be >= 0");
        ensure!(e.gimbal_limit_rad >= 0.0, "gimbal limit must be >= 0");
        ensure!(
            e.gimbal_rate_limit_radps > 0.0,
            "gimbal rate limit must be > 0"
        );
        for (name, v) in [
            ("dry", self.inertia.dry_kg_m2),
            ("full", self.inertia.full_kg_m2),
        ] {
            ensure!(
                v.iter().all(|&i| i > 0.0),
                "inertia.{name}_kg_m2 must be > 0"
            );
        }
        ensure!(self.environment.g0_mps2 > 0.0, "g0 must be > 0");
        ensure!(self.sensors.gnss.rate_hz > 0.0, "gnss rate must be > 0");
        let a = &self.sensors.altimeter;
        let frame_rate = f64::from(crate::PHYSICS_RATE_HZ / crate::FSW_RATE_DIVIDER);
        let frames_per_sample = frame_rate / a.rate_hz;
        ensure!(
            a.rate_hz > 0.0
                && frames_per_sample >= 1.0
                && (frames_per_sample - frames_per_sample.round()).abs() < 1e-9,
            "sensors.altimeter.rate_hz must divide the {frame_rate} Hz frame rate"
        );
        ensure!(a.max_range_m > 0.0, "altimeter max range must be > 0");
        ensure!(
            a.max_incidence_rad > 0.0 && a.max_incidence_rad < std::f64::consts::FRAC_PI_2,
            "altimeter max incidence must be in (0, pi/2)"
        );
        ensure!(a.sigma_m >= 0.0, "altimeter sigma must be >= 0");
        ensure!(
            (0.0..=1.0).contains(&a.dropout_probability),
            "altimeter dropout probability must be in [0, 1]"
        );
        ensure!(a.bias_sigma_m >= 0.0, "altimeter bias sigma must be >= 0");
        let imu = &self.sensors.imu;
        ensure!(
            imu.gyro_range_radps > 0.0 && imu.accel_range_mps2 > 0.0,
            "IMU ranges must be > 0"
        );
        let g = &self.sensors.gnss;
        ensure!(
            g.position_bias_sigma_m.iter().all(|&s| s >= 0.0),
            "gnss position bias sigma must be >= 0"
        );
        ensure!(
            g.position_range_m > 0.0 && g.velocity_range_mps > 0.0,
            "gnss ranges must be > 0"
        );
        ensure!(
            g.latency_s.iter().all(|&l| l >= 0.0),
            "gnss latency must be >= 0"
        );
        let all_finite = |v: &[[f64; 3]; SENSOR_UNITS]| v.iter().flatten().all(|x| x.is_finite());
        ensure!(
            all_finite(&imu.mount_body_m)
                && all_finite(&imu.misalignment_rad)
                && all_finite(&g.antenna_body_m)
                && all_finite(&a.mount_body_m),
            "sensor mounts and misalignments must be finite"
        );
        ensure!(
            self.sensors.legs.closure_compression_m > 0.0,
            "leg closure compression must be > 0"
        );
        ensure!(
            self.geometry.com_height_above_base_m > 0.0,
            "CoM height must be > 0"
        );
        ensure!(
            self.geometry.leg_footprint_radius_m > 0.0,
            "leg radius must be > 0"
        );
        ensure!(
            (MIN_LEGS..=MAX_LEGS).contains(&self.geometry.leg_count),
            "geometry.leg_count must be in {MIN_LEGS}..={MAX_LEGS}"
        );
        ensure!(
            self.geometry.first_leg_azimuth_rad.is_finite(),
            "first leg azimuth must be finite"
        );
        Ok(())
    }

    /// Total mass at liftoff [kg].
    pub fn wet_mass_kg(&self) -> f64 {
        self.mass.dry_kg + self.mass.propellant_kg
    }

    /// Principal inertia for the current total mass: linear in mass between
    /// the dry and full values (clamped at the ends).
    pub fn inertia_at(&self, mass_kg: f64) -> Vec3 {
        let frac = if self.mass.propellant_kg > 0.0 {
            ((mass_kg - self.mass.dry_kg) / self.mass.propellant_kg).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let d = Vec3::from_array(self.inertia.dry_kg_m2);
        let f = Vec3::from_array(self.inertia.full_kg_m2);
        d + (f - d) * frac
    }

    /// Gimbal pivot in body axes.
    pub fn gimbal_point(&self) -> Vec3 {
        Vec3::from_array(self.engine.gimbal_point_body_m)
    }

    /// Propellant mass flow at thrust `thrust_n` [kg/s].
    pub fn mass_flow(&self, thrust_n: f64) -> f64 {
        thrust_n / (self.engine.isp_s * self.environment.g0_mps2)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn baseline_parses() {
        let v = VehicleConfig::baseline();
        assert_eq!(v.wet_mass_kg(), 1200.0);
        assert_eq!(v.inertia_at(1200.0).x, 3708.0);
        assert_eq!(v.inertia_at(800.0).z, 144.0);
        assert!((v.inertia_at(1000.0).x - 3090.0).abs() < 1e-9);
    }

    #[test]
    fn unknown_key_is_rejected() {
        let text = include_str!("../../config/vehicle.toml")
            .replace("[aero]", "[aero]\nlift_coefficient = 0.1");
        let err = VehicleConfig::parse(&text).unwrap_err();
        assert!(format!("{err:#}").contains("lift_coefficient"), "{err:#}");
    }

    #[test]
    fn missing_key_is_rejected() {
        let text = include_str!("../../config/vehicle.toml").replace("isp_s = 250.0", "");
        assert!(VehicleConfig::parse(&text).is_err());
    }
}
