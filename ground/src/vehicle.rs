//! The subset of `config/vehicle.toml` the ground station needs, and the
//! altitude definition of docs/icd.md section 1.
//!
//! Altitude is the height of the base center (landing-gear plane) above the
//! pad, not the CoM height:
//! `h = p_com.z + (R_body_to_world · (0, 0, −com_height_above_base_m)).z`.
//! With a scalar-first quaternion, `(R · e_z).z = 1 − 2(qx² + qy²)`.

use std::path::Path;

use serde::Deserialize;

/// `config/vehicle.toml` as built into the binary (the default).
pub const BUILTIN_VEHICLE_TOML: &str = include_str!("../../config/vehicle.toml");

/// Vehicle parameters used by the ground station and the fake vehicle.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VehicleConfig {
    /// `geometry.com_height_above_base_m`.
    pub com_height_above_base_m: f64,
    /// `mass.dry_kg`.
    pub dry_kg: f64,
    /// `mass.propellant_kg`.
    pub propellant_kg: f64,
    /// `engine.max_thrust_n`.
    pub max_thrust_n: f64,
    /// `engine.throttle_min`.
    pub throttle_min: f64,
    /// `engine.isp_s`.
    pub isp_s: f64,
    /// `geometry.leg_count`: legs with a touchdown switch. `SensorHealth`
    /// leg arrays hold 8 entries; those from this count on are not legs.
    pub leg_count: u8,
}

/// The `[vehicle] schema_version` this reader understands (hs-sim's and fsw's). It reads only
/// a few keys, but refuses a file of another schema rather than guess what those keys mean.
pub const VEHICLE_SCHEMA_VERSION: u32 = 4;

#[derive(Deserialize)]
struct File {
    vehicle: Vehicle,
    mass: Mass,
    geometry: Geometry,
    engine: Engine,
}

#[derive(Deserialize)]
struct Vehicle {
    schema_version: u32,
}

#[derive(Deserialize)]
struct Mass {
    dry_kg: f64,
    propellant_kg: f64,
}

#[derive(Deserialize)]
struct Geometry {
    com_height_above_base_m: f64,
    leg_count: u8,
}

#[derive(Deserialize)]
struct Engine {
    max_thrust_n: f64,
    throttle_min: f64,
    isp_s: f64,
}

impl VehicleConfig {
    /// Parses the TOML text of a vehicle file.
    pub fn parse(text: &str) -> anyhow::Result<Self> {
        let f: File = toml::from_str(text)?;
        anyhow::ensure!(
            f.vehicle.schema_version == VEHICLE_SCHEMA_VERSION,
            "unsupported vehicle schema_version {} (this build reads {VEHICLE_SCHEMA_VERSION})",
            f.vehicle.schema_version
        );
        let c = Self {
            com_height_above_base_m: f.geometry.com_height_above_base_m,
            dry_kg: f.mass.dry_kg,
            propellant_kg: f.mass.propellant_kg,
            max_thrust_n: f.engine.max_thrust_n,
            throttle_min: f.engine.throttle_min,
            isp_s: f.engine.isp_s,
            leg_count: f.geometry.leg_count,
        };
        anyhow::ensure!(
            c.com_height_above_base_m.is_finite() && c.com_height_above_base_m >= 0.0,
            "com_height_above_base_m must be finite and >= 0"
        );
        anyhow::ensure!(
            (3..=8).contains(&c.leg_count),
            "leg_count must be 3 to 8, not {}",
            c.leg_count
        );
        Ok(c)
    }

    /// Loads a vehicle file.
    pub fn load(path: &Path) -> anyhow::Result<Self> {
        let text = std::fs::read_to_string(path)
            .map_err(|e| anyhow::anyhow!("read {}: {e}", path.display()))?;
        Self::parse(&text).map_err(|e| anyhow::anyhow!("{}: {e}", path.display()))
    }

    /// The `config/vehicle.toml` this binary was built with.
    pub fn builtin() -> Self {
        // The file is part of the repository and covered by a test.
        Self::parse(BUILTIN_VEHICLE_TOML).expect("built-in config/vehicle.toml is valid")
    }

    /// Base altitude above the pad from the CoM height and the body-to-world
    /// attitude quaternion `(w, x, y, z)` (normalized here).
    pub fn base_altitude(&self, com_z: f64, q: [f64; 4]) -> f64 {
        com_z - self.com_height_above_base_m * body_z_up(q)
    }

    /// World position of the base center (the landing-gear plane center, the
    /// point that touches down; docs/icd.md section 1) from the CoM position
    /// and the attitude: `p_com − h · R(q) e_z`. Its z is [`Self::base_altitude`].
    pub fn base_position(&self, com: [f64; 3], q: [f64; 4]) -> [f64; 3] {
        let z = body_z_world(q);
        let h = self.com_height_above_base_m;
        [com[0] - h * z[0], com[1] - h * z[1], com[2] - h * z[2]]
    }
}

/// Body +z in world axes, the third column of R(q) for the quaternion
/// normalized; upright for a zero or non-finite quaternion.
pub fn body_z_world(q: [f64; 4]) -> [f64; 3] {
    let n2: f64 = q.iter().map(|v| v * v).sum();
    if !(n2 > f64::EPSILON && n2.is_finite()) {
        return [0.0, 0.0, 1.0];
    }
    let [w, x, y, z] = q;
    [
        2.0 * (x * z + w * y) / n2,
        2.0 * (y * z - w * x) / n2,
        1.0 - 2.0 * (x * x + y * y) / n2,
    ]
}

impl Default for VehicleConfig {
    fn default() -> Self {
        Self::builtin()
    }
}

/// World-z component of body +z, `1 − 2(qx² + qy²)` for a unit quaternion.
/// A zero or non-finite quaternion is treated as upright.
pub fn body_z_up(q: [f64; 4]) -> f64 {
    let n2: f64 = q.iter().map(|v| v * v).sum();
    if !(n2 > f64::EPSILON && n2.is_finite()) {
        return 1.0;
    }
    1.0 - 2.0 * (q[1] * q[1] + q[2] * q[2]) / n2
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn builtin_matches_repository_file() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/../config/vehicle.toml");
        let c = VehicleConfig::load(Path::new(path)).unwrap();
        assert_eq!(c, VehicleConfig::builtin());
        assert_eq!(c.com_height_above_base_m, 3.0);
    }

    #[test]
    fn base_position_is_below_the_com_along_the_body_axis() {
        let c = VehicleConfig::builtin();
        let up = c.base_position([40.0, 30.0, 3.0], [1.0, 0.0, 0.0, 0.0]);
        assert_eq!(up, [40.0, 30.0, 0.0]);
        // Tilted 90 degrees about world y: body +z points east, the base is 3 m west.
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let p = c.base_position([0.0, 0.0, 5.0], [s, 0.0, s, 0.0]);
        assert!((p[0] + 3.0).abs() < 1e-12 && p[1].abs() < 1e-12 && (p[2] - 5.0).abs() < 1e-12);
        // z agrees with base_altitude for any attitude.
        let q = [0.9, 0.1, -0.2, 0.3];
        let p = c.base_position([1.0, 2.0, 10.0], q);
        assert!((p[2] - c.base_altitude(10.0, q)).abs() < 1e-12);
    }

    #[test]
    fn altitude_is_zero_on_the_pad() {
        let c = VehicleConfig::builtin();
        assert_eq!(c.base_altitude(3.0, [1.0, 0.0, 0.0, 0.0]), 0.0);
        assert_eq!(c.base_altitude(23.0, [1.0, 0.0, 0.0, 0.0]), 20.0);
        // Spin about the vehicle axis does not change it.
        let h = 0.4f64;
        assert!((c.base_altitude(23.0, [h.cos(), 0.0, 0.0, h.sin()]) - 20.0).abs() < 1e-12);
    }

    #[test]
    fn tilt_raises_the_base() {
        let c = VehicleConfig::builtin();
        // 60 deg about x: body z has world-z component cos 60 = 0.5.
        let h = 60f64.to_radians() / 2.0;
        let alt = c.base_altitude(23.0, [h.cos(), h.sin(), 0.0, 0.0]);
        assert!((alt - (23.0 - 1.5)).abs() < 1e-12);
        // Unnormalized input is normalized.
        let alt2 = c.base_altitude(23.0, [2.0 * h.cos(), 2.0 * h.sin(), 0.0, 0.0]);
        assert!((alt2 - alt).abs() < 1e-12);
        assert_eq!(body_z_up([0.0; 4]), 1.0);
    }

    #[test]
    fn rejects_bad_files() {
        assert!(VehicleConfig::parse("[mass]\ndry_kg = 1.0").is_err());
        let old = BUILTIN_VEHICLE_TOML.replace("schema_version = 4", "schema_version = 2");
        assert_ne!(old, BUILTIN_VEHICLE_TOML);
        let err = VehicleConfig::parse(&old).unwrap_err().to_string();
        assert!(
            err.contains("unsupported vehicle schema_version 2"),
            "{err}"
        );
        assert!(VehicleConfig::load(Path::new("/nonexistent/vehicle.toml")).is_err());
    }
}
