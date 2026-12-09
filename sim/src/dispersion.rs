//! Per-run dispersions: vehicle, engine and sensor parameters that differ
//! from their nominal values by a seeded random draw.
//!
//! The scenario's `[dispersions]` section turns them on (`enabled = true`)
//! and gives one [`Spec`] per quantity; every quantity defaults to no
//! dispersion. With `enabled = false` (the default) nothing is drawn and
//! the run is bit-identical to a run without the section.
//!
//! **Distributions.** A spec is either
//!
//! * `{ sigma = s, bound = b }` (normal, the default): `N(0, s²)` truncated
//!   to `[−b, b]` by redrawing; `bound` defaults to `3 sigma`; or
//! * `{ dist = "uniform", bound = b }`: uniform on `[−b, b]`.
//!
//! Vector quantities (lateral CoM offset, misalignment, GNSS horizontal bias,
//! resolver bias) draw each axis independently from the same spec.
//!
//! **Seeding.** Each quantity draws from its own RNG stream,
//! `rng::stream::DISPERSION_BASE + index` with the index fixed in
//! [`Quantity`], so seed N always gives the same draw for a quantity no
//! matter which other quantities are dispersed, and adding a quantity later
//! never changes the existing draws. The streams are separate from the wind
//! and sensor-noise streams, so turning dispersions on does not change the
//! noise either.
//!
//! **Where each draw acts** (the flight software keeps the nominal
//! `vehicle.toml`; only the simulator's copy changes):
//!
//! | Quantity | Applied as |
//! |---|---|
//! | `dry_mass_kg` | added to the dry mass; dry inertia scaled by the mass ratio |
//! | `propellant_kg` | added to the propellant load (the full load, or `initial.propellant_kg`); full inertia scaled by the wet-mass ratio |
//! | `com_offset_lateral_m`, `com_offset_axial_m` | CoM moved from the vehicle axis (body x, y) and up (body z): every body-frame point (legs, gimbal, base, nose, IMU, GNSS antenna, altimeter) moves by `−offset`; inertia about the CoM unchanged (shift ≪ gyration radius) |
//! | `thrust_bias_fraction` | actual thrust `× (1 + b)`; mass flow follows the actual thrust, chamber pressure reads the actual thrust |
//! | `thrust_misalignment_rad` | fixed angles added to the gimbal angles in the thrust direction (ICD §1 form), about body x and y; the resolver still reads the gimbal |
//! | `throttle_time_constant_fraction` | throttle lag `× (1 + b)` |
//! | `gnss_position_bias_horizontal_m`, `gnss_position_bias_vertical_m` | constant offset of every GNSS position fix, world E, N / U |
//! | `altimeter_bias_m` | constant offset of the altimeter range |
//! | `chamber_pressure_bias_pa` | constant offset of the chamber-pressure reading |
//! | `gimbal_resolver_bias_rad` | constant offset of each resolver axis |
//! | `imu_misalignment_rad` | residual misalignment of IMU units B and C, per axis, on top of their calibrated `misalignment_rad` (unit A is the reference: it has none) |
//!
//! **Redundant units** (docs/fdir.md section 3.2). The GNSS, altimeter and
//! IMU-misalignment specs are per unit: unit A keeps the stage-2 draw above,
//! and units B and C draw the same spec from their own streams (quantities
//! 12 to 19), so each unit carries its own bias and turning the units on
//! changes nothing of unit A. They are recorded in [`Draw::units`].
//!
//! IMU turn-on biases are already dispersed per seed by the IMU model (drawn
//! from `N(0, bias instability)` on each unit's IMU stream), so they are not here.

use anyhow::{ensure, Result};
use serde::{Deserialize, Serialize};

use crate::config::{VehicleConfig, SENSOR_UNITS};
use crate::rng::{stream, Rng};

/// Distribution of one dispersed quantity.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Serialize, Default)]
#[serde(rename_all = "snake_case")]
pub enum Distribution {
    /// Normal, truncated at `±bound`.
    #[default]
    Normal,
    /// Uniform on `[−bound, bound]`.
    Uniform,
}

/// Distribution and bounds of one dispersed quantity (additive offset in
/// the unit of its key).
#[derive(Debug, Clone, Copy, PartialEq, Deserialize, Default)]
#[serde(deny_unknown_fields)]
pub struct Spec {
    /// Distribution.
    #[serde(default)]
    pub dist: Distribution,
    /// Standard deviation (normal only).
    #[serde(default)]
    pub sigma: f64,
    /// Largest magnitude of a draw; normal default `3 sigma`, required for uniform.
    #[serde(default)]
    pub bound: Option<f64>,
}

impl Spec {
    /// Largest magnitude of a draw.
    pub fn limit(&self) -> f64 {
        match self.dist {
            Distribution::Normal => self.bound.unwrap_or(3.0 * self.sigma),
            Distribution::Uniform => self.bound.unwrap_or(0.0),
        }
    }

    fn validate(&self, key: &str) -> Result<()> {
        ensure!(
            self.sigma >= 0.0 && self.sigma.is_finite(),
            "dispersions.{key}.sigma must be >= 0"
        );
        if let Some(b) = self.bound {
            ensure!(
                b >= 0.0 && b.is_finite(),
                "dispersions.{key}.bound must be >= 0"
            );
        }
        match self.dist {
            Distribution::Normal => ensure!(
                self.sigma == 0.0 || self.limit() > 0.0,
                "dispersions.{key}: bound must be > 0 when sigma > 0"
            ),
            Distribution::Uniform => {
                ensure!(
                    self.bound.is_some(),
                    "dispersions.{key}: a uniform distribution needs bound"
                );
                ensure!(
                    self.sigma == 0.0,
                    "dispersions.{key}: sigma does not apply to a uniform distribution"
                );
            }
        }
        Ok(())
    }

    /// One draw from `rng`.
    fn draw(&self, rng: &mut Rng) -> f64 {
        let b = self.limit();
        match self.dist {
            Distribution::Uniform => b * (2.0 * rng.uniform() - 1.0),
            Distribution::Normal => {
                if self.sigma == 0.0 || b == 0.0 {
                    return 0.0;
                }
                // Redraw outside the bound; even a 0.5-sigma bound accepts
                // 38 % of draws, so the cap is never reached in practice.
                for _ in 0..1000 {
                    let x = rng.normal(self.sigma);
                    if x.abs() <= b {
                        return x;
                    }
                }
                0.0
            }
        }
    }
}

/// Dispersed quantities, with their fixed RNG stream index (never renumber).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u64)]
pub enum Quantity {
    /// Dry mass.
    DryMass = 0,
    /// Propellant load.
    Propellant = 1,
    /// Lateral CoM offset (x, y).
    ComOffsetLateral = 2,
    /// Axial CoM offset (z).
    ComOffsetAxial = 3,
    /// Thrust magnitude bias.
    ThrustBias = 4,
    /// Thrust axis misalignment (about x, y).
    ThrustMisalignment = 5,
    /// Throttle time-constant scale.
    ThrottleTimeConstant = 6,
    /// GNSS horizontal position bias (E, N).
    GnssBiasHorizontal = 7,
    /// GNSS vertical position bias (U).
    GnssBiasVertical = 8,
    /// Altimeter range bias.
    AltimeterBias = 9,
    /// Chamber-pressure bias.
    ChamberPressureBias = 10,
    /// Gimbal resolver bias (x, y).
    GimbalResolverBias = 11,
    /// GNSS horizontal position bias of receiver B (E, N).
    GnssBiasHorizontalB = 12,
    /// GNSS vertical position bias of receiver B (U).
    GnssBiasVerticalB = 13,
    /// GNSS horizontal position bias of receiver C (E, N).
    GnssBiasHorizontalC = 14,
    /// GNSS vertical position bias of receiver C (U).
    GnssBiasVerticalC = 15,
    /// Range bias of altimeter B.
    AltimeterBiasB = 16,
    /// Range bias of altimeter C.
    AltimeterBiasC = 17,
    /// Residual misalignment of IMU B (x, y, z).
    ImuMisalignmentB = 18,
    /// Residual misalignment of IMU C (x, y, z).
    ImuMisalignmentC = 19,
}

/// `[dispersions]`
#[derive(Debug, Clone, Deserialize, Default)]
#[serde(deny_unknown_fields, default)]
pub struct DispersionParams {
    /// Master switch; off draws nothing.
    pub enabled: bool,
    /// Dry mass offset [kg].
    pub dry_mass_kg: Spec,
    /// Propellant load offset [kg].
    pub propellant_kg: Spec,
    /// CoM offset from the vehicle axis, per body axis x and y [m].
    pub com_offset_lateral_m: Spec,
    /// CoM offset along the axis, body +z (up) [m].
    pub com_offset_axial_m: Spec,
    /// Thrust magnitude bias, fraction of the commanded thrust [-].
    pub thrust_bias_fraction: Spec,
    /// Thrust axis misalignment about body x and y, per axis [rad].
    pub thrust_misalignment_rad: Spec,
    /// Throttle time-constant scale offset, fraction [-].
    pub throttle_time_constant_fraction: Spec,
    /// GNSS position bias, per horizontal axis E and N [m].
    pub gnss_position_bias_horizontal_m: Spec,
    /// GNSS position bias, vertical [m].
    pub gnss_position_bias_vertical_m: Spec,
    /// Altimeter range bias [m].
    pub altimeter_bias_m: Spec,
    /// Chamber-pressure bias [Pa].
    pub chamber_pressure_bias_pa: Spec,
    /// Gimbal resolver bias, per axis [rad].
    pub gimbal_resolver_bias_rad: Spec,
    /// Residual misalignment of IMU units B and C after calibration, per
    /// axis of the rotation vector [rad]. Unit A is the reference and has
    /// none, so the stage-2 flights are unchanged.
    pub imu_misalignment_rad: Spec,
}

impl DispersionParams {
    /// Range checks.
    pub fn validate(&self) -> Result<()> {
        for (key, spec) in self.specs() {
            spec.validate(key)?;
        }
        for (key, spec) in [
            ("thrust_bias_fraction", &self.thrust_bias_fraction),
            (
                "throttle_time_constant_fraction",
                &self.throttle_time_constant_fraction,
            ),
        ] {
            ensure!(
                spec.limit() < 0.5,
                "dispersions.{key}: bound must be < 0.5 (a fraction of the nominal value)"
            );
        }
        Ok(())
    }

    fn specs(&self) -> [(&'static str, &Spec); 13] {
        [
            ("dry_mass_kg", &self.dry_mass_kg),
            ("propellant_kg", &self.propellant_kg),
            ("com_offset_lateral_m", &self.com_offset_lateral_m),
            ("com_offset_axial_m", &self.com_offset_axial_m),
            ("thrust_bias_fraction", &self.thrust_bias_fraction),
            ("thrust_misalignment_rad", &self.thrust_misalignment_rad),
            (
                "throttle_time_constant_fraction",
                &self.throttle_time_constant_fraction,
            ),
            (
                "gnss_position_bias_horizontal_m",
                &self.gnss_position_bias_horizontal_m,
            ),
            (
                "gnss_position_bias_vertical_m",
                &self.gnss_position_bias_vertical_m,
            ),
            ("altimeter_bias_m", &self.altimeter_bias_m),
            ("chamber_pressure_bias_pa", &self.chamber_pressure_bias_pa),
            ("gimbal_resolver_bias_rad", &self.gimbal_resolver_bias_rad),
            ("imu_misalignment_rad", &self.imu_misalignment_rad),
        ]
    }
}

/// The values drawn for one run (recorded in `summary.json`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize)]
pub struct Draw {
    /// Dry mass offset [kg].
    pub dry_mass_kg: f64,
    /// Propellant load offset [kg].
    pub propellant_kg: f64,
    /// CoM offset, body x, y, z [m].
    pub com_offset_m: [f64; 3],
    /// Thrust magnitude bias [-].
    pub thrust_bias_fraction: f64,
    /// Thrust misalignment about body x, y [rad].
    pub thrust_misalignment_rad: [f64; 2],
    /// Throttle time-constant scale offset [-].
    pub throttle_time_constant_fraction: f64,
    /// GNSS position bias, world E, N, U [m].
    pub gnss_position_bias_m: [f64; 3],
    /// Altimeter range bias [m].
    pub altimeter_bias_m: f64,
    /// Chamber-pressure bias [Pa].
    pub chamber_pressure_bias_pa: f64,
    /// Gimbal resolver bias, x, y [rad].
    pub gimbal_resolver_bias_rad: [f64; 2],
    /// The per-unit draws of the redundant sensors (unit A's equal the
    /// fields above).
    pub units: UnitDraw,
}

/// The per-unit sensor draws, unit A first (docs/fdir.md section 3.2).
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize)]
pub struct UnitDraw {
    /// Position bias of each receiver, world E, N, U [m].
    pub gnss_position_bias_m: [[f64; 3]; SENSOR_UNITS],
    /// Range bias of each altimeter [m].
    pub altimeter_bias_m: [f64; SENSOR_UNITS],
    /// Residual misalignment of each IMU, a rotation vector added to its
    /// calibrated `misalignment_rad` [rad]; zero for unit A.
    pub imu_misalignment_rad: [[f64; 3]; SENSOR_UNITS],
}

fn rng(seed: u64, q: Quantity) -> Rng {
    Rng::new(seed, stream::DISPERSION_BASE + q as u64)
}

impl Draw {
    /// The draw for `seed`, or `None` when dispersions are off.
    pub fn new(p: &DispersionParams, seed: u64) -> Option<Self> {
        if !p.enabled {
            return None;
        }
        let one = |spec: &Spec, q| spec.draw(&mut rng(seed, q));
        let two = |spec: &Spec, q| {
            let mut r = rng(seed, q);
            [spec.draw(&mut r), spec.draw(&mut r)]
        };
        let lateral = two(&p.com_offset_lateral_m, Quantity::ComOffsetLateral);
        let gnss_h = two(
            &p.gnss_position_bias_horizontal_m,
            Quantity::GnssBiasHorizontal,
        );
        let three = |spec: &Spec, q| {
            let mut r = rng(seed, q);
            [spec.draw(&mut r), spec.draw(&mut r), spec.draw(&mut r)]
        };
        let gnss = |h: Quantity, v: Quantity| {
            let xy = two(&p.gnss_position_bias_horizontal_m, h);
            [xy[0], xy[1], one(&p.gnss_position_bias_vertical_m, v)]
        };
        let gnss_a = [
            gnss_h[0],
            gnss_h[1],
            one(&p.gnss_position_bias_vertical_m, Quantity::GnssBiasVertical),
        ];
        let altimeter_a = one(&p.altimeter_bias_m, Quantity::AltimeterBias);
        let units = UnitDraw {
            gnss_position_bias_m: [
                gnss_a,
                gnss(Quantity::GnssBiasHorizontalB, Quantity::GnssBiasVerticalB),
                gnss(Quantity::GnssBiasHorizontalC, Quantity::GnssBiasVerticalC),
            ],
            altimeter_bias_m: [
                altimeter_a,
                one(&p.altimeter_bias_m, Quantity::AltimeterBiasB),
                one(&p.altimeter_bias_m, Quantity::AltimeterBiasC),
            ],
            imu_misalignment_rad: [
                [0.0; 3],
                three(&p.imu_misalignment_rad, Quantity::ImuMisalignmentB),
                three(&p.imu_misalignment_rad, Quantity::ImuMisalignmentC),
            ],
        };
        Some(Self {
            dry_mass_kg: one(&p.dry_mass_kg, Quantity::DryMass),
            propellant_kg: one(&p.propellant_kg, Quantity::Propellant),
            com_offset_m: [
                lateral[0],
                lateral[1],
                one(&p.com_offset_axial_m, Quantity::ComOffsetAxial),
            ],
            thrust_bias_fraction: one(&p.thrust_bias_fraction, Quantity::ThrustBias),
            thrust_misalignment_rad: two(&p.thrust_misalignment_rad, Quantity::ThrustMisalignment),
            throttle_time_constant_fraction: one(
                &p.throttle_time_constant_fraction,
                Quantity::ThrottleTimeConstant,
            ),
            gnss_position_bias_m: gnss_a,
            altimeter_bias_m: altimeter_a,
            chamber_pressure_bias_pa: one(
                &p.chamber_pressure_bias_pa,
                Quantity::ChamberPressureBias,
            ),
            gimbal_resolver_bias_rad: two(
                &p.gimbal_resolver_bias_rad,
                Quantity::GimbalResolverBias,
            ),
            units,
        })
    }

    /// The simulator's copy of the vehicle with the mass, geometry and
    /// engine-lag draws applied. Thrust bias and misalignment act in the
    /// engine and plant, sensor biases in the sensors.
    pub fn apply_to_vehicle(&self, nominal: &VehicleConfig) -> VehicleConfig {
        let mut v = nominal.clone();
        let m = &mut v.mass;
        let dry0 = m.dry_kg;
        let wet0 = m.dry_kg + m.propellant_kg;
        m.dry_kg = (dry0 + self.dry_mass_kg).max(1.0);
        m.propellant_kg = (m.propellant_kg + self.propellant_kg).max(0.0);
        let dry_ratio = m.dry_kg / dry0;
        let wet_ratio = (m.dry_kg + m.propellant_kg) / wet0;
        for i in 0..3 {
            v.inertia.dry_kg_m2[i] *= dry_ratio;
            v.inertia.full_kg_m2[i] *= wet_ratio;
        }
        let off = self.com_offset_m;
        v.geometry.com_height_above_base_m += off[2];
        // Every sensor stays at its structural mount, the IMUs included. An
        // IMU mount component at 0 becomes `-off` (the negation, as the
        // stage-2 plant placed unit A, at the nominal CoM), and a component
        // without an offset is left alone, so unit A's lever arm is bit for
        // bit the stage-2 one.
        for i in 0..3 {
            v.engine.gimbal_point_body_m[i] -= off[i];
            for unit in 0..SENSOR_UNITS {
                v.sensors.gnss.antenna_body_m[unit][i] -= off[i];
                v.sensors.altimeter.mount_body_m[unit][i] -= off[i];
                let m = &mut v.sensors.imu.mount_body_m[unit][i];
                if off[i] != 0.0 {
                    *m = if *m == 0.0 { -off[i] } else { *m - off[i] };
                }
            }
        }
        v.engine.throttle_time_constant_s *= 1.0 + self.throttle_time_constant_fraction;
        v
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn params() -> DispersionParams {
        let n = |sigma: f64| Spec {
            sigma,
            ..Default::default()
        };
        DispersionParams {
            enabled: true,
            dry_mass_kg: n(10.0),
            propellant_kg: Spec {
                dist: Distribution::Uniform,
                sigma: 0.0,
                bound: Some(5.0),
            },
            com_offset_lateral_m: n(0.01),
            thrust_bias_fraction: Spec {
                sigma: 0.02,
                bound: Some(0.01),
                ..Default::default()
            },
            ..Default::default()
        }
    }

    #[test]
    fn disabled_draws_nothing() {
        let mut p = params();
        p.enabled = false;
        assert_eq!(Draw::new(&p, 1), None);
    }

    #[test]
    fn same_seed_same_draw_and_independent_streams() {
        let p = params();
        let a = Draw::new(&p, 7).unwrap();
        assert_eq!(a, Draw::new(&p, 7).unwrap());
        assert_ne!(a, Draw::new(&p, 8).unwrap());
        // Turning another quantity on or off does not change this one.
        let mut q = p.clone();
        q.com_offset_lateral_m = Spec::default();
        q.altimeter_bias_m = Spec {
            sigma: 0.1,
            ..Default::default()
        };
        let b = Draw::new(&q, 7).unwrap();
        assert_eq!(a.dry_mass_kg, b.dry_mass_kg);
        assert_eq!(a.thrust_bias_fraction, b.thrust_bias_fraction);
        assert_eq!(b.com_offset_m, [0.0; 3]);
        // Unconfigured quantities draw exactly zero.
        assert_eq!(a.altimeter_bias_m, 0.0);
    }

    #[test]
    fn draws_follow_their_distribution_and_bounds() {
        let p = params();
        let n = 20_000;
        let draws: Vec<Draw> = (0..n).map(|s| Draw::new(&p, s).unwrap()).collect();
        let stats = |f: &dyn Fn(&Draw) -> f64| {
            let m = draws.iter().map(f).sum::<f64>() / n as f64;
            let sd = (draws.iter().map(|d| (f(d) - m).powi(2)).sum::<f64>() / n as f64).sqrt();
            let max = draws.iter().map(|d| f(d).abs()).fold(0.0, f64::max);
            (m, sd, max)
        };
        // Normal, 3-sigma truncation: sd 0.986 sigma.
        let (m, sd, max) = stats(&|d| d.dry_mass_kg);
        assert!(
            m.abs() < 0.3 && (sd / 10.0 - 0.986).abs() < 0.03,
            "{m} {sd}"
        );
        assert!(max <= 30.0);
        // Uniform on [-5, 5]: sd 5/sqrt(3).
        let (m, sd, max) = stats(&|d| d.propellant_kg);
        assert!(
            m.abs() < 0.1 && (sd - 5.0 / 3f64.sqrt()).abs() < 0.05,
            "{m} {sd}"
        );
        assert!(max <= 5.0);
        // Tight bound: half a sigma.
        let (_, _, max) = stats(&|d| d.thrust_bias_fraction);
        assert!(max <= 0.01 && max > 0.009);
    }

    #[test]
    fn vehicle_copy_moves_mass_and_geometry() {
        let v = VehicleConfig::baseline();
        let d = Draw {
            dry_mass_kg: 8.0,
            propellant_kg: -4.0,
            com_offset_m: [0.01, -0.02, 0.05],
            throttle_time_constant_fraction: 0.1,
            ..Default::default()
        };
        let w = d.apply_to_vehicle(&v);
        assert_eq!(w.mass.dry_kg, 808.0);
        assert_eq!(w.mass.propellant_kg, 396.0);
        assert!((w.inertia.dry_kg_m2[0] / v.inertia.dry_kg_m2[0] - 1.01).abs() < 1e-12);
        assert!((w.inertia.full_kg_m2[2] / v.inertia.full_kg_m2[2] - 1.0033333).abs() < 1e-6);
        assert!((w.geometry.com_height_above_base_m - 3.05).abs() < 1e-12);
        assert!((w.engine.gimbal_point_body_m[2] + 2.55).abs() < 1e-12);
        assert!((w.engine.gimbal_point_body_m[0] + 0.01).abs() < 1e-12);
        assert!((w.engine.throttle_time_constant_s - 0.11).abs() < 1e-12);
        // A zero draw leaves the vehicle exactly nominal.
        assert_eq!(
            format!("{:?}", Draw::default().apply_to_vehicle(&v)),
            format!("{v:?}")
        );
    }

    #[test]
    fn bad_specs_are_rejected() {
        let mut p = DispersionParams::default();
        p.dry_mass_kg.sigma = -1.0;
        assert!(p.validate().is_err());
        let mut p = DispersionParams::default();
        p.altimeter_bias_m.dist = Distribution::Uniform;
        assert!(p.validate().is_err());
        let mut p = DispersionParams::default();
        p.thrust_bias_fraction.sigma = 0.3;
        assert!(p.validate().is_err());
    }
}
