//! Opt-in render export (`hs-sim --render-export DIR`): what a 3D render of
//! the flight needs beyond `truth.csv`, read from the simulation without
//! changing it.
//!
//! * `render.csv`, one row per `truth.csv` row (same ticks): the aerodynamic
//!   and contact forces (world), the thrust direction in body axes with the
//!   dispersed misalignment, and each leg's compression;
//! * `render_geometry.json`, written at the end of the run: the run's own
//!   (dispersed) contact points, base, nose and gimbal point in body axes,
//!   the dispersion draw and the contact model.
//!
//! Every value is computed from the state the run already holds with
//! read-only accessors; nothing here feeds back into the simulation, so a run
//! with the export is the same run as one without (`sim/tests/cli.rs`
//! checks that `truth.csv` and `summary.json` are byte-identical).

use std::io::Write;

use serde::Serialize;

use crate::dispersion::Draw;
use crate::scenario::Contact;
use crate::sim::Simulation;

/// Header of `render.csv` for a vehicle with `legs` landing legs.
pub fn header(legs: usize) -> String {
    let mut h = String::from(
        "tick,met_s,aero_x_n,aero_y_n,aero_z_n,contact_x_n,contact_y_n,contact_z_n,\
thrust_dir_x,thrust_dir_y,thrust_dir_z",
    );
    for i in 0..legs {
        h.push_str(&format!(",leg_compression_{i}_m"));
    }
    h
}

/// Writes the `render.csv` row of the simulation's current tick.
pub fn write_row(w: &mut dyn Write, sim: &Simulation) -> std::io::Result<()> {
    let s = sim.state();
    let p = sim.plant();
    let truth = sim.truth();
    let aero = p.drag_force(s, truth.wind);
    let contact = p.leg_forces(s).force_world;
    let dir = p.thrust_direction_body(truth.gimbal);
    // `{}` prints the shortest string that round-trips the f64, as truth.csv.
    write!(
        w,
        "{},{},{},{},{},{},{},{},{},{},{}",
        truth.tick,
        truth.met_s(),
        aero.x,
        aero.y,
        aero.z,
        contact.x,
        contact.y,
        contact.z,
        dir.x,
        dir.y,
        dir.z
    )?;
    for c in p.leg_compressions(s) {
        write!(w, ",{c}")?;
    }
    writeln!(w)
}

/// `render_geometry.json`: the run's structural points and contact model.
#[derive(Debug, Clone, Serialize)]
pub struct Geometry {
    /// Leg contact points relative to the CoM, body frame [m], in leg order
    /// (the vehicle file's layout, moved by the lateral CoM offset).
    pub leg_contact_body_m: Vec<[f64; 3]>,
    /// Base center (landing-gear plane on the axis) relative to the CoM, body [m].
    pub base_body_m: [f64; 3],
    /// Nose tip relative to the CoM, body [m].
    pub nose_body_m: [f64; 3],
    /// Gimbal pivot relative to the CoM, body [m].
    pub gimbal_point_body_m: [f64; 3],
    /// Fixed thrust misalignment about body x, y [rad].
    pub thrust_misalignment_rad: [f64; 2],
    /// CoM offset of the dispersion draw, body [m] (zero without dispersions).
    pub com_offset_m: [f64; 3],
    /// The whole dispersion draw, if dispersions are on.
    pub dispersion: Option<Draw>,
    /// Contact model of the scenario.
    pub contact: ContactModel,
    /// Rows of `render.csv` per second (the truth log rate).
    pub log_hz: u32,
}

/// The scenario's ground contact model.
#[derive(Debug, Clone, Copy, Serialize)]
pub struct ContactModel {
    /// Vertical stiffness per leg [N/m].
    pub stiffness_npm: f64,
    /// Vertical damping per leg [N s/m].
    pub damping_nspm: f64,
    /// Gear failure beyond this compression [m].
    pub max_compression_m: f64,
}

impl Geometry {
    /// Geometry of `sim` (constant over a run).
    pub fn of(sim: &Simulation, contact: &Contact, log_hz: u32) -> Self {
        let p = sim.plant();
        let draw = sim.dispersion().copied();
        Self {
            leg_contact_body_m: p.legs().iter().map(|l| l.to_array()).collect(),
            base_body_m: p.base_body.to_array(),
            nose_body_m: p.nose_body.to_array(),
            gimbal_point_body_m: p.gimbal_point().to_array(),
            thrust_misalignment_rad: p.thrust_misalignment(),
            com_offset_m: draw.map_or([0.0; 3], |d| d.com_offset_m),
            dispersion: draw,
            contact: ContactModel {
                stiffness_npm: contact.stiffness_npm,
                damping_nspm: contact.damping_nspm,
                max_compression_m: contact.max_compression_m,
            },
            log_hz,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::VehicleConfig;
    use crate::scenario::Scenario;

    #[test]
    fn header_has_one_column_per_leg() {
        let h = header(4);
        assert!(h.starts_with("tick,met_s,aero_x_n"));
        assert!(h.ends_with(",leg_compression_3_m"));
        assert_eq!(h.split(',').count(), 11 + 4);
    }

    #[test]
    fn row_matches_header_and_rests_on_the_pad() {
        let v = VehicleConfig::baseline();
        let text = "[scenario]\nname = \"x\"\nduration_s = 5.0\n[initial]\non_pad = true\n";
        let sc: Scenario = toml::from_str(text).unwrap();
        let sim = Simulation::new(&v, &sc, 1);
        let mut out = Vec::new();
        write_row(&mut out, &sim).unwrap();
        let row = String::from_utf8(out).unwrap();
        let cols: Vec<f64> = row.trim().split(',').map(|c| c.parse().unwrap()).collect();
        assert_eq!(cols.len(), header(4).split(',').count());
        // Resting on four legs: each compressed by m g / (4 k), contact force = weight.
        let w = v.wet_mass_kg() * v.environment.g0_mps2;
        assert!((cols[7] - w).abs() < 1e-6);
        let d = w / (4.0 * sc.contact.stiffness_npm);
        for c in &cols[11..] {
            assert!((c - d).abs() < 1e-9);
        }
        let g = Geometry::of(&sim, &sc.contact, 100);
        assert_eq!(g.leg_contact_body_m.len(), 4);
        assert_eq!(g.gimbal_point_body_m, v.engine.gimbal_point_body_m);
    }
}
