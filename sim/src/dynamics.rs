//! 6-DOF rigid-body dynamics, integrated with classical RK4.
//!
//! State: CoM position and velocity (world), attitude quaternion (body to
//! world), body angular rate (body axes) and total mass. Inputs are held
//! constant over one step (zero-order hold): thrust magnitude, gimbal angles
//! and wind.
//!
//! Forces and moments:
//!
//! * gravity `m g0` along world −z (flat, non-rotating Earth);
//! * thrust along the gimbaled nozzle axis, acting at the gimbal point, so
//!   its moment about the CoM is `r_gimbal × F` (body axes);
//! * aerodynamic drag `−½ ρ Cd A |v_rel| v_rel` at the CoM, with
//!   `v_rel = v − wind` (no aerodynamic moment);
//! * landing legs: per-leg vertical spring-damper ground contact with
//!   viscous friction capped by Coulomb friction (see [`Plant::leg_forces`]).
//!
//! Rotational dynamics are Euler's equations with the principal inertia
//! interpolated in mass. The `İ ω` term of the variable-mass system is
//! neglected (simple model: propellant drains along the axis at low rate).
//! Mass decreases at `T / (Isp g0)` while there is propellant.

use crate::config::{VehicleConfig, SENSOR_UNITS};
use crate::engine::thrust_direction;
use crate::math::{hypot2, Quat, Vec3};
use crate::scenario::Contact;

/// Rigid-body state.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct State {
    /// CoM position, world [m].
    pub pos: Vec3,
    /// CoM velocity, world [m/s].
    pub vel: Vec3,
    /// Attitude, body to world (unit quaternion).
    pub q: Quat,
    /// Body angular rate, body axes [rad/s].
    pub omega: Vec3,
    /// Total mass [kg].
    pub mass: f64,
}

/// Time derivative of [`State`].
#[derive(Debug, Clone, Copy)]
struct Deriv {
    dpos: Vec3,
    dvel: Vec3,
    dq: Quat,
    domega: Vec3,
    dmass: f64,
}

/// Inputs held constant over a step.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Inputs {
    /// Thrust magnitude [N].
    pub thrust_n: f64,
    /// Actual gimbal angles about body x and y [rad].
    pub gimbal: [f64; 2],
    /// Wind velocity, world [m/s].
    pub wind: Vec3,
}

/// Net non-gravitational force and moment on the vehicle.
#[derive(Debug, Clone, Copy, Default)]
pub struct Loads {
    /// Sum of thrust, drag and contact forces, world [N].
    pub force_world: Vec3,
    /// Moment about the CoM, body axes [N m].
    pub torque_body: Vec3,
    /// Number of legs touching the ground.
    pub legs_in_contact: u32,
    /// Largest leg compression [m] (0 when airborne).
    pub max_compression_m: f64,
    /// Sum of leg normal forces [N].
    pub normal_force_n: f64,
}

/// Ideal IMU means over one integration step (see [`Plant::rk4_step_imu`]).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct StepImu {
    /// Mean specific force `a − g` at each IMU unit's mount (unit A at the
    /// CoM unless a CoM-offset dispersion moved it), body axes [m/s²].
    pub specific_force: [Vec3; SENSOR_UNITS],
    /// Mean body angular rate, body axes [rad/s].
    pub rate: Vec3,
}

/// Fixed physical parameters of the plant, precomputed from the vehicle
/// file and the scenario's contact model.
#[derive(Debug, Clone)]
pub struct Plant {
    g0: f64,
    dry_mass: f64,
    propellant_full: f64,
    inertia_dry: Vec3,
    inertia_full: Vec3,
    gimbal_point: Vec3,
    /// ½ ρ Cd A.
    drag_k: f64,
    /// Isp g0.
    exhaust_velocity: f64,
    legs: Vec<Vec3>,
    k_leg: f64,
    c_leg: f64,
    c_friction: f64,
    mu: f64,
    /// Body point of the nose tip.
    pub nose_body: Vec3,
    /// Height of the CoM above the leg contact plane.
    pub com_height: f64,
    /// Body point of the base center (the landing-gear plane on the vehicle axis).
    pub base_body: Vec3,
    /// Fixed thrust-axis misalignment about body x and y, added to the
    /// gimbal angles in the thrust direction [rad] (dispersion).
    thrust_misalignment: [f64; 2],
    /// Each IMU unit's position relative to the CoM, body frame [m]: the
    /// vehicle file's `[sensors.imu] mount_body_m`, moved by `-c` with a
    /// CoM-offset dispersion `c` (every unit stays at its structural mount,
    /// like every other sensor; unit A is at the nominal CoM).
    imu_mounts: [Vec3; SENSOR_UNITS],
}

impl Plant {
    /// Builds the plant from vehicle parameters and the contact model.
    pub fn new(v: &VehicleConfig, contact: &Contact) -> Self {
        let h = v.geometry.com_height_above_base_m;
        let r = v.geometry.leg_footprint_radius_m;
        let n = v.geometry.leg_count;
        let legs = (0..n)
            .map(|i| {
                let az = v.geometry.first_leg_azimuth_rad
                    + f64::from(i) * std::f64::consts::TAU / f64::from(n);
                Vec3::new(r * az.cos(), r * az.sin(), -h)
            })
            .collect();
        Self {
            g0: v.environment.g0_mps2,
            dry_mass: v.mass.dry_kg,
            propellant_full: v.mass.propellant_kg,
            inertia_dry: Vec3::from_array(v.inertia.dry_kg_m2),
            inertia_full: Vec3::from_array(v.inertia.full_kg_m2),
            gimbal_point: v.gimbal_point(),
            drag_k: 0.5
                * v.aero.air_density_kgpm3
                * v.aero.drag_coefficient
                * v.aero.reference_area_m2,
            exhaust_velocity: v.engine.isp_s * v.environment.g0_mps2,
            legs,
            k_leg: contact.stiffness_npm,
            c_leg: contact.damping_nspm,
            c_friction: contact.friction_damping_nspm,
            mu: contact.friction_coefficient,
            nose_body: Vec3::new(0.0, 0.0, v.geometry.length_m - h),
            com_height: h,
            base_body: Vec3::new(0.0, 0.0, -h),
            thrust_misalignment: [0.0; 2],
            imu_mounts: v.sensors.imu.mount_body_m.map(Vec3::from_array),
        }
    }

    /// Applies the CoM-offset lateral part and thrust misalignment of a
    /// dispersion draw. The vehicle passed to [`Plant::new`] must already
    /// carry the axial offset, the moved sensor mounts and the mass changes
    /// ([`crate::dispersion::Draw::apply_to_vehicle`]).
    pub fn apply_dispersion(&mut self, d: &crate::dispersion::Draw) {
        let lateral = Vec3::new(d.com_offset_m[0], d.com_offset_m[1], 0.0);
        for leg in &mut self.legs {
            *leg -= lateral;
        }
        self.nose_body -= lateral;
        self.base_body -= lateral;
        self.thrust_misalignment = d.thrust_misalignment_rad;
    }

    /// Standard gravity [m/s^2].
    pub fn g0(&self) -> f64 {
        self.g0
    }

    /// Dry mass [kg].
    pub fn dry_mass(&self) -> f64 {
        self.dry_mass
    }

    /// Leg contact points, body frame.
    pub fn legs(&self) -> &[Vec3] {
        &self.legs
    }

    /// Principal inertia at `mass` (linear between dry and full).
    pub fn inertia(&self, mass: f64) -> Vec3 {
        let frac = if self.propellant_full > 0.0 {
            ((mass - self.dry_mass) / self.propellant_full).clamp(0.0, 1.0)
        } else {
            0.0
        };
        self.inertia_dry + (self.inertia_full - self.inertia_dry) * frac
    }

    /// CoM height that rests the vehicle upright on the pad in static
    /// equilibrium (legs compressed by `m g / (n k)`).
    pub fn resting_height(&self, mass: f64) -> f64 {
        self.com_height - mass * self.g0 / (self.legs.len() as f64 * self.k_leg)
    }

    /// Compression of each leg [m] (0 when its tip is above the ground), in
    /// the order of [`Plant::legs`].
    pub fn leg_compressions(&self, s: &State) -> Vec<f64> {
        self.legs
            .iter()
            .map(|&r_b| (-(s.pos.z + s.q.rotate(r_b).z)).max(0.0))
            .collect()
    }

    /// Ground reaction of the legs: for each leg tip below z = 0, normal force
    /// `N = k d − c ḋ` (no adhesion, `N ≥ 0`) and horizontal friction
    /// `−c_f v_tip`, capped at `μ N`.
    pub fn leg_forces(&self, s: &State) -> Loads {
        let mut out = Loads::default();
        for &r_b in &self.legs {
            let r_w = s.q.rotate(r_b);
            let depth = -(s.pos.z + r_w.z);
            if depth <= 0.0 {
                continue;
            }
            let v_tip = s.vel + s.q.rotate(s.omega.cross(r_b));
            let normal = self.k_leg * depth - self.c_leg * v_tip.z;
            out.max_compression_m = out.max_compression_m.max(depth);
            if normal <= 0.0 {
                continue;
            }
            let mut fx = -self.c_friction * v_tip.x;
            let mut fy = -self.c_friction * v_tip.y;
            let ft = hypot2(fx, fy);
            let cap = self.mu * normal;
            if ft > cap {
                fx *= cap / ft;
                fy *= cap / ft;
            }
            let f = Vec3::new(fx, fy, normal);
            out.force_world += f;
            out.torque_body += r_b.cross(s.q.rotate_inv(f));
            out.legs_in_contact += 1;
            out.normal_force_n += normal;
        }
        out
    }

    /// All non-gravitational loads for state `s` and inputs `u`.
    pub fn loads(&self, s: &State, u: &Inputs) -> Loads {
        let mut l = self.leg_forces(s);
        if u.thrust_n != 0.0 {
            let m = self.thrust_misalignment;
            let dir = if m == [0.0; 2] {
                thrust_direction(u.gimbal)
            } else {
                thrust_direction([u.gimbal[0] + m[0], u.gimbal[1] + m[1]])
            };
            let f_body = dir * u.thrust_n;
            l.force_world += s.q.rotate(f_body);
            l.torque_body += self.gimbal_point.cross(f_body);
        }
        if self.drag_k != 0.0 {
            let v_rel = s.vel - u.wind;
            l.force_world += v_rel * (-self.drag_k * v_rel.norm());
        }
        l
    }

    /// Gimbal pivot relative to the CoM, body frame [m] (moved by a CoM-offset
    /// dispersion like every structural point).
    pub fn gimbal_point(&self) -> Vec3 {
        self.gimbal_point
    }

    /// Fixed thrust-axis misalignment about body x and y [rad] (dispersion).
    pub fn thrust_misalignment(&self) -> [f64; 2] {
        self.thrust_misalignment
    }

    /// Unit thrust direction in body axes for actual gimbal angles `gimbal`,
    /// the misalignment included: the direction [`Plant::loads`] applies the
    /// thrust along. Read-only, for the render export (`crate::render_export`).
    pub fn thrust_direction_body(&self, gimbal: [f64; 2]) -> Vec3 {
        let m = self.thrust_misalignment;
        if m == [0.0; 2] {
            thrust_direction(gimbal)
        } else {
            thrust_direction([gimbal[0] + m[0], gimbal[1] + m[1]])
        }
    }

    /// Aerodynamic drag on the vehicle for state `s` in wind `wind`, world
    /// [N]: the drag term of [`Plant::loads`]. Read-only, for the render
    /// export.
    pub fn drag_force(&self, s: &State, wind: Vec3) -> Vec3 {
        if self.drag_k == 0.0 {
            return Vec3::ZERO;
        }
        let v_rel = s.vel - wind;
        v_rel * (-self.drag_k * v_rel.norm())
    }

    /// Specific force (`a − g`) at the CoM in body axes, what an ideal
    /// accelerometer reads.
    pub fn specific_force_body(&self, s: &State, u: &Inputs) -> Vec3 {
        let l = self.loads(s, u);
        s.q.rotate_inv(l.force_world / s.mass)
    }

    fn deriv(&self, s: &State, u: &Inputs) -> Deriv {
        // Keep in step with rk4_step_imu, which recovers the specific force
        // as dvel + g.
        let l = self.loads(s, u);
        let acc = l.force_world / s.mass - Vec3::Z * self.g0;
        let i = self.inertia(s.mass);
        let w = s.omega;
        // Euler: I ω̇ = τ − ω × (I ω), principal axes.
        let domega = (l.torque_body - w.cross(i.hadamard(w))).hadamard(Vec3::new(
            1.0 / i.x,
            1.0 / i.y,
            1.0 / i.z,
        ));
        let dmass = if s.mass > self.dry_mass {
            -u.thrust_n / self.exhaust_velocity
        } else {
            0.0
        };
        Deriv {
            dpos: s.vel,
            dvel: acc,
            dq: s.q.derivative(w),
            domega,
            dmass,
        }
    }

    fn advance(s: &State, d: &Deriv, h: f64) -> State {
        State {
            pos: s.pos + d.dpos * h,
            vel: s.vel + d.dvel * h,
            q: s.q.add_scaled(d.dq, h),
            omega: s.omega + d.domega * h,
            mass: s.mass + d.dmass * h,
        }
    }

    /// One classical RK4 step of length `h` with inputs held constant.
    /// The quaternion is renormalized and the mass clamped at the dry mass
    /// after the step.
    pub fn rk4_step(&self, s: &State, u: &Inputs, h: f64) -> State {
        self.rk4_step_imu(s, u, h).0
    }

    /// [`Self::rk4_step`], also returning what an ideal IMU measures over the
    /// step: the means of the body-frame specific force and of the angular
    /// rate over `(t, t + h]`, as the same RK4 quadrature (weights 1, 2, 2,
    /// 1 over 6) of the four stage values that produces the velocity and
    /// attitude increments. A contact force that switches on during the step
    /// therefore enters the IMU mean exactly as it enters the step's Δv
    /// (docs/icd.md section 6.2: the IMU value is the interval mean).
    pub fn rk4_step_imu(&self, s: &State, u: &Inputs, h: f64) -> (State, StepImu) {
        let s2 = |k: &Deriv, f: f64| Self::advance(s, k, f * h);
        let k1 = self.deriv(s, u);
        let st2 = s2(&k1, 0.5);
        let k2 = self.deriv(&st2, u);
        let st3 = s2(&k2, 0.5);
        let k3 = self.deriv(&st3, u);
        let st4 = s2(&k3, 1.0);
        let k4 = self.deriv(&st4, u);
        let g = Vec3::Z * self.g0;
        // Specific force at each IMU mount r: the CoM value plus the
        // lever-arm terms ω̇ × r + ω × (ω × r), each RK4 stage with its own ω
        // and ω̇, so the interval mean stays exact. Skipped for r = 0
        // (bit-identical nominal runs of unit A).
        let com = [
            s.q.normalized().rotate_inv(k1.dvel + g),
            st2.q.normalized().rotate_inv(k2.dvel + g),
            st3.q.normalized().rotate_inv(k3.dvel + g),
            st4.q.normalized().rotate_inv(k4.dvel + g),
        ];
        let stages = [(s, &k1), (&st2, &k2), (&st3, &k3), (&st4, &k4)];
        let mean = |r: Vec3| {
            let lever = r != Vec3::ZERO;
            let sf = |i: usize| {
                let (st, k) = stages[i];
                if lever {
                    com[i] + k.domega.cross(r) + st.omega.cross(st.omega.cross(r))
                } else {
                    com[i]
                }
            };
            (sf(0) + (sf(1) + sf(2)) * 2.0 + sf(3)) * (1.0 / 6.0)
        };
        let imu = StepImu {
            specific_force: self.imu_mounts.map(mean),
            rate: (s.omega + (st2.omega + st3.omega) * 2.0 + st4.omega) * (1.0 / 6.0),
        };
        let w = h / 6.0;
        let sum = Deriv {
            dpos: k1.dpos + (k2.dpos + k3.dpos) * 2.0 + k4.dpos,
            dvel: k1.dvel + (k2.dvel + k3.dvel) * 2.0 + k4.dvel,
            dq: k1
                .dq
                .add_scaled(k2.dq, 2.0)
                .add_scaled(k3.dq, 2.0)
                .add_scaled(k4.dq, 1.0),
            domega: k1.domega + (k2.domega + k3.domega) * 2.0 + k4.domega,
            dmass: k1.dmass + 2.0 * (k2.dmass + k3.dmass) + k4.dmass,
        };
        let mut next = Self::advance(s, &sum, w);
        next.q = next.q.normalized();
        next.mass = next.mass.max(self.dry_mass);
        (next, imu)
    }

    /// IMU unit A's position relative to the CoM, body frame [m].
    pub fn imu_offset(&self) -> Vec3 {
        self.imu_mounts[0]
    }

    /// Every IMU unit's position relative to the CoM, body frame [m].
    pub fn imu_mounts(&self) -> [Vec3; SENSOR_UNITS] {
        self.imu_mounts
    }

    /// World position of a body-frame point.
    pub fn point_world(s: &State, r_body: Vec3) -> Vec3 {
        s.pos + s.q.rotate(r_body)
    }

    /// World velocity of a body-frame point.
    pub fn point_velocity(s: &State, r_body: Vec3) -> Vec3 {
        s.vel + s.q.rotate(s.omega.cross(r_body))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn airborne_plant() -> (VehicleConfig, Plant) {
        let v = VehicleConfig::baseline();
        let p = Plant::new(&v, &Contact::default());
        (v, p)
    }

    #[test]
    fn resting_height_balances_weight() {
        let (v, p) = airborne_plant();
        let m = v.wet_mass_kg();
        let s = State {
            pos: Vec3::new(0.0, 0.0, p.resting_height(m)),
            vel: Vec3::ZERO,
            q: Quat::IDENTITY,
            omega: Vec3::ZERO,
            mass: m,
        };
        let l = p.leg_forces(&s);
        assert_eq!(l.legs_in_contact, 4);
        assert!((l.normal_force_n - m * p.g0()).abs() < 1e-6);
        assert!(l.torque_body.norm() < 1e-9);
    }

    /// The render export's force split adds up to the loads the plant
    /// integrates: contact + thrust + drag, bit for bit.
    #[test]
    fn render_force_split_matches_loads() {
        let (v, mut p) = airborne_plant();
        p.thrust_misalignment = [0.002, -0.001];
        let s = State {
            pos: Vec3::new(1.0, 2.0, 0.004),
            vel: Vec3::new(1.5, -0.7, -0.4),
            q: Quat::from_rotation_vector(Vec3::new(0.03, -0.05, 0.4)),
            omega: Vec3::new(0.01, 0.02, -0.03),
            mass: v.wet_mass_kg(),
        };
        let u = Inputs {
            thrust_n: 13_000.0,
            gimbal: [0.04, -0.06],
            wind: Vec3::new(3.6, -4.8, 0.2),
        };
        let l = p.loads(&s, &u);
        let thrust = s.q.rotate(p.thrust_direction_body(u.gimbal) * u.thrust_n);
        let sum = p.leg_forces(&s).force_world + thrust + p.drag_force(&s, u.wind);
        assert_eq!(sum.to_array(), l.force_world.to_array());
    }

    #[test]
    fn legs_are_on_the_footprint_circle() {
        let (v, p) = airborne_plant();
        for leg in p.legs() {
            assert!((leg.horizontal_norm() - v.geometry.leg_footprint_radius_m).abs() < 1e-12);
            assert_eq!(leg.z, -v.geometry.com_height_above_base_m);
        }
        // The layout is the vehicle file's: leg_count legs from first_leg_azimuth_rad.
        assert_eq!(p.legs().len(), v.geometry.leg_count as usize);
        let first = p.legs()[0];
        assert!((first.y.atan2(first.x) - v.geometry.first_leg_azimuth_rad).abs() < 1e-12);
    }
}
