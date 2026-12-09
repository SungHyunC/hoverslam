//! Dynamics against analytic solutions and conservation laws.

use hs_sim::config::VehicleConfig;
use hs_sim::dynamics::{Inputs, Plant, State};
use hs_sim::math::{Quat, Vec3};
use hs_sim::scenario::Contact;
use hs_sim::sim::DT;

fn vehicle(drag: bool) -> VehicleConfig {
    let mut v = VehicleConfig::baseline();
    if !drag {
        v.aero.drag_coefficient = 0.0;
    }
    v
}

fn plant(v: &VehicleConfig) -> Plant {
    Plant::new(v, &Contact::default())
}

fn high_state(mass: f64) -> State {
    State {
        pos: Vec3::new(10.0, -5.0, 1000.0),
        vel: Vec3::ZERO,
        q: Quat::IDENTITY,
        omega: Vec3::ZERO,
        mass,
    }
}

fn propagate(p: &Plant, mut s: State, u: &Inputs, steps: usize) -> State {
    for _ in 0..steps {
        s = p.rk4_step(&s, u, DT);
    }
    s
}

#[test]
fn free_fall_matches_analytic_solution() {
    let v = vehicle(false);
    let p = plant(&v);
    let g = v.environment.g0_mps2;
    let mut s0 = high_state(1200.0);
    s0.vel = Vec3::new(1.5, -0.5, 4.0);
    let t = 3.0;
    let s = propagate(&p, s0, &Inputs::default(), 3000);
    // RK4 is exact for this polynomial trajectory up to rounding.
    let z = s0.pos.z + s0.vel.z * t - 0.5 * g * t * t;
    assert!((s.pos.z - z).abs() < 1e-9, "z {} vs {}", s.pos.z, z);
    assert!((s.vel.z - (s0.vel.z - g * t)).abs() < 1e-10);
    assert!((s.pos.x - (s0.pos.x + 1.5 * t)).abs() < 1e-10);
    assert!((s.pos.y - (s0.pos.y - 0.5 * t)).abs() < 1e-10);
    assert_eq!(s.mass, 1200.0);
    assert!(s.omega.norm() < 1e-15);
}

#[test]
fn fall_with_drag_matches_terminal_velocity_solution() {
    let v = vehicle(true);
    let p = plant(&v);
    let g = v.environment.g0_mps2;
    let m = 1200.0;
    let k = 0.5 * v.aero.air_density_kgpm3 * v.aero.drag_coefficient * v.aero.reference_area_m2;
    let vt = (m * g / k).sqrt();
    let t = 5.0;
    let s = propagate(&p, high_state(m), &Inputs::default(), 5000);
    // v(t) = -vt tanh(g t / vt),  z(t) = z0 - vt^2/g ln cosh(g t / vt)
    let v_exact = -vt * (g * t / vt).tanh();
    let z_exact = 1000.0 - vt * vt / g * (g * t / vt).cosh().ln();
    assert!(
        (s.vel.z - v_exact).abs() < 1e-9,
        "v {} vs {}",
        s.vel.z,
        v_exact
    );
    assert!(
        (s.pos.z - z_exact).abs() < 1e-8,
        "z {} vs {}",
        s.pos.z,
        z_exact
    );
}

#[test]
fn thrust_equal_to_weight_is_an_equilibrium() {
    let mut v = vehicle(true);
    v.engine.isp_s = 1e15; // no mass depletion
    let p = plant(&v);
    let m = 1100.0;
    let u = Inputs {
        thrust_n: m * v.environment.g0_mps2,
        ..Default::default()
    };
    let s0 = high_state(m);
    let s = propagate(&p, s0, &u, 10_000);
    assert!((s.pos - s0.pos).norm() < 1e-9, "drift {:?}", s.pos - s0.pos);
    assert!(s.vel.norm() < 1e-10);
    assert!(s.omega.norm() < 1e-15);
    assert!(s.q.angle_to(Quat::IDENTITY) < 1e-15);
}

#[test]
fn constant_thrust_follows_rocket_equation() {
    let v = vehicle(false);
    let p = plant(&v);
    let g = v.environment.g0_mps2;
    let thrust = 16_000.0;
    let ve = v.engine.isp_s * g;
    let mdot = thrust / ve;
    let m0 = 1200.0;
    let t = 5.0;
    let s = propagate(
        &p,
        high_state(m0),
        &Inputs {
            thrust_n: thrust,
            ..Default::default()
        },
        5000,
    );
    let m = m0 - mdot * t;
    assert!((s.mass - m).abs() < 1e-9, "mass {} vs {}", s.mass, m);
    // Tsiolkovsky with gravity loss.
    let v_exact = ve * (m0 / m).ln() - g * t;
    assert!(
        (s.vel.z - v_exact).abs() < 1e-9,
        "v {} vs {}",
        s.vel.z,
        v_exact
    );
    // Over 1 s at full thrust the engine burns T / (Isp g0) = 8.158 kg.
    assert!((v.mass_flow(v.engine.max_thrust_n) - 8.157_729).abs() < 1e-5);
}

#[test]
fn mass_stops_at_dry_mass() {
    let v = vehicle(false);
    let p = plant(&v);
    let s = propagate(
        &p,
        high_state(800.5),
        &Inputs {
            thrust_n: 20_000.0,
            ..Default::default()
        },
        1000,
    );
    assert_eq!(s.mass, v.mass.dry_kg);
}

#[test]
fn constant_body_rate_gives_expected_attitude() {
    let v = vehicle(false);
    let p = plant(&v);
    // About a principal axis of a torque-free body, ω stays constant and
    // q(t) = q0 ⊗ exp(ω t / 2).
    for omega in [
        Vec3::new(0.0, 0.0, 2.0),
        Vec3::new(0.7, 0.0, 0.0),
        Vec3::new(0.3, -0.4, 0.0),
    ] {
        let q0 = Quat::from_axis_angle(Vec3::new(1.0, 2.0, 0.5), 0.4);
        let s0 = State {
            q: q0,
            omega,
            ..high_state(1000.0)
        };
        let t = 2.0;
        let s = propagate(&p, s0, &Inputs::default(), 2000);
        let expected = q0.compose(Quat::from_rotation_vector(omega * t));
        let err = s.q.angle_to(expected);
        assert!(err < 1e-10, "omega {omega:?}: attitude error {err:e} rad");
        assert!((s.omega - omega).norm() < 1e-12);
        assert!((s.q.norm() - 1.0).abs() < 1e-15);
    }
}

#[test]
fn torque_free_tumble_conserves_angular_momentum_and_energy() {
    let v = vehicle(false);
    let p = plant(&v);
    let m = 1000.0;
    let i = p.inertia(m);
    let s0 = State {
        omega: Vec3::new(0.3, -0.2, 1.0),
        ..high_state(m)
    };
    let l0 = s0.q.rotate(i.hadamard(s0.omega));
    let e0 = 0.5 * s0.omega.dot(i.hadamard(s0.omega));
    let mut s = s0;
    for _ in 0..10 {
        s = propagate(&p, s, &Inputs::default(), 1000);
        let l = s.q.rotate(i.hadamard(s.omega));
        let e = 0.5 * s.omega.dot(i.hadamard(s.omega));
        assert!(
            (l - l0).norm() / l0.norm() < 1e-10,
            "angular momentum drift {:e}",
            (l - l0).norm()
        );
        assert!((e - e0).abs() / e0 < 1e-10, "energy drift {:e}", e - e0);
    }
    // The body precesses: ω changes direction in body axes but not in magnitude about z.
    assert!((s.omega.z - 1.0).abs() < 1e-12);
    assert!((s.omega - s0.omega).norm() > 1e-3);
}

#[test]
fn free_fall_conserves_mechanical_energy_and_horizontal_momentum() {
    let v = vehicle(false);
    let p = plant(&v);
    let g = v.environment.g0_mps2;
    let m = 1200.0;
    let s0 = State {
        vel: Vec3::new(3.0, 2.0, 10.0),
        ..high_state(m)
    };
    let energy = |s: &State| 0.5 * m * s.vel.dot(s.vel) + m * g * s.pos.z;
    let s = propagate(&p, s0, &Inputs::default(), 4000);
    assert!((energy(&s) - energy(&s0)).abs() / energy(&s0) < 1e-12);
    assert_eq!(s.vel.x * m, s0.vel.x * m);
    assert_eq!(s.vel.y * m, s0.vel.y * m);
}

#[test]
fn drag_only_removes_energy() {
    let v = vehicle(true);
    let p = plant(&v);
    let g = v.environment.g0_mps2;
    let m = 1200.0;
    let energy = |s: &State| 0.5 * m * s.vel.dot(s.vel) + m * g * s.pos.z;
    let mut s = State {
        vel: Vec3::new(30.0, 0.0, 40.0),
        ..high_state(m)
    };
    let mut e = energy(&s);
    for _ in 0..100 {
        s = propagate(&p, s, &Inputs::default(), 50);
        let e_next = energy(&s);
        assert!(e_next < e);
        e = e_next;
    }
}

#[test]
fn gimbaled_thrust_produces_the_expected_moment() {
    let v = vehicle(false);
    let p = plant(&v);
    let m = 1000.0;
    let thrust = 12_000.0;
    let dy = 0.05;
    let u = Inputs {
        thrust_n: thrust,
        gimbal: [0.0, dy],
        ..Default::default()
    };
    let s = propagate(&p, high_state(m), &u, 1);
    // F = T (sin δy, 0, cos δy) at r = (0, 0, -2.5): τy = r_z F_x = -2.5 T sin δy.
    let iyy = p.inertia(m).y;
    let alpha = -2.5 * thrust * dy.sin() / iyy;
    assert!(
        (s.omega.y - alpha * DT).abs() < 1e-6 * alpha.abs(),
        "{} vs {}",
        s.omega.y,
        alpha * DT
    );
    assert!(s.omega.x.abs() < 1e-15);
    // Positive δy pushes the vehicle toward +x (sideways component of thrust).
    assert!(s.vel.x > 0.0);
}

#[test]
fn inertia_follows_mass() {
    let v = vehicle(false);
    let p = plant(&v);
    assert_eq!(p.inertia(1200.0).to_array(), v.inertia.full_kg_m2);
    assert_eq!(p.inertia(800.0).to_array(), v.inertia.dry_kg_m2);
    assert!((p.inertia(1000.0).x - 3090.0).abs() < 1e-9);
}

/// The IMU mean of a step is the interval mean the ICD promises (§6.2):
/// for an upright, non-rotating vehicle the step's Δv equals
/// `(mean specific force − g) h` exactly, also in the step where the legs
/// touch down part-way through (where an end-of-step sample is far off).
#[test]
fn step_imu_is_the_interval_mean_through_touchdown() {
    let v = vehicle(false);
    let p = plant(&v);
    let g = Vec3::Z * v.environment.g0_mps2;
    let mut s = high_state(1200.0);
    s.pos = Vec3::new(0.0, 0.0, v.geometry.com_height_above_base_m + 0.01);
    s.vel = Vec3::new(0.0, 0.0, -1.0);
    let u = Inputs::default();
    let mut worst_mean = 0.0f64;
    let mut worst_end = 0.0f64;
    for _ in 0..200 {
        let (next, imu) = p.rk4_step_imu(&s, &u, DT);
        let dv = next.vel - s.vel;
        let from_mean = (imu.specific_force[0] - g) * DT;
        let end_sf = p.specific_force_body(&next, &u);
        let from_end = (end_sf - g) * DT;
        worst_mean = worst_mean.max((dv - from_mean).norm());
        worst_end = worst_end.max((dv - from_end).norm());
        s = next;
    }
    assert!(worst_mean < 1e-12, "interval mean off by {worst_mean}");
    assert!(
        worst_end > 1e-4,
        "the test must cross a contact transition ({worst_end})"
    );
}
