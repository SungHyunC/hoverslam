//! Per-seed dispersions and turbulence in whole simulations: each draw acts
//! where `docs/sim/models.md` says, with the documented sign, and the
//! dispersed hover scenario still flies.

use hs_msgs::ActuatorCommand;
use hs_sim::config::VehicleConfig;
use hs_sim::control::BuiltinController;
use hs_sim::dispersion::Draw;
use hs_sim::lockstep::Pacing;
use hs_sim::runner::{run, summarize, EndReason, RunOptions};
use hs_sim::scenario::{Scenario, TurbulenceModel};
use hs_sim::sim::Simulation;

const AIRBORNE: &str = r#"
[scenario]
name = "t"
duration_s = 10.0
[initial]
on_pad = false
position_m = [0.0, 0.0, 500.0]
[sensors]
noise_scale = 0.0
[limits]
max_altitude_m = 1000.0
"#;

fn scenario(extra: &str) -> Scenario {
    Scenario::parse(&format!("{AIRBORNE}{extra}")).unwrap()
}

fn engine_on(throttle: f64) -> ActuatorCommand {
    ActuatorCommand {
        engine_on: true,
        throttle,
        ..Default::default()
    }
}

/// Runs `ticks` physics ticks with the engine commanded on at `throttle`.
fn burn(s: &Scenario, seed: u64, ticks: u64) -> Simulation {
    let mut sim = Simulation::new(&VehicleConfig::baseline(), s, seed);
    sim.command(engine_on(1.0));
    for _ in 0..ticks {
        sim.step();
    }
    sim
}

#[test]
fn mass_draws_set_the_initial_mass() {
    let s = scenario(
        "[dispersions]\nenabled = true\n\
         dry_mass_kg = { dist = \"uniform\", bound = 20.0 }\n\
         propellant_kg = { dist = \"uniform\", bound = 10.0 }\n",
    );
    for seed in 1..5 {
        let sim = Simulation::new(&VehicleConfig::baseline(), &s, seed);
        let d = *sim.dispersion().unwrap();
        assert_eq!(d, Draw::new(&s.dispersions, seed).unwrap());
        assert!(d.dry_mass_kg != 0.0 && d.dry_mass_kg.abs() <= 20.0);
        let m = 800.0 + d.dry_mass_kg + 400.0 + d.propellant_kg;
        assert!((sim.state().mass - m).abs() < 1e-9);
        assert!((sim.propellant_kg() - (400.0 + d.propellant_kg)).abs() < 1e-9);
    }
}

#[test]
fn thrust_bias_scales_actual_thrust() {
    let s = scenario(
        "[dispersions]\nenabled = true\nthrust_bias_fraction = { dist = \"uniform\", bound = 0.03 }\n",
    );
    let nominal = burn(&scenario(""), 3, 1000);
    let biased = burn(&s, 3, 1000);
    let b = biased.dispersion().unwrap().thrust_bias_fraction;
    assert!(b != 0.0);
    let ratio = biased.truth().thrust_n / nominal.truth().thrust_n;
    assert!((ratio - (1.0 + b)).abs() < 1e-12, "{ratio} vs {}", 1.0 + b);
    // Mass flow follows the actual thrust (same Isp).
    let used = |sim: &Simulation| sim.propellant_used_kg();
    assert!((used(&biased) / used(&nominal) - (1.0 + b)).abs() < 1e-9);
}

#[test]
fn misalignment_and_lateral_com_offset_torque_the_vehicle() {
    // +x misalignment tilts the thrust like a +x gimbal angle: the thrust
    // gets a −y body component at the gimbal below the CoM, which rolls the
    // vehicle about −x. The resolver still reads a centered gimbal.
    let s = scenario(
        "[dispersions]\nenabled = true\nthrust_misalignment_rad = { dist = \"uniform\", bound = 0.005 }\n",
    );
    let mut seed = 1;
    let d = loop {
        let d = Draw::new(&s.dispersions, seed).unwrap();
        if d.thrust_misalignment_rad[0] > 0.002 && d.thrust_misalignment_rad[1].abs() < 0.001 {
            break d;
        }
        seed += 1;
    };
    let mut sim = burn(&s, seed, 500);
    assert_eq!(*sim.dispersion().unwrap(), d);
    let w = sim.state().omega;
    assert!(w.x < -1e-3, "{w:?}");
    assert!(w.y.abs() < w.x.abs(), "{w:?}");
    assert_eq!(sim.sensor_frame().gimbal_angle_meas_rad, [0.0, 0.0]);
    let nominal = burn(&scenario(""), seed, 500);
    assert!(nominal.state().omega.norm() < 1e-12);

    // CoM offset +x: the thrust line passes −x of the CoM, torque +y.
    let s = scenario(
        "[dispersions]\nenabled = true\ncom_offset_lateral_m = { dist = \"uniform\", bound = 0.03 }\n",
    );
    let mut seed = 1;
    while {
        let c = Draw::new(&s.dispersions, seed).unwrap().com_offset_m;
        !(c[0] > 0.01 && c[1].abs() < 0.003)
    } {
        seed += 1;
    }
    let sim = burn(&s, seed, 500);
    let w = sim.state().omega;
    assert!(w.y > 1e-3, "{w:?}");
    assert!(w.x.abs() < w.y.abs(), "{w:?}");
}

#[test]
fn sensor_biases_appear_in_the_frame() {
    let s = Scenario::parse(
        "[scenario]\nname = \"pad\"\nduration_s = 2.0\n[sensors]\nnoise_scale = 0.0\n\
         [dispersions]\nenabled = true\n\
         gnss_position_bias_horizontal_m = { dist = \"uniform\", bound = 1.0 }\n\
         gnss_position_bias_vertical_m = { dist = \"uniform\", bound = 1.0 }\n\
         altimeter_bias_m = { dist = \"uniform\", bound = 0.05 }\n\
         chamber_pressure_bias_pa = { dist = \"uniform\", bound = 3.0e4 }\n\
         gimbal_resolver_bias_rad = { dist = \"uniform\", bound = 1.0e-3 }\n",
    )
    .unwrap();
    let mut nominal_s = s.clone();
    nominal_s.dispersions.enabled = false;
    let v = VehicleConfig::baseline();
    let mut a = Simulation::new(&v, &s, 9);
    let mut n = Simulation::new(&v, &nominal_s, 9);
    for _ in 0..200 {
        a.step();
        n.step();
    }
    let d = *a.dispersion().unwrap();
    let (fa, fn_) = (a.sensor_frame(), n.sensor_frame());
    assert!(fn_.gnss_valid && fa.gnss_valid);
    for i in 0..3 {
        let got = fa.gnss_position_m[i] - fn_.gnss_position_m[i];
        assert!((got - d.gnss_position_bias_m[i]).abs() < 1e-12, "axis {i}");
    }
    assert!((fa.altimeter_range_m - fn_.altimeter_range_m - d.altimeter_bias_m).abs() < 1e-12);
    assert_eq!(fa.engine_chamber_pressure_pa, d.chamber_pressure_bias_pa);
    assert_eq!(fa.gimbal_angle_meas_rad, d.gimbal_resolver_bias_rad);
    // The vehicle itself is untouched by sensor biases.
    assert_eq!(a.state(), n.state());
}

#[test]
fn bundled_hover_keeps_turbulence_and_dispersions_off() {
    // sil-hover and the stage-1 numbers depend on this.
    let s = Scenario::hover();
    assert!(!s.dispersions.enabled);
    assert_eq!(s.wind.turbulence.model, TurbulenceModel::None);
}

fn dispersed() -> Scenario {
    Scenario::parse(include_str!("../scenarios/hover_dispersed.toml")).unwrap()
}

#[test]
fn dispersed_hover_flies_and_records_its_draw() {
    let s = dispersed();
    let v = VehicleConfig::baseline();
    assert!(s.dispersions.enabled);
    assert_eq!(s.wind.turbulence.model, TurbulenceModel::Dryden);
    for seed in 1..=4 {
        let mut c = BuiltinController::new(&v, &s.mission);
        let mut csv = Vec::new();
        let out = run(
            &v,
            &s,
            &mut c,
            RunOptions {
                seed,
                pacing: Pacing::Afap,
                truth_log: Some(&mut csv),
                truth_udp: None,
                stop: None,
                sensor_log: None,
            },
        );
        assert_eq!(out.end, EndReason::Landed, "seed {seed}");
        let sum = summarize(
            &s,
            &out,
            seed,
            "standalone-builtin",
            Pacing::Afap,
            None,
            None,
        );
        assert!(sum.pass.pass, "seed {seed}: {sum:#?}");
        assert_eq!(sum.dispersions, Draw::new(&s.dispersions, seed));
        let json = serde_json::to_value(&sum).unwrap();
        assert!(json["dispersions"]["thrust_bias_fraction"].is_f64());

        // Same seed: identical run, turbulence included.
        let mut c2 = BuiltinController::new(&v, &s.mission);
        let mut csv2 = Vec::new();
        let _ = run(
            &v,
            &s,
            &mut c2,
            RunOptions {
                seed,
                pacing: Pacing::Afap,
                truth_log: Some(&mut csv2),
                truth_udp: None,
                stop: None,
                sensor_log: None,
            },
        );
        assert!(csv == csv2, "seed {seed} not reproducible");
    }
}

#[test]
fn turbulence_changes_the_wind_but_not_the_draw() {
    let mut calm = dispersed();
    calm.wind.turbulence.model = TurbulenceModel::None;
    let turbulent = dispersed();
    let v = VehicleConfig::baseline();
    let mut a = Simulation::new(&v, &calm, 2);
    let mut b = Simulation::new(&v, &turbulent, 2);
    // Same dispersion draw with and without turbulence (separate streams).
    assert_eq!(a.dispersion(), b.dispersion());
    let mut max_diff: f64 = 0.0;
    for _ in 0..5000 {
        a.step();
        b.step();
        max_diff = max_diff.max((b.truth().wind - a.truth().wind).norm());
    }
    assert!(max_diff > 0.05, "{max_diff}");
}
