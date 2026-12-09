//! Ground contact, touchdown assessment and loss detection.

use hs_msgs::ActuatorCommand;
use hs_sim::config::VehicleConfig;
use hs_sim::monitor::{GroundPhase, LossKind, PhysicsEnd};
use hs_sim::scenario::Scenario;
use hs_sim::sim::Simulation;

fn scenario(extra: &str) -> Scenario {
    Scenario::parse(&format!(
        "[scenario]\nname = \"t\"\nduration_s = 20.0\n[sensors]\nnoise_scale = 0.0\n{extra}"
    ))
    .unwrap()
}

/// Runs with the engine commanded off until the physics ends the run or `max_ticks` pass.
fn run_unpowered(sim: &mut Simulation, max_ticks: u64) -> Option<PhysicsEnd> {
    sim.command(ActuatorCommand::default());
    for _ in 0..max_ticks {
        if let Some(end) = sim.step() {
            return Some(end.clone());
        }
    }
    None
}

/// Drop from `height` (leg tips above the pad) with optional extra initial state.
fn drop_sim(height: f64, extra: &str) -> Simulation {
    let v = VehicleConfig::baseline();
    let z = v.geometry.com_height_above_base_m + height;
    let s = scenario(&format!(
        "[initial]\non_pad = false\nposition_m = [0.5, 0.0, {z}]\n{extra}"
    ));
    Simulation::new(&v, &s, 1)
}

#[test]
fn vehicle_rests_on_the_pad() {
    let v = VehicleConfig::baseline();
    let mut sim = Simulation::new(&v, &scenario(""), 1);
    let z0 = sim.state().pos.z;
    assert!(run_unpowered(&mut sim, 5000).is_none());
    let s = sim.state();
    assert!(s.vel.norm() < 1e-9, "creeping at {:?}", s.vel);
    assert!((s.pos.z - z0).abs() < 1e-9);
    assert_eq!(sim.truth().legs_in_contact, 4);
    assert_eq!(sim.monitor().phase, GroundPhase::OnPad);
    // Static leg compression m g / (4 k) = 1200 * 9.80665 / 1.2e6 = 9.8 mm.
    assert!((sim.truth().altitude_m + 0.009_806_65).abs() < 1e-9);
}

#[test]
fn soft_touchdown_is_assessed_and_settles() {
    // Drop 0.1 m: touchdown at sqrt(2 g h) = 1.40 m/s, inside the 2 m/s limit.
    let mut sim = drop_sim(0.1, "");
    let end = run_unpowered(&mut sim, 10_000);
    assert_eq!(end, Some(PhysicsEnd::Landed));
    let td = sim.monitor().touchdown.expect("touchdown recorded");
    let expected = (2.0 * 9.80665 * 0.1f64).sqrt();
    assert!(
        (td.vertical_speed_mps - expected).abs() < 0.01,
        "{}",
        td.vertical_speed_mps
    );
    assert!(td.ok());
    assert!((td.position_error_m - 0.5).abs() < 1e-6);
    assert!(td.tilt_rad < 1e-9);
    // Landed and settled for 2 s ends the run.
    assert!(sim.tick() > td.tick + 2000);
}

#[test]
fn hard_touchdown_is_a_crash() {
    // Drop 0.5 m: 3.13 m/s.
    let mut sim = drop_sim(0.5, "");
    match run_unpowered(&mut sim, 10_000) {
        Some(PhysicsEnd::Lost {
            loss: LossKind::HardTouchdown,
            detail,
        }) => {
            assert!(detail.contains("vertical 3.1"), "{detail}");
        }
        other => panic!("expected hard touchdown, got {other:?}"),
    }
    assert!(!sim.monitor().touchdown.unwrap().vertical_ok);
}

#[test]
fn lateral_speed_and_tilt_limits_are_checked() {
    let mut sim = drop_sim(0.05, "velocity_mps = [1.0, 0.0, 0.0]");
    assert!(matches!(
        run_unpowered(&mut sim, 10_000),
        Some(PhysicsEnd::Lost {
            loss: LossKind::HardTouchdown,
            ..
        })
    ));
    let td = sim.monitor().touchdown.unwrap();
    assert!(!td.lateral_ok && td.vertical_ok);

    let mut sim = drop_sim(0.6, "attitude_rotvec_rad = [0.2, 0.0, 0.0]");
    assert!(matches!(
        run_unpowered(&mut sim, 10_000),
        Some(PhysicsEnd::Lost {
            loss: LossKind::HardTouchdown,
            ..
        })
    ));
    let td = sim.monitor().touchdown.unwrap();
    assert!(!td.tilt_ok);
}

#[test]
fn tilted_vehicle_tips_over() {
    // Standing on two legs at 20 deg tilt: the CoM is 3 cm outside the
    // support line, so the vehicle falls over and passes the 25 deg limit.
    let v = VehicleConfig::baseline();
    let s = scenario(
        "[initial]\non_pad = false\nposition_m = [0.0, 0.0, 3.18]\nattitude_rotvec_rad = [0.0, 0.35, 0.0]",
    );
    let mut sim = Simulation::new(&v, &s, 1);
    match run_unpowered(&mut sim, 20_000) {
        Some(PhysicsEnd::Lost { loss, .. }) => {
            assert!(matches!(loss, LossKind::TipOver), "{loss:?}");
        }
        other => panic!("expected tip-over, got {other:?}"),
    }
}

#[test]
fn leaving_the_flight_volume_is_out_of_bounds() {
    let v = VehicleConfig::baseline();
    let s = scenario(
        "[initial]\non_pad = false\nposition_m = [0.0, 0.0, 100.0]\nvelocity_mps = [50.0, 0.0, 0.0]\n\
         [limits]\nmax_horizontal_distance_m = 60.0",
    );
    let mut sim = Simulation::new(&v, &s, 1);
    assert!(matches!(
        run_unpowered(&mut sim, 5000),
        Some(PhysicsEnd::Lost {
            loss: LossKind::OutOfBounds,
            ..
        })
    ));
}

#[test]
fn duration_limit_ends_the_run() {
    let v = VehicleConfig::baseline();
    let s = Scenario::parse("[scenario]\nname = \"t\"\nduration_s = 0.5\n").unwrap();
    let mut sim = Simulation::new(&v, &s, 1);
    assert_eq!(
        run_unpowered(&mut sim, 10_000),
        Some(PhysicsEnd::DurationReached)
    );
    assert_eq!(sim.tick(), 500);
}

fn engine_on(throttle: f64) -> ActuatorCommand {
    ActuatorCommand {
        engine_on: true,
        throttle,
        ..Default::default()
    }
}

#[test]
fn an_engine_lit_and_cut_on_the_pad_settles_on_the_pad() {
    // An abort before liftoff: thrust below the weight, then the engine off.
    let v = VehicleConfig::baseline();
    let mut sim = Simulation::new(&v, &scenario(""), 1);
    sim.command(engine_on(0.3));
    for _ in 0..500 {
        assert!(sim.step().is_none());
    }
    assert_eq!(sim.monitor().phase, GroundPhase::OnPad);
    let end = run_unpowered(&mut sim, 10_000);
    assert_eq!(end, Some(PhysicsEnd::SettledOnPad));
    assert!(sim.monitor().touchdown.is_none());
    assert!(sim.monitor().pad_contacts.is_empty());
    assert!(sim.monitor().stats.liftoff_met_s.is_none());
    // At rest with the engine off for the settle time (2 s), not the 20 s limit.
    assert!(sim.tick() < 5_000, "{}", sim.tick());
}

#[test]
fn a_hop_below_the_arm_height_is_a_judged_contact() {
    // An abort at liftoff: the feet leave the pad, the engine is cut a few
    // centimetres up and the vehicle comes back down. That contact is no
    // touchdown (the vehicle never flew) but it is judged.
    let v = VehicleConfig::baseline();
    let mut sim = Simulation::new(&v, &scenario(""), 1);
    sim.command(engine_on(1.0));
    let mut ticks = 0;
    while sim.monitor().phase != GroundPhase::Airborne {
        assert!(sim.step().is_none());
        ticks += 1;
        assert!(ticks < 5_000, "no liftoff");
    }
    assert!(sim.monitor().stats.liftoff_met_s.is_some());
    let end = run_unpowered(&mut sim, 10_000);
    assert_eq!(end, Some(PhysicsEnd::SettledOnPad));
    let m = sim.monitor();
    assert!(m.touchdown.is_none());
    assert!(m.stats.max_altitude_m < 0.15, "{}", m.stats.max_altitude_m);
    assert!(!m.pad_contacts.is_empty());
    let first = m.pad_contacts[0];
    assert!(first.ok());
    assert!(
        first.vertical_speed_mps > 0.05,
        "{}",
        first.vertical_speed_mps
    );
}
