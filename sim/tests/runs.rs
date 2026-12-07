//! Whole runs: the standalone hover scenario, scripted profiles and determinism.

use hs_sim::config::VehicleConfig;
use hs_sim::control::{BuiltinController, FlightComputer, ScriptedProfile};
use hs_sim::lockstep::Pacing;
use hs_sim::runner::{run, summarize, EndReason, RunOptions, RunOutcome, TRUTH_CSV_HEADER};
use hs_sim::scenario::Scenario;

fn run_to_csv(
    scenario: &Scenario,
    fc: &mut dyn FlightComputer,
    seed: u64,
) -> (RunOutcome, Vec<u8>) {
    let v = VehicleConfig::baseline();
    let mut csv = Vec::new();
    let out = run(
        &v,
        scenario,
        fc,
        RunOptions {
            seed,
            pacing: Pacing::Afap,
            truth_log: Some(&mut csv),
            truth_udp: None,
            stop: None,
        },
    );
    (out, csv)
}

fn hover(seed: u64) -> (RunOutcome, Vec<u8>) {
    let s = Scenario::hover();
    let mut c = BuiltinController::new(&VehicleConfig::baseline(), &s.mission);
    run_to_csv(&s, &mut c, seed)
}

#[test]
fn standalone_hover_scenario_passes() {
    let s = Scenario::hover();
    let (out, csv) = hover(1);
    assert_eq!(out.end, EndReason::Landed, "{:?}", out.end);
    let sum = summarize(&s, &out, 1, "standalone-builtin", Pacing::Afap, None, None);
    assert!(sum.pass.pass, "{sum:#?}");
    assert_eq!(sum.exit_code, 0);
    assert!(
        (sum.flight.max_altitude_m - 20.0).abs() < 0.5,
        "{}",
        sum.flight.max_altitude_m
    );
    assert!(sum.flight.hover_error_settled.samples >= 7900);
    assert!(sum.flight.hover_error_settled.max_abs_m < 0.5);
    let td = sum.touchdown.unwrap();
    assert!(td.vertical_speed_mps > 0.2 && td.vertical_speed_mps < 1.0);
    assert!(td.position_error_m < 0.5);
    // 10 s of hover plus climb and descent: a few hundred kg is far too much.
    assert!(sum.propellant_used_kg > 80.0 && sum.propellant_used_kg < 250.0);
    // 100 Hz CSV, one row per 10 ticks plus the header.
    let text = String::from_utf8(csv).unwrap();
    let mut lines = text.lines();
    assert_eq!(lines.next(), Some(TRUTH_CSV_HEADER));
    let rows = lines.count() as u64;
    assert_eq!(rows, out.sim.tick() / 10 + 1);
}

#[test]
fn same_seed_gives_bit_identical_truth_log() {
    let (a_out, a) = hover(42);
    let (b_out, b) = hover(42);
    assert_eq!(a_out.sim.tick(), b_out.sim.tick());
    assert!(a == b, "truth logs differ for the same seed");
    let (_, c) = hover(43);
    assert!(a != c, "different seeds gave the same log");
}

#[test]
fn scripted_profile_flies_open_loop() {
    let s = Scenario::parse(
        r#"
[scenario]
name = "script"
duration_s = 6.0
[standalone]
controller = "script"
[[standalone.script]]
t_s = 0.5
engine_on = true
throttle = 0.8
[[standalone.script]]
t_s = 3.0
engine_on = false
"#,
    )
    .unwrap();
    let mut p = ScriptedProfile::new(&s.standalone.script);
    let (out, _) = run_to_csv(&s, &mut p, 1);
    let st = &out.sim.monitor().stats;
    // Ignition at 0.5 s + 0.2 s delay, burn to 3 s at T/W ~ 1.36: it lifts off and climbs.
    assert!(st.liftoff_met_s.is_some());
    assert!(st.max_altitude_m > 2.0, "{}", st.max_altitude_m);
    // Engine off at 3 s: it falls back and crashes.
    assert!(
        matches!(out.end, EndReason::VehicleLost { .. }),
        "{:?}",
        out.end
    );
    assert_eq!(out.end.exit_code(), 6);
}

#[test]
fn many_seeds_land_safely() {
    // A small Monte Carlo over the seeded wind and sensor noise.
    for seed in 100..108 {
        let (out, _) = hover(seed);
        assert_eq!(out.end, EndReason::Landed, "seed {seed}: {:?}", out.end);
    }
}
