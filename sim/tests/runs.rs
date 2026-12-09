//! Whole runs: the standalone hover scenario, scripted profiles and determinism.

use hs_msgs::{ActuatorCommand, FlightMode, SensorFrame};
use hs_sim::config::VehicleConfig;
use hs_sim::control::{BuiltinController, CycleError, FlightComputer, ScriptedProfile};
use hs_sim::lockstep::Pacing;
use hs_sim::monitor::LossKind;
use hs_sim::runner::{run, summarize, EndReason, RunOptions, RunOutcome, TRUTH_CSV_HEADER};
use hs_sim::scenario::Scenario;
use hs_sim::sim::Truth;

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
            sensor_log: None,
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

/// Review repro: a hop after a soft first touchdown that comes down hard must
/// fail the run, not score PASS on the first (soft) touchdown.
#[test]
fn hard_second_touchdown_after_a_hop_fails_the_run() {
    let s = Scenario::parse(
        r#"
[scenario]
name = "hop"
duration_s = 10.0
[initial]
on_pad = false
position_m = [0.0, 0.0, 3.05]
[sensors]
noise_scale = 0.0
[standalone]
controller = "script"
[[standalone.script]]
t_s = 1.0
engine_on = true
throttle = 1.0
[[standalone.script]]
t_s = 1.6
engine_on = false
"#,
    )
    .unwrap();
    let mut p = ScriptedProfile::new(&s.standalone.script);
    let (out, _) = run_to_csv(&s, &mut p, 1);
    match &out.end {
        EndReason::VehicleLost { loss, detail } => {
            assert_eq!(*loss, LossKind::HardTouchdown, "{detail}");
        }
        other => panic!("expected a hard touchdown, got {other:?}"),
    }
    let mon = out.sim.monitor();
    assert_eq!(
        mon.touchdown_count, 2,
        "first contact, then the hop's landing"
    );
    let td = mon.touchdown.unwrap();
    // The 5 cm drop lands at about 1 m/s; the hop comes down at about 3.4 m/s.
    assert!(td.vertical_speed_mps > 3.0, "{td:?}");
    assert!(!td.vertical_ok);
    // The first touchdown and the worst of both are kept as well.
    let first = mon.first_touchdown.unwrap();
    assert!(first.tick < td.tick);
    assert!(first.vertical_speed_mps < 1.5, "{first:?}");
    let worst = mon.worst_touchdown.unwrap();
    assert_eq!(
        worst.vertical_speed_mps,
        first.vertical_speed_mps.max(td.vertical_speed_mps)
    );
    assert_eq!(
        worst.lateral_speed_mps,
        first.lateral_speed_mps.max(td.lateral_speed_mps)
    );
    assert_eq!(worst.tilt_rad, first.tilt_rad.max(td.tilt_rad));
    let sum = summarize(&s, &out, 1, "standalone-script", Pacing::Afap, None, None);
    assert_eq!(sum.exit_code, 6);
    assert_eq!(sum.touchdown_count, 2);
    assert_eq!(sum.first_touchdown, Some(first));
    assert_eq!(sum.worst_touchdown, Some(worst));
    assert_eq!(
        sum.landing.vertical_speed_mps,
        Some(worst.vertical_speed_mps)
    );
    assert!(!sum.pass.touchdown_ok);
    assert!(!sum.pass.pass);
}

/// Built-in controller whose reported mode is rewritten, to imitate a flight
/// software that skips or shortens HOVER while flying the same trajectory.
struct ModeRewrite<F: FnMut(f64, FlightMode) -> FlightMode> {
    inner: BuiltinController,
    rewrite: F,
}

impl<F: FnMut(f64, FlightMode) -> FlightMode> FlightComputer for ModeRewrite<F> {
    fn cycle(&mut self, frame: &SensorFrame, truth: &Truth) -> Result<ActuatorCommand, CycleError> {
        let mut cmd = self.inner.cycle(frame, truth)?;
        cmd.mode = (self.rewrite)(truth.met_s(), cmd.mode);
        Ok(cmd)
    }
}

fn hover_with_rewrite(
    rewrite: impl FnMut(f64, FlightMode) -> FlightMode,
) -> hs_sim::runner::Summary {
    let s = Scenario::hover();
    let inner = BuiltinController::new(&VehicleConfig::baseline(), &s.mission);
    let mut fc = ModeRewrite { inner, rewrite };
    let (out, _) = run_to_csv(&s, &mut fc, 1);
    assert_eq!(out.end, EndReason::Landed);
    summarize(&s, &out, 1, "test", Pacing::Afap, None, None)
}

#[test]
fn skipping_hover_fails_the_hover_scenario() {
    let sum = hover_with_rewrite(|_, m| {
        if m == FlightMode::Hover {
            FlightMode::Ascent
        } else {
            m
        }
    });
    assert_eq!(sum.flight.hover_error_all.samples, 0);
    assert_eq!(sum.hover_time_s, 0.0);
    assert!(sum.pass.touchdown_ok, "the landing itself is fine");
    assert!(!sum.pass.hover_ok);
    assert!(!sum.pass.pass);
}

#[test]
fn short_hover_fails_the_hover_scenario() {
    // Report HOVER for only the first 5 s of the 10 s hold.
    let mut start = None;
    let sum = hover_with_rewrite(move |met, m| {
        if m != FlightMode::Hover {
            return m;
        }
        let t0 = *start.get_or_insert(met);
        if met - t0 < 5.0 {
            m
        } else {
            FlightMode::Descent
        }
    });
    assert!(
        (sum.hover_time_s - 5.0).abs() < 0.02,
        "{}",
        sum.hover_time_s
    );
    assert!(!sum.pass.hover_ok);
    assert!(!sum.pass.pass);
}

#[test]
fn full_hover_passes_and_covers_the_commanded_duration() {
    let sum = hover_with_rewrite(|_, m| m);
    assert!(
        (sum.hover_time_s - 10.0).abs() < 0.02,
        "{}",
        sum.hover_time_s
    );
    assert_eq!(sum.touchdown_count, 1);
    assert!(sum.pass.hover_ok && sum.pass.pass);
}
