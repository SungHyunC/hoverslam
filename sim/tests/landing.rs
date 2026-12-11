//! Stage-2 precision landing: the target pad from the site file, the
//! built-in divert to it and the landing score in the summary.

use hs_msgs::FlightMode;
use hs_sim::config::VehicleConfig;
use hs_sim::control::BuiltinController;
use hs_sim::lockstep::Pacing;
use hs_sim::runner::{run, summarize, EndReason, RunOptions, Summary};
use hs_sim::scenario::{LandingLimits, Scenario};
use hs_site::SiteConfig;

fn precision() -> Scenario {
    Scenario::parse(include_str!("../scenarios/precision_landing.toml")).unwrap()
}

/// Flies `s` standalone with the built-in controller and summarizes it.
fn fly(s: &Scenario, seed: u64) -> (Summary, Vec<u8>) {
    let v = VehicleConfig::baseline();
    let mut c = BuiltinController::new(&v, &s.mission);
    let mut csv = Vec::new();
    let out = run(
        &v,
        s,
        &mut c,
        RunOptions {
            seed,
            pacing: Pacing::Afap,
            truth_log: Some(&mut csv),
            truth_udp: None,
            stop: None,
            sensor_log: None,
            render_log: None,
        },
    );
    let sum = summarize(
        s,
        &out,
        seed,
        "standalone-builtin",
        Pacing::Afap,
        None,
        None,
    );
    (sum, csv)
}

#[test]
fn the_target_pad_comes_from_the_site_file() {
    let s = precision();
    assert_eq!(s.mission.target_pad_id, 2);
    assert!(s.mission.has_land_at());
    let pad = s.target_pad();
    assert_eq!(pad.name, "TP-1");
    assert_eq!(s.mission.target_pad_position_m, pad.position_m);
    assert_eq!(pad.position_m, [40.0, 30.0, 0.0]);
    assert!(s.pass.landing.is_some());

    // Binding another site file moves the target with it.
    let mut site = SiteConfig::baseline();
    site.pads[1].position_m = [-10.0, 5.0, 0.0];
    let moved = precision().with_site(site).unwrap();
    assert_eq!(moved.mission.target_pad_position_m, [-10.0, 5.0, 0.0]);

    // Without a target pad the mission lands where it launched.
    let hover = Scenario::hover();
    assert_eq!(hover.mission.target_pad_id, 0);
    assert!(!hover.mission.has_land_at());
    assert_eq!(hover.target_pad().name, "LP-1");
    assert_eq!(hover.mission.target_pad_position_m, [0.0; 3]);
}

#[test]
fn bad_target_pads_and_landing_limits_are_rejected() {
    let base = include_str!("../scenarios/precision_landing.toml");
    for (from, to) in [
        ("target_pad_id = 2", "target_pad_id = 9"),
        ("target_pad_id = 2", "target_pad_id = 0"),
        ("land_at_met_s = 14.0", "land_at_met_s = 1.5"),
        ("divert_speed_mps = 4.0", "divert_speed_mps = 0.0"),
        (
            "terminal_gate_radius_m = 0.3",
            "terminal_gate_radius_m = -1.0",
        ),
        ("max_miss_distance_m = 1.0", "max_miss_distance_m = 0.0"),
        (
            "min_propellant_remaining_kg = 20.0",
            "min_propellant_remaining_kg = -1.0",
        ),
        ("min_propellant_remaining_kg = 20.0", "max_tilt_rad = -0.1"),
    ] {
        assert!(base.contains(from), "{from}");
        let text = base.replace(from, to);
        assert!(Scenario::parse(&text).is_err(), "{to} accepted");
    }
    // Another pad without a LAND_AT: nothing would take the vehicle there.
    let err =
        Scenario::parse(&base.replace("land_at_met_s = 14.0", "land_at_met_s = -1.0")).unwrap_err();
    let msg = format!("{err:#}");
    assert!(
        msg.contains("target_pad_id = 2 needs mission.land_at_met_s"),
        "{msg}"
    );
    // A non-positive position limit.
    let mut bad = precision();
    bad.pass.max_landing_position_error_m = Some(0.0);
    assert!(bad.validate().is_err());
    // Unset, the position limit is the target pad's landing-zone radius.
    assert_eq!(precision().landing_position_limit_m(), 3.0);
    assert_eq!(Scenario::hover().landing_position_limit_m(), 2.0);
    // A pad that exists in the scenario's site but not in the run's.
    let mut site = SiteConfig::baseline();
    site.pads.truncate(1);
    assert!(precision().with_site(site).is_err());
}

#[test]
fn builtin_divert_lands_on_the_target_pad() {
    let s = precision();
    for seed in 1..=3 {
        let (sum, csv) = fly(&s, seed);
        assert_eq!(sum.end, EndReason::Landed, "seed {seed}");
        let l = &sum.landing;
        assert!(l.scored && l.ok, "seed {seed}: {l:#?}");
        assert!(
            sum.pass.precision_landing_ok && sum.pass.pass,
            "seed {seed}"
        );
        assert_eq!((l.target_pad_id, l.target_pad_name.as_str()), (2, "TP-1"));
        let miss = l.miss_distance_m.unwrap();
        assert!(miss < 0.3, "seed {seed}: miss {miss} m");
        assert!(l.in_landing_zone);
        // The miss distance is measured from the TP-1 center.
        let [x, y] = l.touchdown_position_m.unwrap();
        assert!(((x - 40.0).hypot(y - 30.0) - miss).abs() < 1e-12);
        assert_eq!(Some(miss), sum.touchdown.map(|t| t.position_error_m));
        assert!(l.propellant_remaining_kg >= l.limits.min_propellant_remaining_kg);
        // Limits not given in [pass.landing] are the vehicle's [landing] ones.
        let v = VehicleConfig::baseline();
        assert_eq!(l.limits.max_miss_distance_m, 1.0);
        assert_eq!(
            l.limits.max_vertical_speed_mps,
            v.landing.max_touchdown_speed_mps
        );
        assert_eq!(l.limits.max_tilt_rad, v.landing.max_touchdown_tilt_rad);

        // The modes go through DIVERT and TERMINAL_DESCENT, and the hover
        // ends at LAND_AT, not after hover_duration_s.
        let text = String::from_utf8(csv).unwrap();
        let mode_of = |line: &str| line.rsplit(',').next().unwrap().to_owned();
        let modes: Vec<String> = text.lines().skip(1).map(mode_of).collect();
        let first = |m: FlightMode| {
            let name = (m as u8).to_string();
            modes.iter().position(|x| *x == name)
        };
        let divert = first(FlightMode::Divert).expect("DIVERT");
        let terminal = first(FlightMode::TerminalDescent).expect("TERMINAL_DESCENT");
        assert!(first(FlightMode::Descent).is_none(), "no plain DESCENT");
        assert!(divert < terminal);
        let rate = f64::from(s.output.truth_log_hz);
        let t_divert = divert as f64 / rate;
        assert!(
            (t_divert - s.mission.land_at_met_s).abs() <= 0.02,
            "DIVERT at {t_divert} s"
        );
    }
}

#[test]
fn the_score_enters_the_verdict_only_with_pass_landing() {
    // A tighter miss limit than the built-in controller achieves fails the
    // run while every stage-1 flag still passes.
    let mut tight = precision();
    tight.pass.landing = Some(LandingLimits {
        max_miss_distance_m: 1e-6,
        ..LandingLimits::default()
    });
    let (sum, _) = fly(&tight, 1);
    assert!(sum.pass.touchdown_ok && sum.pass.landing_position_ok && sum.pass.hover_ok);
    assert!(!sum.landing.miss_ok && !sum.landing.ok);
    assert!(!sum.pass.precision_landing_ok && !sum.pass.pass);

    // Without [pass.landing] the score is still computed against the pad
    // the mission lands on (the launch pad for the hover), but does not
    // change the verdict.
    let hover = Scenario::hover();
    assert!(hover.pass.landing.is_none());
    let (sum, _) = fly(&hover, 1);
    let l = &sum.landing;
    assert!(!l.scored && sum.pass.precision_landing_ok && sum.pass.pass);
    assert_eq!((l.target_pad_id, l.target_pad_name.as_str()), (1, "LP-1"));
    let td = sum.touchdown.unwrap();
    assert_eq!(l.miss_distance_m, Some(td.position_error_m));
    assert_eq!(
        td.position_error_m,
        td.position_m[0].hypot(td.position_m[1])
    );
    let json = serde_json::to_value(&sum).unwrap();
    assert!(json["landing"]["miss_distance_m"].is_f64());
    assert_eq!(json["pass"]["precision_landing_ok"], true);
}

/// A LAND_AT that never takes effect (it comes after the hover has ended,
/// so the built-in controller lands back on LP-1, as fsw does when it nacks
/// LAND_AT): the run fails clearly against TP-1.
#[test]
fn landing_on_the_wrong_pad_fails_the_score_and_the_position_check() {
    let mut s = precision();
    s.mission.hover_duration_s = 5.0;
    s.mission.land_at_met_s = 100.0;
    s.validate().unwrap();
    let (sum, _) = fly(&s, 1);
    assert_eq!(sum.end, EndReason::Landed);
    let l = &sum.landing;
    assert_eq!(l.target_pad_name, "TP-1");
    let miss = l.miss_distance_m.unwrap();
    assert!((miss - 50.0).abs() < 1.0, "miss {miss} m");
    assert!(!l.in_landing_zone && !l.miss_ok && !l.ok);
    // The touchdown itself is fine: only the pad is wrong.
    assert!(sum.pass.vehicle_intact && sum.pass.touchdown_ok);
    assert!(!sum.pass.landing_position_ok);
    assert!(!sum.pass.precision_landing_ok);
    assert!(!sum.pass.pass);
}
