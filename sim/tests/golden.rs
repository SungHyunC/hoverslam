//! Golden-seed regression: pins the exact result of seed 1 of the bundled
//! hover scenario across commits.
//!
//! `runs.rs` checks that two runs in one process are bit-identical; this test
//! checks that a recorded seed still means the same run after a change. A
//! change in RNG draw order, model equations or integration order changes the
//! hash. When a change is intended to move the trajectory, update the pinned
//! values in the same commit and say why in the commit message.
//!
//! The pins hold for one target and toolchain family (x86_64 Linux with
//! glibc, the CI reference): the transcendental functions (`ln`, `exp`,
//! `sin_cos`, `atan2`, ...) come from the platform math library, whose last
//! bit can differ between platforms. The hash is therefore only compared on
//! x86_64 Linux; the summary values are compared everywhere with tolerances.

use hs_sim::config::VehicleConfig;
use hs_sim::control::BuiltinController;
use hs_sim::lockstep::Pacing;
use hs_sim::runner::{run, summarize, EndReason, RunOptions};
use hs_sim::scenario::Scenario;

/// 64-bit FNV-1a.
fn fnv1a(bytes: &[u8]) -> u64 {
    bytes.iter().fold(0xCBF2_9CE4_8422_2325, |h, &b| {
        (h ^ u64::from(b)).wrapping_mul(0x0000_0100_0000_01B3)
    })
}

#[test]
fn hover_seed_1_matches_golden_run() {
    let v = VehicleConfig::baseline();
    let s = Scenario::hover();
    let mut c = BuiltinController::new(&v, &s.mission);
    let mut csv = Vec::new();
    let out = run(
        &v,
        &s,
        &mut c,
        RunOptions {
            seed: 1,
            pacing: Pacing::Afap,
            truth_log: Some(&mut csv),
            truth_udp: None,
            stop: None,
            sensor_log: None,
            render_log: None,
        },
    );
    let sum = summarize(&s, &out, 1, "standalone-builtin", Pacing::Afap, None, None);
    let hash = fnv1a(&csv);
    let td = sum.touchdown.expect("touchdown");
    eprintln!(
        "golden: final_tick {} hash {hash:#018X} td_vz {:?} td_pos {:?} prop {:?} hover_rms {:?}",
        sum.final_tick,
        td.vertical_speed_mps,
        td.position_error_m,
        sum.propellant_used_kg,
        sum.flight.hover_error_settled.rms_m
    );

    assert_eq!(out.end, EndReason::Landed);
    assert!(sum.pass.pass);
    assert_eq!(sum.final_tick, GOLDEN_FINAL_TICK);
    let close = |a: f64, b: f64| (a - b).abs() <= 1e-9 * b.abs().max(1.0);
    assert!(
        close(td.vertical_speed_mps, GOLDEN_TD_VZ),
        "{}",
        td.vertical_speed_mps
    );
    assert!(
        close(td.position_error_m, GOLDEN_TD_POS),
        "{}",
        td.position_error_m
    );
    assert!(
        close(sum.propellant_used_kg, GOLDEN_PROP_USED),
        "{}",
        sum.propellant_used_kg
    );
    assert!(
        close(sum.flight.hover_error_settled.rms_m, GOLDEN_HOVER_RMS),
        "{}",
        sum.flight.hover_error_settled.rms_m
    );
    if cfg!(all(target_os = "linux", target_arch = "x86_64")) {
        assert_eq!(hash, GOLDEN_CSV_FNV1A, "truth.csv hash {hash:#018X}");
    }
}

const GOLDEN_FINAL_TICK: u64 = 36_144;
const GOLDEN_CSV_FNV1A: u64 = 0x6E91_4BFE_7B5E_5D09;
const GOLDEN_TD_VZ: f64 = 0.601_346_602_581_086_9;
const GOLDEN_TD_POS: f64 = 0.004_947_180_304_759_89;
const GOLDEN_PROP_USED: f64 = 142.231_388_037_854_46;
const GOLDEN_HOVER_RMS: f64 = 0.044_170_377_159_917_174;

/// Seed 1 of `hover_dispersed.toml`: pins the dispersion draw (stream ids,
/// draw order, distributions) and the whole trajectory with turbulence and
/// every dispersion applied (`apply_to_vehicle`, the plant, engine and
/// sensor hooks, the IMU lever arm).
#[test]
fn hover_dispersed_seed_1_matches_golden_run() {
    let v = VehicleConfig::baseline();
    let s = Scenario::parse(include_str!("../scenarios/hover_dispersed.toml")).unwrap();
    let mut c = BuiltinController::new(&v, &s.mission);
    let mut csv = Vec::new();
    let out = run(
        &v,
        &s,
        &mut c,
        RunOptions {
            seed: 1,
            pacing: Pacing::Afap,
            truth_log: Some(&mut csv),
            truth_udp: None,
            stop: None,
            sensor_log: None,
            render_log: None,
        },
    );
    let sum = summarize(&s, &out, 1, "standalone-builtin", Pacing::Afap, None, None);
    let d = sum.dispersions.expect("dispersions on");
    let hash = fnv1a(&csv);
    eprintln!(
        "golden dispersed: final_tick {} hash {hash:#018X} draw {}",
        sum.final_tick,
        serde_json::to_string(&d).unwrap()
    );
    assert_eq!(out.end, EndReason::Landed);
    assert!(sum.pass.pass);
    let got = [
        d.dry_mass_kg,
        d.propellant_kg,
        d.com_offset_m[0],
        d.com_offset_m[1],
        d.com_offset_m[2],
        d.thrust_bias_fraction,
        d.thrust_misalignment_rad[0],
        d.thrust_misalignment_rad[1],
        d.throttle_time_constant_fraction,
        d.gnss_position_bias_m[0],
        d.gnss_position_bias_m[1],
        d.gnss_position_bias_m[2],
        d.altimeter_bias_m,
        d.chamber_pressure_bias_pa,
        d.gimbal_resolver_bias_rad[0],
        d.gimbal_resolver_bias_rad[1],
    ];
    for (i, (g, w)) in got.iter().zip(GOLDEN_DISPERSED_DRAW).enumerate() {
        assert!(
            (g - w).abs() <= 1e-12 * w.abs().max(1.0),
            "draw value {i}: {g:e} against {w:e}"
        );
    }
    assert_eq!(sum.final_tick, GOLDEN_DISPERSED_FINAL_TICK);
    if cfg!(all(target_os = "linux", target_arch = "x86_64")) {
        assert_eq!(
            hash, GOLDEN_DISPERSED_CSV_FNV1A,
            "truth.csv hash {hash:#018X}"
        );
    }
}

/// Seed-1 draw of `hover_dispersed.toml`, in the order of `got` above.
const GOLDEN_DISPERSED_DRAW: [f64; 16] = [
    2.9558224140032245,
    -1.421266152775827,
    0.0007337308922713162,
    -0.017028650939467205,
    -0.007824399252980526,
    -0.002569140662276218,
    -0.0006105521911513512,
    -0.001261624495988785,
    -0.19125638214451612,
    0.3123708051840997,
    -0.5277498274402733,
    0.52308162838725,
    0.003387485959683818,
    9360.022448178133,
    -0.00018463840608910127,
    -0.00018968096839067132,
];
const GOLDEN_DISPERSED_FINAL_TICK: u64 = 36_208;
const GOLDEN_DISPERSED_CSV_FNV1A: u64 = 0x49B9_159A_0EE5_8F55;
