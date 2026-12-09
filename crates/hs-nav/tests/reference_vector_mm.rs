//! Conformance of the Rust measurement management (docs/nav.md section 12)
//! with the Python reference `tools/nav/mm_ref.py`:
//!
//! * FDIR-2: `interface/nav/reference_vector_mm.json` replayed through
//!   [`ManagedNavFilter`] with each case's `params` and `management` gives
//!   every management record (health, isolation, statistics, counts,
//!   calibration, monitor flags, events and the fused frame) identical, and
//!   every stored filter record within section 8.3 (section 12.9);
//! * FDIR-1: with management off, the managed filter is the stage-2 filter
//!   bit for bit: `reference_vector.json` through the per-unit wire layout
//!   gives exactly the plain filter's records.

#[path = "common/mm_vector.rs"]
mod mm_vector;

use hs_nav::compare::STATE_NAMES;
use hs_nav::{Frame, ManagedNavFilter, MgmtParams, NavFilter, Params, UnitsFrame};
use serde::Deserialize;

#[test]
fn rust_management_agrees_with_the_reference_vector() {
    let cases = mm_vector::cases();
    assert_eq!(
        cases.iter().map(|c| c.name.as_str()).collect::<Vec<_>>(),
        ["main", "latency", "tilt", "slow_ramp", "duplex"]
    );
    for case in &cases {
        let r = mm_vector::replay(case);
        let (state, q) = r.comparison.worst_state();
        println!(
            "{}: {} frames, {} management records identical: {}, {} events identical: {}, \
             {} filter records, largest normalized differences: state {:.3e} ({}), quaternion {:.3e}, \
             covariance {:.3e}",
            case.name,
            case.frames.len(),
            case.management.len(),
            r.first_management_difference.is_none(),
            case.events.len(),
            r.events_agree(case),
            r.nav_frames,
            state.normalized,
            STATE_NAMES[state.element.0],
            q.normalized,
            r.comparison.covariance.normalized,
        );
        if let Some((k, got, want)) = &r.first_management_difference {
            panic!(
                "{}: the management record of frame {k} differs:\n  rust:      {got}\n  reference: {want}",
                case.name
            );
        }
        assert!(
            r.events_agree(case),
            "{}: events differ:\n  rust:      {:?}\n  reference: {:?}",
            case.name,
            r.events,
            case.events
        );
        if let Some(d) = r.comparison.first {
            panic!(
                "{}: {} of {} filter records differ; first difference at {d}",
                case.name, r.comparison.differing_frames, r.comparison.frames
            );
        }
        assert_eq!(r.nav_frames, case.nav.len(), "{}", case.name);
        assert!(r.agrees(case));
    }
}

#[test]
fn the_vector_takes_the_branches_section_12_9_lists() {
    // The events of each case (test_mm_ref.py checks the same).
    let cases = mm_vector::cases();
    let isolations = |name: &str| -> Vec<u32> {
        let c = cases.iter().find(|c| c.name == name).unwrap();
        let mut v: Vec<u32> = c
            .events
            .iter()
            .filter(|e| e.1 == "SENSOR_ISOLATED")
            .map(|e| e.2 as u32)
            .collect();
        v.sort_unstable();
        v
    };
    assert_eq!(isolations("main"), [111, 122, 130, 232, 321, 331]);
    assert_eq!(isolations("latency"), [421]);
    assert_eq!(isolations("tilt"), [212]);
    assert_eq!(isolations("slow_ramp"), [122]);
}

// ---------------------------------------------------------------------------
// FDIR-1: management off is the stage-2 filter bit for bit
// ---------------------------------------------------------------------------

#[derive(Deserialize)]
struct StageTwoVector {
    params: Params,
    frames: Vec<Frame>,
}

/// The repository's management keys, `enabled` as given.
fn repository_management(enabled: bool) -> MgmtParams {
    let nav = hs_navcfg::NavConfig::baseline();
    // The vehicle values only matter with management on.
    let units = [[0.0; 3]; 3];
    let v = hs_nav::VehicleUnitValues {
        imu_mount_body_m: units,
        imu_misalignment_rad: units,
        gyro_range_radps: 1.0,
        accel_range_mps2: 1.0,
        accel_noise_density_mps2_rthz: 1.0,
        gyro_noise_density_radps_rthz: 1.0,
        accel_bias_instability_mps2: 1.0,
        gyro_bias_instability_radps: 1.0,
        gnss_antenna_body_m: units,
        gnss_position_range_m: 1.0,
        gnss_velocity_range_mps: 1.0,
        gnss_position_sigma_m: [1.0; 3],
        gnss_position_bias_sigma_m: [1.0; 3],
        gnss_velocity_sigma_mps: 1.0,
        altimeter_mount_body_m: units,
        altimeter_max_range_m: 1.0,
        altimeter_sigma_m: 1.0,
        altimeter_bias_sigma_m: 1.0,
    };
    let mut m = MgmtParams::from_config(&v, &nav);
    m.enabled = enabled;
    m
}

#[test]
fn management_off_is_the_stage_two_filter_bit_for_bit() {
    let path = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../interface/nav/reference_vector.json");
    let v: StageTwoVector =
        serde_json::from_str(&std::fs::read_to_string(path).unwrap()).expect("the vector parses");
    let off = repository_management(false);
    assert!(!off.enabled, "the repository ships management off");
    for mgmt in [Some(off), None] {
        let mut managed = ManagedNavFilter::new(v.params.clone(), mgmt).unwrap();
        assert!(!managed.managed());
        let mut plain = NavFilter::new(v.params.clone()).unwrap();
        for f in &v.frames {
            // The wire layout of protocol 4: unit A carries the frame, B and
            // C something else entirely, which management off never reads.
            let mut wire = UnitsFrame::from_packet(
                &hs_msgs::PacketMeta {
                    tick: f.tick,
                    met_us: f.met_us,
                    ..Default::default()
                },
                &f.to_packet(),
            );
            for u in 1..3 {
                for i in 0..3 {
                    wire.imu_specific_force_mps2[3 * u + i] = 1e300;
                    wire.gnss_position_m[3 * u + i] = f64::NAN;
                }
                wire.altimeter_range_m[u] = -5.0;
                wire.gnss_fix_count[u] = 7;
            }
            assert_eq!(wire.unit(0), *f);
            let (got, mr) = managed.step(&wire);
            assert!(mr.is_none());
            let want = plain.step(f);
            assert_eq!(got.encode(), want.encode(), "tick {}", f.tick);
        }
    }
}
