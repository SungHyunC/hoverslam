//! Conformance with `interface/nav/reference_vector.json` (docs/nav.md
//! section 11.1): the Rust filter, run with the vector's `params` on its
//! `frames`, must agree with `expected` per section 8.3 at every frame, using
//! the vector's `tolerance`.

use std::path::PathBuf;

use hs_nav::compare::{Comparison, Tolerance, STATE_NAMES};
use hs_nav::{count, Frame, NavFilter, Params};
use hs_sensorlog::{NavRecord, COVARIANCE_ENTRIES, NAV_COUNTS};
use serde::Deserialize;

#[derive(Debug, Deserialize)]
struct Vector {
    format: String,
    version: u32,
    tolerance: Tolerance,
    params: Params,
    frames: Vec<Frame>,
    expected: Vec<Expected>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct Expected {
    tick: u64,
    met_us: u64,
    nav_status: u8,
    fused_met_us: u64,
    state: [f64; 16],
    counts: [u32; NAV_COUNTS],
    covariance: Vec<f64>,
}

impl Expected {
    fn record(&self) -> NavRecord {
        let mut r = NavRecord {
            tick: self.tick,
            met_us: self.met_us,
            nav_status: self.nav_status,
            fused_met_us: self.fused_met_us,
            state: self.state,
            counts: self.counts,
            ..NavRecord::default()
        };
        assert_eq!(
            self.covariance.len(),
            COVARIANCE_ENTRIES,
            "tick {}",
            self.tick
        );
        r.covariance.copy_from_slice(&self.covariance);
        r
    }
}

fn vector() -> Vector {
    let path =
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../interface/nav/reference_vector.json");
    let text = std::fs::read_to_string(&path)
        .unwrap_or_else(|e| panic!("reading {}: {e}", path.display()));
    serde_json::from_str(&text).expect("the reference vector parses")
}

#[test]
fn rust_filter_agrees_with_the_reference_vector_at_every_frame() {
    let v = vector();
    assert_eq!(
        (v.format.as_str(), v.version),
        ("hoverslam-nav-reference", 1)
    );
    assert_eq!(v.frames.len(), v.expected.len());
    assert_eq!(v.tolerance, Tolerance::default(), "section 8.3 tolerances");
    let mut nav = NavFilter::new(v.params.clone()).expect("the vector's params are valid");
    let mut cmp = Comparison::new(v.tolerance);
    for (frame, expected) in v.frames.iter().zip(&v.expected) {
        let got = nav.step(frame);
        cmp.add(&expected.record(), got);
    }
    let (state, q) = cmp.worst_state();
    println!(
        "reference vector: {} frames, largest normalized differences: state {:.3e} ({} at tick {}), \
         quaternion {:.3e}, covariance {:.3e} (P{:?} at tick {})",
        cmp.frames,
        state.normalized,
        STATE_NAMES[state.element.0],
        state.tick,
        q.normalized,
        cmp.covariance.normalized,
        cmp.covariance.element,
        cmp.covariance.tick,
    );
    if let Some(d) = cmp.first {
        panic!(
            "{} of {} frames differ; first difference at {d}",
            cmp.differing_frames, cmp.frames
        );
    }
    assert_eq!(cmp.frames, 679);
}

#[test]
fn the_vector_exercises_what_section_11_1_lists() {
    // The filter's own view of the run, so a regression shows here with a
    // readable message before the record-by-record comparison above.
    let v = vector();
    let mut nav = NavFilter::new(v.params).unwrap();
    let mut statuses = [false; 5];
    for frame in &v.frames {
        let r = nav.step(frame);
        statuses[usize::from(r.nav_status)] = true;
    }
    assert_eq!(statuses, [true; 5], "every NavStatus occurs");
    let counts = nav.counts();
    assert_eq!(counts, &v.expected.last().unwrap().counts);
    assert_eq!(counts[count::NAV_RESETS], 2);
    assert!(counts[count::ZUPT_REJECTED] > 0);
    assert_eq!(counts[count::GNSS_LATE], 4);
    assert_eq!(counts[count::ALTIMETER_LATE], 2);
}
