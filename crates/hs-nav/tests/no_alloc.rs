//! `NavFilter::step` never allocates: the filter runs in flight software
//! alongside the C++ implementation's no-heap rule, and replay throughput
//! depends on it. The global allocator of this test binary counts every
//! allocation made inside `assert_no_alloc`.

use assert_no_alloc::{assert_no_alloc, reset_violation_count, violation_count, AllocDisabler};
use hs_nav::{Frame, NavFilter, Params};
use serde::Deserialize;

#[global_allocator]
static ALLOCATOR: AllocDisabler = AllocDisabler;

#[derive(Deserialize)]
struct Vector {
    params: Params,
    frames: Vec<Frame>,
}

// assert_no_alloc counts only when debug assertions are on (`cargo test`, as in
// CI): a release run would pass without checking anything.
#[test]
#[cfg_attr(
    not(debug_assertions),
    ignore = "assert_no_alloc is inactive in release"
)]
fn step_does_not_allocate() {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../interface/nav/reference_vector.json"
    );
    let v: Vector = serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap();
    // The vector exercises every path, ignored frames and GNSS resets included.
    let mut nav = NavFilter::new(v.params).unwrap();
    // The check is active in this build: an allocation (and its free) is counted.
    reset_violation_count();
    assert_no_alloc(|| drop(std::hint::black_box(vec![0u8; 16])));
    assert!(violation_count() > 0, "the allocation counter works");
    reset_violation_count();
    for frame in &v.frames {
        assert_no_alloc(|| {
            nav.step(frame);
        });
    }
    assert_eq!(violation_count(), 0, "allocations inside NavFilter::step");
}
