//! Unit tests of measurement management (docs/nav.md section 12): one or
//! more per branch, and the mutants of the section 12.9 reviews, each of
//! which the reference vector must catch.

use super::mutant::{self, Mutant};
use super::*;

#[path = "../../tests/common/mm_vector.rs"]
mod mm_vector;

fn ev() -> Events {
    Events::default()
}

fn isolations(e: &Events) -> Vec<u32> {
    e.as_slice()
        .iter()
        .filter_map(|e| match e {
            Event::SensorIsolated(v) => Some(*v),
            _ => None,
        })
        .collect()
}

/// An IMU-like kind with one compared component and no tie-break.
fn imu_kind(window: u32, isolate: u32) -> KindManager<1, 1> {
    KindManager::new(kind::IMU, [1.0], window, isolate, 3, None)
}

fn no_tie() -> impl FnMut() -> Evaluation<1> {
    || None
}

fn vals(v: [Option<f64>; 3]) -> [Option<[f64; 1]>; 3] {
    v.map(|x| x.map(|x| [x]))
}

// ---------------------------------------------------------------------------
// Arithmetic
// ---------------------------------------------------------------------------

#[test]
fn median_mean_and_signed_zeros() {
    for (a, b, c) in [
        (1.0, 2.0, 3.0),
        (3.0, 1.0, 2.0),
        (2.0, 3.0, 1.0),
        (1.0, 1.0, 5.0),
    ] {
        let mut s = [a, b, c];
        s.sort_by(f64::total_cmp);
        assert_eq!(median3(a, b, c), s[1]);
    }
    // The reference's min and max keep the first operand on a tie: the
    // median of (-0, 0, 1) is -0, of (0, -0, 1) it is 0.
    assert!(median3(-0.0, 0.0, 1.0).is_sign_negative());
    assert!(median3(0.0, -0.0, 1.0).is_sign_positive());
    assert_eq!(fuse(&[[1.0, 4.0], [3.0, 0.0]]), [2.0, 2.0]);
    assert_eq!(fuse(&[[1.0, 9.0], [5.0, 0.0], [3.0, 4.0]]), [3.0, 4.0]);
    assert_eq!(fuse(&[[7.0]]), [7.0]);
    assert_eq!(py_max(0.0, f64::NAN), 0.0);
    assert!(py_max(f64::NAN, 1.0).is_nan());
}

#[test]
fn window_sums_oldest_first_and_drops_the_oldest() {
    let mut w: Window<1> = Window::new(3);
    // (1 + 1e17) - 1e17 = 0 oldest first; newest first it would be 1.
    for x in [1.0, 1e17, -1e17] {
        w.push([x]);
    }
    assert_eq!(w.mean(), [0.0]);
    mutant::set(Mutant::NewestFirstSum);
    assert_eq!(w.mean(), [1.0 / 3.0]);
    mutant::set(Mutant::None);
    w.push([3.0]); // drops the 1
    assert_eq!(w.len(), 3);
    assert_eq!(*w.get(0), [1e17]);
    assert_eq!(*w.newest(), [3.0]);
    w.clear();
    assert_eq!(w.len(), 0);
}

// ---------------------------------------------------------------------------
// Section 12.2: validity and isolation
// ---------------------------------------------------------------------------

#[test]
fn ranges_carry_the_six_sigma_margin() {
    let mut m = mm_vector::cases().remove(0).mgmt;
    m.enabled = true;
    let lim = RangeLimits::new(&m);
    // The repository's altimeter: max 100 m, sigma 0.02 + bias 0.02.
    assert!((lim.altimeter_high - 100.24).abs() < 1e-12);
    assert!((lim.altimeter_low + 0.24).abs() < 1e-12);
    assert!(within(
        &[m.accel_range_mps2 + 0.05, 0.0, 0.0],
        &[lim.accel; 3]
    ));
    assert!(!within(&[1e300, 0.0, 0.0], &[lim.accel; 3]));
    assert!(!within(&[f64::NAN], &[1.0]));
    assert!(!within(&[f64::INFINITY], &[f64::INFINITY]));
}

#[test]
fn implausible_samples_isolate_after_the_run_and_a_plausible_one_resets_it() {
    let mut k = imu_kind(2, 2);
    let mut e = ev();
    assert!(!k.judge(1, false, &mut e));
    assert!(!k.judge(1, false, &mut e));
    assert_eq!(k.health[1], health::IMPLAUSIBLE);
    assert!(k.judge(1, true, &mut e)); // resets the run
    assert_eq!(k.health[1], health::OK);
    for _ in 0..2 {
        k.judge(1, false, &mut e);
    }
    assert!(!k.isolated[1]);
    k.judge(1, false, &mut e);
    assert!(k.isolated[1]);
    assert_eq!(k.reason[1], reason::IMPLAUSIBLE);
    assert_eq!(k.health[1], health::ISOLATED);
    assert_eq!(isolations(&e), [2 * 100 + 10 + 1]);
}

// ---------------------------------------------------------------------------
// Section 12.4: comparison, isolation and fusion
// ---------------------------------------------------------------------------

#[test]
fn two_of_three_isolates_only_the_odd_one() {
    let mut k = imu_kind(2, 2);
    let mut e = ev();
    let v = vals([Some(0.0), Some(0.1), Some(5.0)]);
    // Epoch 1 fills the window, epochs 2 and 3 find unit 2 the odd one out.
    for _ in 0..2 {
        assert_eq!(k.compare_and_fuse(&v, &mut e, &mut no_tie()), Some([0.1]));
    }
    assert_eq!(k.health[2], health::SUSPECT);
    assert_eq!(k.isolated, [false; 3]);
    assert_eq!(k.compare_and_fuse(&v, &mut e, &mut no_tie()), Some([0.05]));
    assert_eq!(k.isolated, [false, false, true]);
    assert_eq!(k.statistic[2], 0.0);
    assert_eq!(k.windows[1].len() + k.windows[2].len(), 0);
    assert_eq!(k.windows[0].len(), 2);
    assert_eq!(isolations(&e), [112]);
    assert_eq!(k.set_status(), set_status::DUPLEX);
}

#[test]
fn the_statistic_is_the_largest_of_a_units_pairs_and_the_threshold_is_strict() {
    let mut k = imu_kind(1, 5);
    let mut e = ev();
    // Pair (0, 1) exactly at the threshold: no miscompare.
    k.compare_and_fuse(
        &vals([Some(0.0), Some(1.0), Some(0.25)]),
        &mut e,
        &mut no_tie(),
    );
    assert_eq!(k.statistic, [1.0, 1.0, 0.75]);
    assert_eq!(k.odd_run, [0; 3]);
    // All three pairs miscompare: nobody is singled out, the median fuses.
    let f = k.compare_and_fuse(
        &vals([Some(0.0), Some(2.0), Some(4.0)]),
        &mut e,
        &mut no_tie(),
    );
    assert_eq!(f, Some([2.0]));
    assert_eq!(k.odd_run, [0; 3]);
}

#[test]
fn the_odd_run_holds_while_one_of_three_is_missing() {
    let mut k = imu_kind(1, 3);
    let mut e = ev();
    let all = vals([Some(0.0), Some(0.1), Some(5.0)]);
    k.compare_and_fuse(&all, &mut e, &mut no_tie());
    k.compare_and_fuse(&all, &mut e, &mut no_tie());
    assert_eq!(k.odd_run[2], 2);
    k.compare_and_fuse(&vals([Some(0.0), None, Some(5.0)]), &mut e, &mut no_tie());
    assert_eq!(k.odd_run[2], 2);
    assert_eq!(k.health[1], health::NO_SAMPLE);
    k.compare_and_fuse(&all, &mut e, &mut no_tie());
    assert!(k.isolated[2]);
}

#[test]
fn a_missing_unit_is_excluded_and_stops_being_usable_after_a_window() {
    let mut k: KindManager<1, 1> = KindManager::new(kind::GNSS, [1.0], 2, 2, 3, Some((9.0, 0.25)));
    let mut e = ev();
    let mut t = || -> Evaluation<1> { None };
    for n in 0..10 {
        k.compare_and_fuse(&vals([None, Some(0.0), Some(0.0)]), &mut e, &mut t);
        assert_eq!(
            k.set_status(),
            if n == 0 {
                set_status::TRIPLEX
            } else {
                set_status::DUPLEX
            }
        );
    }
    assert!(!k.isolated[0]);
    assert_eq!(k.health[0], health::NO_SAMPLE);
    assert_eq!(k.excluded[0], 10);
    assert_eq!(k.absent_run[0], 2);
    // An implausible unit keeps that health while it is missing.
    k.judge(1, false, &mut e);
    k.compare_and_fuse(&vals([None, None, Some(0.0)]), &mut e, &mut t);
    assert_eq!(k.health[1], health::IMPLAUSIBLE);
    // It comes back: usable again.
    k.compare_and_fuse(&vals([Some(0.0), Some(0.0), Some(0.0)]), &mut e, &mut t);
    assert_eq!(k.set_status(), set_status::TRIPLEX);
}

#[test]
fn two_disagreeing_imus_are_averaged() {
    let mut k = imu_kind(1, 1);
    k.isolated[2] = true;
    let mut e = ev();
    let f = k.compare_and_fuse(&vals([Some(0.0), Some(5.0), None]), &mut e, &mut no_tie());
    assert_eq!(f, Some([2.5]));
    assert_eq!(k.set_status(), set_status::DUPLEX_DISAGREE);
}

#[test]
fn two_of_three_receivers_that_miscompare_fuse_nothing() {
    let mut k: KindManager<1, 1> = KindManager::new(kind::GNSS, [1.0], 1, 3, 3, Some((9.0, 0.25)));
    let mut e = ev();
    let mut t = || -> Evaluation<1> { None };
    let f = k.compare_and_fuse(&vals([Some(0.0), None, Some(5.0)]), &mut e, &mut t);
    assert_eq!(f, None);
    // Agreeing, they fuse their mean.
    let f = k.compare_and_fuse(&vals([Some(0.0), None, Some(0.5)]), &mut e, &mut t);
    assert_eq!(f, Some([0.25]));
    mutant::set(Mutant::NoWithholding);
    let f = k.compare_and_fuse(&vals([Some(0.0), None, Some(5.0)]), &mut e, &mut t);
    mutant::set(Mutant::None);
    assert_eq!(f, Some([2.5]));
}

#[test]
fn every_unit_isolated_is_none_and_fuses_nothing() {
    let mut k = imu_kind(1, 1);
    let mut e = ev();
    for u in 0..3 {
        k.isolate(u, reason::IMPLAUSIBLE, &mut e);
    }
    assert_eq!(k.set_status(), set_status::NONE);
    assert_eq!(
        k.compare_and_fuse(&vals([None; 3]), &mut e, &mut no_tie()),
        None
    );
}

// ---------------------------------------------------------------------------
// Section 12.11: the tie-break
// ---------------------------------------------------------------------------

fn tie_breaker(window: u32, persist: u32) -> KindManager<1, 1> {
    let mut k = KindManager::new(kind::GNSS, [1.0], window, persist, 3, Some((9.0, 0.25)));
    k.isolated[2] = true;
    k
}

/// Residuals `ra`, `rb` of units 0 and 1 against a filter with `S = 1`.
fn residuals(ra: f64, rb: f64) -> impl FnMut() -> Evaluation<1> {
    move || Some(([[ra], [rb], [0.0]], [[1.0]]))
}

fn two(a: f64, b: f64) -> [Option<[f64; 1]>; 3] {
    vals([Some(a), Some(b), None])
}

#[test]
fn the_tie_break_isolates_the_far_unit_after_the_window_and_persistence() {
    let mut k = tie_breaker(3, 2);
    let mut e = ev();
    let out: Vec<_> = (0..4)
        .map(|_| k.compare_and_fuse(&two(0.0, 5.0), &mut e, &mut residuals(0.1, 5.1)))
        .collect();
    // Epochs 1-2 fill the windows (the mean of the agreeing pair is fused);
    // 3 and 4 give the verdict.
    assert_eq!(out, [Some([2.5]), Some([2.5]), None, Some([0.0])]);
    assert_eq!(isolations(&e), [3 * 100 + 2 * 10 + 1]);
    assert_eq!(k.reason[1], reason::TIE_BREAK);
}

#[test]
fn the_tie_break_declines_unless_the_near_unit_is_clearly_near() {
    let mut k = tie_breaker(3, 2);
    let mut e = ev();
    for n in 0..10 {
        let f = k.compare_and_fuse(&two(0.0, 5.0), &mut e, &mut residuals(-1.6, 3.4));
        assert_eq!(f, if n < 2 { Some([2.5]) } else { None });
    }
    assert_eq!(k.set_status(), set_status::DUPLEX_DISAGREE);
    assert!(!k.isolated[0] && !k.isolated[1]);
    // With half the separation the near unit's 2.56 > 0.125 × 9 as well.
    assert!(e.is_empty());
}

#[test]
fn the_tie_break_declines_when_the_far_unit_is_within_the_gate() {
    let mut k = tie_breaker(3, 2);
    let mut e = ev();
    for _ in 0..10 {
        k.compare_and_fuse(&two(0.0, 5.0), &mut e, &mut residuals(0.0, 2.9));
    }
    assert!(!k.isolated[1]);
}

#[test]
fn the_tie_break_declines_without_a_filter_state_and_clears() {
    let mut k = tie_breaker(3, 2);
    let mut e = ev();
    for n in 0..10 {
        let f = k.compare_and_fuse(&two(0.0, 5.0), &mut e, &mut || None);
        assert_eq!(f, if n < 2 { Some([2.5]) } else { None });
    }
    assert!(k.tie_windows.iter().all(|w| w.len() == 0));
    assert_eq!((k.tie_unit, k.tie_run), (None, 0));
}

#[test]
fn a_changing_verdict_restarts_the_persistence() {
    let mut k = tie_breaker(1, 2);
    let mut e = ev();
    k.compare_and_fuse(&two(0.0, 5.0), &mut e, &mut residuals(0.0, 4.0));
    k.compare_and_fuse(&two(0.0, 5.0), &mut e, &mut residuals(4.0, 0.0));
    assert!(e.is_empty());
    assert_eq!((k.tie_unit, k.tie_run), (Some(0), 1));
    k.compare_and_fuse(&two(0.0, 5.0), &mut e, &mut residuals(4.0, 0.0));
    assert_eq!(isolations(&e), [320]);
}

#[test]
fn the_tie_break_uses_the_window_mean_not_the_newest_residual() {
    // Unit 1's residuals 0 and 4: the newest alone is beyond the gate
    // (16 > 9), their mean is not (4 <= 9).
    for (m, isolated) in [(Mutant::None, false), (Mutant::TieBreakSingleFix, true)] {
        mutant::set(m);
        let mut k = tie_breaker(2, 1);
        let mut e = ev();
        k.compare_and_fuse(&two(0.0, 5.0), &mut e, &mut residuals(0.0, 0.0));
        k.compare_and_fuse(&two(0.0, 5.0), &mut e, &mut residuals(0.0, 4.0));
        mutant::set(Mutant::None);
        assert_eq!(k.isolated[1], isolated, "{m:?}");
    }
    // Both residuals 4: the mean is beyond the gate and unit 0 is at 0.
    let mut k = tie_breaker(2, 1);
    let mut e = ev();
    k.compare_and_fuse(&two(0.0, 5.0), &mut e, &mut residuals(0.0, 4.0));
    k.compare_and_fuse(&two(0.0, 5.0), &mut e, &mut residuals(0.0, 4.0));
    assert_eq!(isolations(&e), [321]);
}

#[test]
fn the_tie_break_uses_the_full_innovation_covariance() {
    // The factor of S scales the distance: with S = 4 the residual 4 is
    // d2 = 4, within the gate.
    let mut k = tie_breaker(1, 1);
    let mut e = ev();
    k.compare_and_fuse(&two(0.0, 5.0), &mut e, &mut || {
        Some(([[0.0], [4.0], [0.0]], [[2.0]]))
    });
    assert!(!k.isolated[1]);
    k.compare_and_fuse(&two(0.0, 5.0), &mut e, &mut || {
        Some(([[0.0], [7.0], [0.0]], [[2.0]]))
    });
    assert!(k.isolated[1], "d2 = 49 / 4 > 9");
}

#[test]
fn the_tie_break_state_clears_when_the_set_changes() {
    let mut k = tie_breaker(3, 5);
    let mut e = ev();
    for _ in 0..4 {
        k.compare_and_fuse(&two(0.0, 5.0), &mut e, &mut residuals(0.1, 5.1));
    }
    assert_eq!(k.tie_run, 2);
    k.isolate(0, reason::IMPLAUSIBLE, &mut e);
    assert_eq!((k.tie_unit, k.tie_run), (None, 0));
    assert!(k.tie_windows.iter().all(|w| w.len() == 0));
}

// ---------------------------------------------------------------------------
// Section 12.10: epochs by measurement time
// ---------------------------------------------------------------------------

struct Epochs {
    k: KindManager<1, 1>,
    e: EpochAssembler<1>,
}

impl Epochs {
    fn new() -> Self {
        Self {
            k: KindManager::new(kind::GNSS, [1.0], 5, 3, 3, Some((9.0, 0.25))),
            e: EpochAssembler::new(60_000),
        }
    }

    fn offer(&mut self, u: usize, t: u64, met: u64) {
        self.e
            .offer(&mut self.k, u, t, [u as f64], true, met, &mut ev());
    }
}

#[test]
fn an_epoch_waits_for_every_usable_unit_then_runs() {
    let mut s = Epochs::new();
    s.offer(0, 100_000, 150_000);
    s.offer(1, 100_000, 150_000);
    assert!(s.e.take(&s.k, 150_000).is_none());
    s.offer(2, 100_000, 160_000);
    assert_eq!(
        s.e.take(&s.k, 160_000),
        Some((100_000, [Some([0.0]), Some([1.0]), Some([2.0])]))
    );
    assert_eq!(s.e.last_epoch, Some(100_000));
}

#[test]
fn an_epoch_runs_without_a_unit_after_the_timeout_and_its_later_sample_is_late() {
    let mut s = Epochs::new();
    s.offer(0, 100_000, 150_000);
    s.offer(1, 100_000, 150_000);
    assert!(s.e.take(&s.k, 159_999).is_none());
    assert_eq!(
        s.e.take(&s.k, 160_000),
        Some((100_000, [Some([0.0]), Some([1.0]), None]))
    );
    s.offer(2, 100_000, 250_000);
    assert_eq!(s.k.health[2], health::NO_SAMPLE);
    assert!(s.e.pending[2].is_none());
    assert_eq!(s.e.last_time[2], Some(100_000));
    assert!(s.e.take(&s.k, 250_000).is_none());
}

#[test]
fn a_newer_sample_replaces_a_pending_one_and_later_ones_stay_pending() {
    let mut s = Epochs::new();
    s.offer(0, 100_000, 100_000);
    s.offer(0, 110_000, 110_000); // replaces unit 0's pending sample
    s.offer(1, 100_000, 110_000);
    s.offer(2, 100_000, 110_000);
    // τ = 100 ms: units 1 and 2; unit 0's sample at 110 ms stays pending.
    assert_eq!(
        s.e.take(&s.k, 110_000),
        Some((100_000, [None, Some([1.0]), Some([2.0])]))
    );
    assert_eq!(s.e.pending[0], Some((110_000, [0.0])));
}

#[test]
fn an_unusable_unit_is_not_waited_for_and_an_isolated_ones_sample_is_dropped() {
    let mut s = Epochs::new();
    s.k.absent_run[2] = 5; // live but not usable
    s.offer(0, 100_000, 100_000);
    s.offer(1, 100_000, 100_000);
    assert_eq!(
        s.e.take(&s.k, 100_000),
        Some((100_000, [Some([0.0]), Some([1.0]), None]))
    );
    s.offer(1, 200_000, 200_000);
    s.k.isolate(1, reason::CROSS_COMPARE, &mut ev());
    assert!(s.e.take(&s.k, 200_000).is_none());
    assert!(s.e.pending[1].is_none());
}

#[test]
fn sequence_rules() {
    let mut k: KindManager<1, 1> = KindManager::new(kind::GNSS, [1.0], 5, 3, 3, Some((9.0, 0.25)));
    let mut e = EpochAssembler::new(60_000);
    let mut events = ev();
    // A first sample at t = 0 (and met 0) is in sequence.
    e.offer(&mut k, 0, 0, [0.0], true, 0, &mut events);
    assert_eq!(k.health[0], health::OK);
    // Not after the unit's last plausible sample.
    e.offer(&mut k, 0, 0, [0.0], true, 10_000, &mut events);
    assert_eq!(k.health[0], health::IMPLAUSIBLE);
    // Measured after the frame's met_us: implausible, its time not kept.
    e.offer(&mut k, 1, 20_000, [0.0], true, 10_000, &mut events);
    assert_eq!(k.health[1], health::IMPLAUSIBLE);
    assert_eq!(e.last_time[1], None);
    // Out of range.
    e.offer(&mut k, 2, 5_000, [0.0], false, 10_000, &mut events);
    assert_eq!(k.health[2], health::IMPLAUSIBLE);
    assert!(e.pending[2].is_none());
}

// ---------------------------------------------------------------------------
// The managed filter: the vector, and the mutants it must catch
// ---------------------------------------------------------------------------

#[test]
fn the_repository_constants_are_the_interfaces() {
    use hs_msgs::{IsolationReason, SensorSetStatus, UnitHealth};
    assert_eq!(UnitHealth::Isolated.to_repr(), health::ISOLATED);
    assert_eq!(UnitHealth::Suspect.to_repr(), health::SUSPECT);
    assert_eq!(IsolationReason::Calibration.to_repr(), reason::CALIBRATION);
    assert_eq!(IsolationReason::TieBreak.to_repr(), reason::TIE_BREAK);
    assert_eq!(SensorSetStatus::None.to_repr(), set_status::NONE);
    assert_eq!(
        SensorSetStatus::DuplexDisagree.to_repr(),
        set_status::DUPLEX_DISAGREE
    );
}

#[test]
fn an_ignored_frame_repeats_the_previous_record() {
    let case = mm_vector::cases().remove(0);
    let mut nav = ManagedNavFilter::new(case.params.clone(), Some(case.mgmt.clone())).unwrap();
    let mut prev = None;
    let mut seen = 0;
    for (k, f) in case.frames.iter().enumerate() {
        let (_, mr) = nav.step(f);
        let mr = *mr.unwrap();
        if k > 0 && f.met_us <= case.frames[k - 1].met_us {
            let p: MgmtRecord = prev.unwrap();
            assert!(mr.events.is_empty());
            assert_eq!(mr.fused.tick, f.tick);
            assert_eq!(
                MgmtRecord {
                    events: p.events,
                    fused: Frame {
                        tick: p.fused.tick,
                        met_us: p.fused.met_us,
                        ..mr.fused
                    },
                    ..mr
                },
                p
            );
            seen += 1;
        }
        prev = Some(mr);
    }
    assert_eq!(seen, 1, "the main case has one ignored frame");
}

#[test]
fn management_refuses_windows_outside_its_bounds() {
    let mut m = mm_vector::cases().remove(0);
    m.mgmt.gnss_window = 0;
    assert!(ManagedNavFilter::new(m.params.clone(), Some(m.mgmt.clone())).is_err());
    m.mgmt.gnss_window = MAX_COUNT + 1;
    assert!(ManagedNavFilter::new(m.params.clone(), Some(m.mgmt.clone())).is_err());
    m.mgmt.enabled = false; // off: never read
    assert!(ManagedNavFilter::new(m.params, Some(m.mgmt)).is_ok());
}

/// The first case and record of the committed vector that differ with `m`
/// on, or none. (Without a mutant every case agrees: the conformance test,
/// tests/reference_vector_mm.rs.)
fn caught_by(cases: &[mm_vector::Case], m: Mutant) -> Option<String> {
    mutant::set(m);
    let mut caught = None;
    for case in cases {
        let r = mm_vector::replay_until_difference(case);
        if !r.agrees(case) {
            let at = r
                .first_management_difference
                .as_ref()
                .map(|(k, _, _)| format!("management record of frame {k}"))
                .unwrap_or_else(|| "the events or the filter records".into());
            caught = Some(format!("case {}, {at}", case.name));
            break;
        }
    }
    mutant::set(Mutant::None);
    caught
}

/// The mutants of the section 12.9 reviews: each must fail the vector.
#[test]
fn the_vector_catches_every_mutant() {
    let cases = mm_vector::cases();
    let mut survivors = Vec::new();
    for m in [
        Mutant::TieBreakSingleFix,
        Mutant::SEqualsR,
        Mutant::SeparationHalf,
        Mutant::NoWithholding,
        Mutant::NewestFirstSum,
        Mutant::MiscompareGe,
        Mutant::ShiftOnlyWhenFused,
        Mutant::NoTiltSkip,
        Mutant::StatisticKept,
        Mutant::GnssNisLimitDouble,
        Mutant::ImplausibleNeverResets,
        Mutant::NoExcludedCount,
    ] {
        match caught_by(&cases, m) {
            Some(at) => println!("mutant {m:?}: caught at {at}"),
            None => survivors.push(m),
        }
    }
    assert!(
        survivors.is_empty(),
        "mutants the vector does not catch: {survivors:?}"
    );
}

// ---------------------------------------------------------------------------
// The behaviours the vector cannot pin (the #33 review's surviving mutants)
// ---------------------------------------------------------------------------

/// The vector's main case run up to (not including) frame `n`.
fn main_case_until(n: usize) -> (mm_vector::Case, ManagedNavFilter) {
    let case = mm_vector::cases().remove(0);
    assert_eq!(case.name, "main");
    let mut nav = ManagedNavFilter::new(case.params.clone(), Some(case.mgmt.clone())).unwrap();
    for f in &case.frames[..n] {
        nav.step(f);
    }
    (case, nav)
}

#[test]
fn a_pair_that_stops_miscomparing_restarts_the_tie_break_persistence() {
    // Miss, no miss, miss: two verdicts, but not in a row, so no isolation at
    // isolate_after = 2.
    let mut k = tie_breaker(1, 2);
    let mut e = ev();
    k.compare_and_fuse(&two(0.0, 5.0), &mut e, &mut residuals(0.0, 4.0));
    assert_eq!((k.tie_unit, k.tie_run), (Some(1), 1));
    k.compare_and_fuse(&two(0.0, 0.5), &mut e, &mut residuals(0.0, 4.0));
    assert_eq!((k.tie_unit, k.tie_run), (None, 0));
    k.compare_and_fuse(&two(0.0, 5.0), &mut e, &mut residuals(0.0, 4.0));
    assert_eq!((k.tie_unit, k.tie_run), (Some(1), 1));
    assert!(e.is_empty() && !k.isolated[1]);
}

#[test]
fn the_tie_break_limits_are_exact() {
    // S = 1, so d2 = r * r exactly: gate 9, separation 0.25 (near limit 2.25).
    // The far unit exactly at the gate is not beyond it.
    let mut k = tie_breaker(1, 1);
    let mut e = ev();
    k.compare_and_fuse(&two(0.0, 5.0), &mut e, &mut residuals(0.0, 3.0));
    assert!(!k.isolated[1], "d2 = 9 is not > 9");
    k.compare_and_fuse(
        &two(0.0, 5.0),
        &mut e,
        &mut residuals(0.0, 3.0000000000000004),
    );
    assert!(k.isolated[1], "d2 just above 9");
    // The near unit exactly at separation x gate is near enough.
    let mut k = tie_breaker(1, 1);
    let mut e = ev();
    k.compare_and_fuse(
        &two(0.0, 5.0),
        &mut e,
        &mut residuals(1.5000000000000002, 3.5),
    );
    assert!(!k.isolated[1], "the near unit's d2 just above 2.25");
    k.compare_and_fuse(&two(0.0, 5.0), &mut e, &mut residuals(1.5, 3.5));
    assert_eq!(isolations(&e), [321], "d2 = 2.25 <= 0.25 x 9");
}

#[test]
fn plausibility_limits_are_inclusive() {
    assert!(within(&[2.0, -2.0], &[2.0, 2.0]));
    assert!(!within(&[2.0000000000000004], &[2.0]));
    assert!(!within(&[f64::NAN], &[f64::INFINITY]));
    assert!(!within(&[f64::INFINITY], &[f64::INFINITY]));
    // Altimeters: both ends of [low, high] are plausible.
    let case = mm_vector::cases().remove(0);
    let mut mg = Manager::new(case.params.clone(), case.mgmt.clone()).unwrap();
    let nav = NavFilter::new(case.params.clone()).unwrap();
    let (low, high) = (mg.limits.altimeter_low, mg.limits.altimeter_high);
    assert!(low < 0.0 && high > 0.0);
    let frame = UnitsFrame {
        met_us: 10_000,
        altimeter_range_m: [low, high, f64::from_bits(high.to_bits() + 1)],
        altimeter_valid: [true; UNITS],
        altimeter_count: [1; UNITS],
        altimeter_time_met_us: [10_000; UNITS],
        ..UnitsFrame::default()
    };
    mg.altimeter_epoch(&nav, &frame);
    assert_eq!(mg.alt.implausible_run, [0, 0, 1]);
    assert_eq!(mg.alt_epochs.last_time, [Some(10_000), Some(10_000), None]);
}

#[test]
fn the_bias_monitors_flag_only_beyond_their_limits() {
    let case = mm_vector::cases().remove(0);
    let (m, p) = (&case.mgmt, &case.params);
    let gnss = m.gnss_bias_limit_sigmas * p.gnss_bias_sigma_m[1];
    let alt = m.altimeter_bias_limit_sigmas * p.altimeter_bias_sigma_m;
    let up = |x: f64| f64::from_bits(x.to_bits() + 1);
    let mut s = [0.0; 20];
    s[17] = -gnss;
    s[19] = alt;
    assert_eq!(bias_flags(&s, m, p), 0, "exactly at the limits");
    s[17] = -up(gnss);
    assert_eq!(bias_flags(&s, m, p), monitor_flag::GNSS_BIAS);
    s[19] = up(alt);
    assert_eq!(
        bias_flags(&s, m, p),
        monitor_flag::GNSS_BIAS | monitor_flag::ALTIMETER_BIAS
    );
}

#[test]
fn a_count_first_seen_invalid_is_not_new_when_it_turns_valid() {
    // Section 12.2: a sample is new if valid and its count differs from the
    // previous frame's count, valid or not.
    let case = mm_vector::cases().remove(0);
    let mut mg = Manager::new(case.params.clone(), case.mgmt.clone()).unwrap();
    let nav = NavFilter::new(case.params.clone()).unwrap();
    let frame = |met_us: u64, valid: bool, count: u32| UnitsFrame {
        met_us,
        imu_specific_force_mps2: [0.0, 0.0, 9.8, 0.0, 0.0, 9.8, 0.0, 0.0, 9.8],
        imu_valid: [valid; UNITS],
        imu_count: [count; UNITS],
        gnss_valid: [valid; UNITS],
        gnss_fix_count: [count; UNITS],
        gnss_time_met_us: [met_us; UNITS],
        altimeter_range_m: [3.0; UNITS],
        altimeter_valid: [valid; UNITS],
        altimeter_count: [count; UNITS],
        altimeter_time_met_us: [met_us; UNITS],
        ..UnitsFrame::default()
    };
    let omega = [0.0; 3];
    let f = frame(10_000, false, 5);
    assert!(mg.imu_epoch(&f).is_none());
    mg.gnss_epoch(&nav, &f, &omega);
    mg.altimeter_epoch(&nav, &f);
    let f = frame(20_000, true, 5);
    assert!(mg.imu_epoch(&f).is_none(), "IMU count 5 was seen");
    mg.gnss_epoch(&nav, &f, &omega);
    mg.altimeter_epoch(&nav, &f);
    assert_eq!(
        mg.gnss_epochs.last_time, [None; UNITS],
        "GNSS count 5 was seen"
    );
    assert_eq!(
        mg.alt_epochs.last_time, [None; UNITS],
        "altimeter count 5 was seen"
    );
    let f = frame(30_000, true, 6);
    assert!(mg.imu_epoch(&f).is_some());
    mg.gnss_epoch(&nav, &f, &omega);
    mg.altimeter_epoch(&nav, &f);
    assert_eq!(mg.gnss_epochs.last_time, [Some(30_000); UNITS]);
    assert_eq!(mg.alt_epochs.last_time, [Some(30_000); UNITS]);
}

#[test]
fn the_calibration_starts_on_the_frame_the_still_run_reaches_the_window() {
    // calibrate reads the filter as the previous frame left it. The vector's
    // pad phase is still from the first frame, so the filter is aligned only
    // after the still run passed the window: one frame with a moving IMU
    // restarts the run, then the pad frames count it up again.
    let case = mm_vector::cases().remove(0);
    let window = case.params.zupt_window_frames;
    let mut nav = ManagedNavFilter::new(case.params.clone(), Some(case.mgmt.clone())).unwrap();
    let mut k = 0;
    while nav.filter().fused().is_none() {
        nav.step(&case.frames[k]);
        k += 1;
    }
    let mut filt = nav.filter().clone();
    let mut moving = case.frames[k].unit(0);
    moving.imu_specific_force_mps2[0] += 5.0;
    filt.step(&moving);
    assert_eq!(filt.still_run(), 0);
    let (mut before, mut at) = (None, None);
    for f in &case.frames[k + 1..] {
        if filt.still_run() == window - 1 {
            before = Some(filt.clone());
        }
        if filt.still_run() == window {
            at = Some(filt.clone());
            break;
        }
        filt.step(&f.unit(0));
    }
    let (before, at) = (before.expect("still run W - 1"), at.expect("still run W"));
    assert!(before.fused().is_some() && at.fused().is_some());
    let fix = Some([0.0; 6]);
    let mut mg = Manager::new(case.params.clone(), case.mgmt.clone()).unwrap();
    mg.calibrate(&before, &mut [fix; UNITS]);
    assert_eq!(mg.cal_n, 0, "one frame before the window");
    mg.calibrate(&at, &mut [fix; UNITS]);
    assert_eq!(mg.cal_n, 1, "on the frame the window is reached");
}

#[test]
fn an_ignored_frame_after_an_event_repeats_no_event() {
    let (case, _) = main_case_until(0);
    let (k, _, _) = &case.events[0];
    let (case, mut nav) = main_case_until(*k);
    let (_, mr) = nav.step(&case.frames[*k]);
    let with_events = *mr.unwrap();
    assert!(!with_events.events.is_empty());
    let again = UnitsFrame {
        tick: case.frames[*k].tick + 1,
        ..case.frames[*k]
    };
    let (_, mr) = nav.step(&again);
    let mr = *mr.unwrap();
    assert!(mr.events.is_empty(), "{:?}", mr.events);
    assert_eq!(
        MgmtRecord {
            events: with_events.events,
            fused: with_events.fused,
            ..mr
        },
        with_events
    );
    assert_eq!(
        mr.fused,
        Frame {
            tick: again.tick,
            ..with_events.fused
        }
    );
}

#[test]
fn the_filter_at_tau_propagates_the_buffered_frames_at_or_before_it() {
    let (case, nav) = main_case_until(700);
    let p = &case.params;
    let filt = nav.filter();
    let (x0, cov0, t0) = filt.fused().unwrap();
    let (x0, cov0) = (*x0, *cov0);
    let buf: Vec<(u64, Vec3, Vec3)> = filt.buffered().map(|(t, f, w)| (t, *f, *w)).collect();
    assert!(buf.len() >= 3 && buf[0].0 > t0, "{buf:?}");
    let (held_f, held_w) = *filt.last_imu();
    // This frame's fused IMU sample, unlike every buffered one.
    let this = [0.5, -0.25, 9.0, 0.01, -0.02, 0.03];
    let this_f = [this[0], this[1], this[2]];
    let this_w = [this[3], this[4], this[5]];
    let through = |n: usize| {
        let (mut x, mut c, mut t) = (x0, cov0, t0);
        for (met, f, w) in &buf[..n] {
            (x, c) = propagate(p, &x, &c, f, w, interval_s(*met, t));
            t = *met;
        }
        (x, c, t)
    };
    // τ on a buffered frame: through it, and nothing after.
    let tau = buf[1].0;
    let (x, c, _) = through(2);
    assert!(state_at(p, filt, tau, Some(this)) == Some((x, c)));
    // τ between frames: on from the last frame before it with this frame's
    // sample, or the held one if this frame fused none.
    let tau = buf[1].0 + (buf[2].0 - buf[1].0) / 2;
    let (x, c, t) = through(2);
    let with_this = propagate(p, &x, &c, &this_f, &this_w, interval_s(tau, t));
    let with_held = propagate(p, &x, &c, &held_f, &held_w, interval_s(tau, t));
    assert!(with_this != with_held);
    assert!(state_at(p, filt, tau, Some(this)) == Some(with_this));
    assert!(state_at(p, filt, tau, None) == Some(with_held));
    // τ at the fused epoch: the fused state; before it: none.
    assert!(state_at(p, filt, t0, Some(this)) == Some((x0, cov0)));
    assert!(state_at(p, filt, t0 - 1, Some(this)).is_none());
}

#[test]
fn sums_are_in_the_stated_order() {
    // Operands whose sum rounds differently in the other order.
    let e = [1.0, 1.1e-8, 1.1e-8];
    let forward = 1.0 * 1.0 + e[1] * e[1] + e[2] * e[2];
    let backward = e[2] * e[2] + e[1] * e[1] + 1.0 * 1.0;
    assert_ne!(forward, backward);
    assert_eq!(squared_norm(&e), forward);
    // The IMU set-change widening adds a^2 + m^2 as one term.
    let (case, mut nav) = main_case_until(700);
    let mut m = case.mgmt.clone();
    m.accel_bias_instability_mps2 = 1.1e-8;
    m.imu_set_change_misalignment_rad = 1.1e-8 / case.params.g0_mps2;
    let mg = Manager::new(case.params.clone(), m.clone()).unwrap();
    let a = m.accel_bias_instability_mps2;
    let mis = m.imu_set_change_misalignment_rad * case.params.g0_mps2;
    let one = 1.0 + (a * a + mis * mis);
    assert_ne!(one, (1.0 + a * a) + mis * mis);
    let cov = nav.nav.fused_cov_mut().unwrap();
    cov[BA][BA] = 1.0;
    mg.inflate(&mut nav.nav, kind::IMU);
    assert_eq!(nav.nav.fused().unwrap().1[BA][BA], one);
}
