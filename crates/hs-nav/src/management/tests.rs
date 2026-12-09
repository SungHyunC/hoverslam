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
