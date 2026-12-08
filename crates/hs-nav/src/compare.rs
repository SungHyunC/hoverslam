//! Agreement of two implementations, record by record (docs/nav.md section
//! 8.3).
//!
//! With `b` the reference and `a` the implementation under test, two records
//! agree if `tick`, `met_us`, `nav_status`, `fused_met_us` and `counts` are
//! equal and
//!
//! | Quantity | Condition |
//! |---|---|
//! | state except `q` | `|a_i − b_i| ≤ tol · (|b_i| + σ_i)`, `σ_i = √P_ii` of `b` |
//! | `q` | `|a_i − b_i| ≤ tol` |
//! | covariance | `|a_ij − b_ij| ≤ tol · √(b_ii b_jj)` |
//!
//! The **normalized difference** of a number is `|a − b|` divided by its
//! scale (`|b_i| + σ_i`, 1, or `√(b_ii b_jj)`), so the test is "normalized
//! difference ≤ tol". Equal values always agree (0); a difference with a zero
//! scale (before initialization everything is 0 and compares exactly) or a
//! NaN counts as infinite.

use std::fmt;

use hs_sensorlog::{NavRecord, ERROR_STATES, NAV_COUNTS, STATE_NUMBERS};
use serde::Deserialize;

use crate::count;

/// The tolerances of section 8.3.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Tolerance {
    /// State except the quaternion, relative to `|b_i| + σ_i`.
    pub state_relative: f64,
    /// Quaternion components, absolute.
    pub quaternion_absolute: f64,
    /// Covariance, relative to `√(b_ii b_jj)`.
    pub covariance_relative: f64,
}

impl Default for Tolerance {
    /// 1e-9 for every quantity (docs/nav.md section 8.3).
    fn default() -> Self {
        Self {
            state_relative: 1e-9,
            quaternion_absolute: 1e-9,
            covariance_relative: 1e-9,
        }
    }
}

/// Names of the 20 state numbers (docs/nav.md section 2).
pub const STATE_NAMES: [&str; STATE_NUMBERS] = [
    "p_x", "p_y", "p_z", "v_x", "v_y", "v_z", "q_w", "q_x", "q_y", "q_z", "ba_x", "ba_y", "ba_z",
    "bg_x", "bg_y", "bg_z", "bp_x", "bp_y", "bp_z", "bh",
];

/// One quantity of a record.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Quantity {
    /// The frame's tick.
    Tick,
    /// The frame's MET.
    MetUs,
    /// `nav_status`.
    NavStatus,
    /// `fused_met_us`.
    FusedMetUs,
    /// `counts[i]`.
    Count(usize),
    /// `state[i]`.
    State(usize),
    /// `P[i][j]`, `i ≤ j`.
    Covariance(usize, usize),
}

impl fmt::Display for Quantity {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::Tick => f.write_str("tick"),
            Self::MetUs => f.write_str("met_us"),
            Self::NavStatus => f.write_str("nav_status"),
            Self::FusedMetUs => f.write_str("fused_met_us"),
            Self::Count(i) => write!(f, "counts[{}]", count::NAMES.get(i).unwrap_or(&"?")),
            Self::State(i) => write!(f, "state[{}]", STATE_NAMES.get(i).unwrap_or(&"?")),
            Self::Covariance(i, j) => write!(f, "P[{i}][{j}]"),
        }
    }
}

/// The two values of a quantity that differ.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Values {
    /// An exact-match quantity (tick, times, status, counts).
    Integer {
        /// Reference value.
        reference: u64,
        /// Value under test.
        candidate: u64,
    },
    /// A number compared with a tolerance.
    Float {
        /// Reference value.
        reference: f64,
        /// Value under test.
        candidate: f64,
        /// `|a − b|` over its scale.
        normalized: f64,
        /// The tolerance it exceeds.
        tolerance: f64,
    },
}

/// The first difference found.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Difference {
    /// Record index (0-based).
    pub frame: usize,
    /// The reference record's tick.
    pub tick: u64,
    /// The reference record's MET [us].
    pub met_us: u64,
    /// What differs.
    pub quantity: Quantity,
    /// The values.
    pub values: Values,
}

impl fmt::Display for Difference {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "frame {} (tick {}, met_us {}): {}: ",
            self.frame, self.tick, self.met_us, self.quantity
        )?;
        match self.values {
            Values::Integer {
                reference,
                candidate,
            } => write!(f, "reference {reference}, candidate {candidate}"),
            Values::Float {
                reference,
                candidate,
                normalized,
                tolerance,
            } => write!(
                f,
                "reference {reference:e}, candidate {candidate:e}, normalized difference \
                 {normalized:.3e} > {tolerance:e}"
            ),
        }
    }
}

/// The largest normalized difference of one quantity and the first record
/// where it occurred.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Worst {
    /// Largest normalized difference (0 if always equal).
    pub normalized: f64,
    /// Record index where it occurred.
    pub frame: usize,
    /// The reference record's tick there.
    pub tick: u64,
    /// For the covariance: the element `(i, j)`.
    pub element: (usize, usize),
}

impl Default for Worst {
    fn default() -> Self {
        Self {
            normalized: 0.0,
            frame: 0,
            tick: 0,
            element: (0, 0),
        }
    }
}

/// The normalized difference of `a` against `b` with scale `scale`: 0 for
/// equal values, infinite if they differ and either is NaN or the scale is
/// not finite.
pub fn normalized_difference(a: f64, b: f64, scale: f64) -> f64 {
    if a == b {
        return 0.0;
    }
    if !scale.is_finite() {
        return f64::INFINITY;
    }
    let n = (a - b).abs() / scale;
    if n.is_nan() {
        f64::INFINITY
    } else {
        n
    }
}

/// The condition of section 8.3: `|a − b| ≤ tol · scale`. Equal values always
/// agree; with a scale that is not finite (an infinite reference value, `σ`
/// or diagonal element) only equal values do, or an infinite bound would
/// accept anything.
pub fn within(a: f64, b: f64, tol: f64, scale: f64) -> bool {
    a == b || (scale.is_finite() && (a - b).abs() <= tol * scale)
}

/// Running comparison of two record streams.
#[derive(Debug, Clone)]
pub struct Comparison {
    tolerance: Tolerance,
    /// Records compared.
    pub frames: usize,
    /// Records with at least one difference.
    pub differing_frames: usize,
    /// The first difference, if any.
    pub first: Option<Difference>,
    /// Largest normalized difference per state number.
    pub state: [Worst; STATE_NUMBERS],
    /// Largest normalized difference over the covariance.
    pub covariance: Worst,
}

impl Comparison {
    /// An empty comparison with these tolerances.
    pub fn new(tolerance: Tolerance) -> Self {
        Self {
            tolerance,
            frames: 0,
            differing_frames: 0,
            first: None,
            state: [Worst::default(); STATE_NUMBERS],
            covariance: Worst::default(),
        }
    }

    /// The tolerances.
    pub fn tolerance(&self) -> Tolerance {
        self.tolerance
    }

    /// True if every record compared so far agrees.
    pub fn agree(&self) -> bool {
        self.first.is_none()
    }

    /// Compares the next pair of records (`reference` is `b`, `candidate` is
    /// `a` in section 8.3) and returns whether they agree.
    pub fn add(&mut self, reference: &NavRecord, candidate: &NavRecord) -> bool {
        let frame = self.frames;
        self.frames += 1;
        let b = reference;
        let a = candidate;
        let mut first: Option<Difference> = None;
        let mut note = |quantity: Quantity, values: Values| {
            if first.is_none() {
                first = Some(Difference {
                    frame,
                    tick: b.tick,
                    met_us: b.met_us,
                    quantity,
                    values,
                });
            }
        };
        let integers = [
            (Quantity::Tick, b.tick, a.tick),
            (Quantity::MetUs, b.met_us, a.met_us),
            (
                Quantity::NavStatus,
                u64::from(b.nav_status),
                u64::from(a.nav_status),
            ),
            (Quantity::FusedMetUs, b.fused_met_us, a.fused_met_us),
        ];
        for (quantity, reference, candidate) in integers {
            if reference != candidate {
                note(
                    quantity,
                    Values::Integer {
                        reference,
                        candidate,
                    },
                );
            }
        }
        for i in 0..NAV_COUNTS {
            if b.counts[i] != a.counts[i] {
                note(
                    Quantity::Count(i),
                    Values::Integer {
                        reference: u64::from(b.counts[i]),
                        candidate: u64::from(a.counts[i]),
                    },
                );
            }
        }
        let tol = self.tolerance;
        for s in 0..STATE_NUMBERS {
            let (scale, t) = match s {
                // p, v: error states 0-5.
                0..=5 => (b.state[s].abs() + b.cov(s, s).sqrt(), tol.state_relative),
                6..=9 => (1.0, tol.quaternion_absolute),
                // b_a, b_g, b_p, b_h: error states 9-18.
                _ => (
                    b.state[s].abs() + b.cov(s - 1, s - 1).sqrt(),
                    tol.state_relative,
                ),
            };
            let n = normalized_difference(a.state[s], b.state[s], scale);
            let worst = &mut self.state[s];
            if n > worst.normalized {
                *worst = Worst {
                    normalized: n,
                    frame,
                    tick: b.tick,
                    element: (s, s),
                };
            }
            if !within(a.state[s], b.state[s], t, scale) {
                note(
                    Quantity::State(s),
                    Values::Float {
                        reference: b.state[s],
                        candidate: a.state[s],
                        normalized: n,
                        tolerance: t,
                    },
                );
            }
        }
        let t = tol.covariance_relative;
        for i in 0..ERROR_STATES {
            for j in i..ERROR_STATES {
                let (av, bv) = (a.cov(i, j), b.cov(i, j));
                let scale = (b.cov(i, i) * b.cov(j, j)).sqrt();
                let n = normalized_difference(av, bv, scale);
                if n > self.covariance.normalized {
                    self.covariance = Worst {
                        normalized: n,
                        frame,
                        tick: b.tick,
                        element: (i, j),
                    };
                }
                if !within(av, bv, t, scale) {
                    note(
                        Quantity::Covariance(i, j),
                        Values::Float {
                            reference: bv,
                            candidate: av,
                            normalized: n,
                            tolerance: t,
                        },
                    );
                }
            }
        }
        let agree = first.is_none();
        if !agree {
            self.differing_frames += 1;
            if self.first.is_none() {
                self.first = first;
            }
        }
        agree
    }

    /// The largest normalized difference over the state numbers other than
    /// the quaternion, and over the quaternion.
    pub fn worst_state(&self) -> (Worst, Worst) {
        let mut state = Worst::default();
        let mut q = Worst::default();
        for (s, w) in self.state.iter().enumerate() {
            let target = if (6..10).contains(&s) {
                &mut q
            } else {
                &mut state
            };
            if w.normalized > target.normalized {
                *target = *w;
            }
        }
        (state, q)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn record() -> NavRecord {
        let mut r = NavRecord {
            tick: 10,
            met_us: 10_000,
            nav_status: 2,
            fused_met_us: 0,
            ..NavRecord::default()
        };
        r.state = [
            1.0, 2.0, 3.0, 0.1, 0.2, 0.3, 1.0, 0.0, 0.0, 0.0, 1e-4, 2e-4, 3e-4, 1e-5, 2e-5, 3e-5,
            0.3, -0.2, 0.4, 0.015,
        ];
        // sigma_i = 0.01 (i + 1): a wrong state-to-error-state mapping shows.
        for i in 0..ERROR_STATES {
            let s = 0.01 * (i + 1) as f64;
            r.covariance[NavRecord::cov_index(i, i)] = s * s;
        }
        r.covariance[NavRecord::cov_index(0, 1)] = 1e-5;
        r
    }

    #[test]
    fn identical_records_agree_with_zero_difference() {
        let mut c = Comparison::new(Tolerance::default());
        assert!(c.add(&record(), &record()));
        assert!(c.add(&NavRecord::default(), &NavRecord::default()));
        assert!(c.agree());
        assert_eq!(c.frames, 2);
        assert!(c.state.iter().all(|w| w.normalized == 0.0));
        assert_eq!(c.covariance.normalized, 0.0);
    }

    #[test]
    fn state_tolerance_is_relative_to_value_plus_sigma() {
        // p_x = 1, sigma_0 = 0.01: the bound is 1e-9 x 1.01.
        let b = record();
        let mut a = record();
        a.state[0] = 1.0 + 1.0e-9;
        let mut c = Comparison::new(Tolerance::default());
        assert!(c.add(&b, &a));
        assert!((c.state[0].normalized - 1e-9 / 1.01).abs() < 1e-15);
        a.state[0] = 1.0 + 1.2e-9;
        assert!(!c.add(&b, &a));
        let d = c.first.unwrap();
        assert_eq!((d.frame, d.quantity), (1, Quantity::State(0)));
        // ba_x (state 10) takes its sigma from error state 9 (0.10), not 10
        // (0.11): the bound is 1e-9 x (1e-4 + 0.10).
        let mut a = record();
        a.state[10] += 0.99e-9 * (1e-4 + 0.10);
        let mut c = Comparison::new(Tolerance::default());
        assert!(c.add(&b, &a));
        let mut a = record();
        a.state[10] += 1.05e-9 * (1e-4 + 0.10);
        assert!(!c.add(&b, &a));
        assert_eq!(c.first.unwrap().quantity, Quantity::State(10));
    }

    #[test]
    fn quaternion_is_absolute_and_covariance_relative_to_the_diagonal() {
        let b = record();
        let mut a = record();
        a.state[7] = 0.9e-9;
        // sqrt(P00 P11) = 0.01 x 0.02.
        a.covariance[NavRecord::cov_index(0, 1)] += 0.9e-9 * 2e-4;
        let mut c = Comparison::new(Tolerance::default());
        assert!(c.add(&b, &a));
        assert_eq!(c.covariance.element, (0, 1));
        a.state[7] = 1.1e-9;
        assert!(!c.add(&b, &a));
        assert_eq!(c.first.unwrap().quantity, Quantity::State(7));
        let mut a = record();
        // sqrt(P33 P44) = 0.04 x 0.05.
        a.covariance[NavRecord::cov_index(3, 4)] = 1.1e-9 * 2e-3;
        let mut c = Comparison::new(Tolerance::default());
        assert!(!c.add(&b, &a));
        assert_eq!(c.first.unwrap().quantity, Quantity::Covariance(3, 4));
    }

    #[test]
    fn decisions_and_zero_scales_compare_exactly() {
        let b = record();
        let mut a = record();
        a.counts[count::GNSS_LATE] = 1;
        let mut c = Comparison::new(Tolerance::default());
        assert!(!c.add(&b, &a));
        assert_eq!(c.first.unwrap().quantity, Quantity::Count(count::GNSS_LATE));
        // Before initialization everything is 0: any difference fails.
        let mut a = NavRecord::default();
        a.state[3] = 1e-300;
        let mut c = Comparison::new(Tolerance::default());
        assert!(!c.add(&NavRecord::default(), &a));
        assert_eq!(c.state[3].normalized, f64::INFINITY);
        // NaN never agrees, not even with NaN.
        let mut a = record();
        a.state[1] = f64::NAN;
        let mut c = Comparison::new(Tolerance::default());
        assert!(!c.add(&record(), &a));
        let mut b = record();
        b.state[1] = f64::NAN;
        assert!(!c.add(&b, &a));
        // The first difference is kept, the others counted.
        assert_eq!(c.first.unwrap().frame, 0);
        assert_eq!(c.differing_frames, 2);
    }

    #[test]
    fn a_scale_that_is_not_finite_only_lets_equal_values_agree() {
        let inf = f64::INFINITY;
        let compare = |b: &NavRecord, a: &NavRecord| {
            let mut c = Comparison::new(Tolerance::default());
            let agree = c.add(b, a);
            (agree, c)
        };
        let p00 = NavRecord::cov_index(0, 0);
        let p01 = NavRecord::cov_index(0, 1);
        // p_x = +inf against -inf, and against the finite value.
        let mut b = record();
        b.state[0] = inf;
        let mut a = record();
        a.state[0] = -inf;
        let (agree, c) = compare(&b, &a);
        assert!(!agree);
        assert_eq!(c.first.unwrap().quantity, Quantity::State(0));
        assert_eq!(c.state[0].normalized, inf);
        let (agree, c) = compare(&b, &record());
        assert!(!agree);
        assert_eq!(c.first.unwrap().quantity, Quantity::State(0));
        // P00 = +inf in the reference only, p_x off by 1e6 m: sigma_0 is
        // infinite, so neither p_x nor P00 may pass.
        let mut b = record();
        b.covariance[p00] = inf;
        let mut a = record();
        a.state[0] += 1e6;
        let (agree, c) = compare(&b, &a);
        assert!(!agree);
        assert_eq!(c.first.unwrap().quantity, Quantity::State(0));
        assert_eq!(c.state[0].normalized, inf);
        assert_eq!(c.covariance.normalized, inf);
        // P01 = -inf against +inf, with P00 = +inf in both.
        let mut b = record();
        b.covariance[p00] = inf;
        b.covariance[p01] = -inf;
        let mut a = b.clone();
        a.covariance[p01] = inf;
        let (agree, c) = compare(&b, &a);
        assert!(!agree);
        assert_eq!(c.first.unwrap().quantity, Quantity::Covariance(0, 1));
        assert_eq!(c.covariance.element, (0, 1));
        // Equal infinities still agree, with an infinite scale too.
        let mut b = record();
        b.state[0] = inf;
        b.covariance[p00] = inf;
        b.covariance[p01] = -inf;
        let (agree, c) = compare(&b, &b);
        assert!(agree);
        assert_eq!(c.state[0].normalized, 0.0);
        assert_eq!(c.covariance.normalized, 0.0);
    }

    #[test]
    fn first_difference_reads_well() {
        let b = record();
        let mut a = record();
        a.nav_status = 3;
        let mut c = Comparison::new(Tolerance::default());
        c.add(&b, &a);
        assert_eq!(
            c.first.unwrap().to_string(),
            "frame 0 (tick 10, met_us 10000): nav_status: reference 2, candidate 3"
        );
    }
}
