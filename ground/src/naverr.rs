//! Navigation error: the filter's estimate minus simulator truth, next to the
//! filter's own 1-sigma, so anyone can see whether the filter is consistent
//! (errors inside about ±3 sigma) without reading the covariance math.
//!
//! `TelemetryState` (fsw) and `TruthState` (sim) arrive on separate links at
//! 50 Hz each and are paired by header tick. If both are sent on the same
//! ticks the pair is exact; otherwise truth is interpolated linearly between
//! the two samples that bracket the state's tick (quaternions by normalized
//! linear interpolation), as long as they are at most [`MAX_GAP_TICKS`]
//! apart. A state whose truth has not arrived yet waits a little
//! ([`PENDING_KEEP`] states). Without `hs-sim` (a real vehicle, or truth off)
//! nothing is produced.
//!
//! Conventions:
//! * position and velocity errors are `estimate − truth` of the CoM, world
//!   E N U;
//! * the attitude error is the rotation vector `Log(q_true⁻¹ ⊗ q_est)` in
//!   body axes, the estimate relative to truth. It is the negative of the
//!   filter's error state `δθ` (docs/nav.md section 2, `q_true = q ⊗
//!   Exp(δθ)`), so it is compared with the same `attitude_sigma_rad`;
//! * a sigma of 0 means "not provided" (docs/icd.md section 7: the stage-1
//!   estimator has no covariance) and is `None`.
//!
//! Yaw (body z) is not observable in this mission (docs/nav.md section 7.5):
//! its error and sigma are reported for completeness, not as a health signal.

use std::collections::VecDeque;
use std::time::Duration;

use hs_msgs::{PacketMeta, TelemetryState, TruthState};
use serde::Serialize;

use crate::view::Header;

/// Truth samples kept for pairing (2 s at 50 Hz).
pub const TRUTH_KEEP: usize = 100;
/// States kept while waiting for their truth (1 s at 50 Hz).
pub const PENDING_KEEP: usize = 50;
/// Largest gap between two truth samples that is interpolated (100 ms).
pub const MAX_GAP_TICKS: u64 = 100;
/// Truth this many ticks behind the newest means the sim restarted.
const RESTART_TICKS: u64 = 10_000;

/// One estimate-minus-truth sample.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct NavErrorView {
    /// Header of the `TelemetryState` (tick, MET); `rx_s` is when the pair
    /// became complete.
    #[serde(flatten)]
    pub header: Header,
    /// `NavStatus` name, or `UNKNOWN(n)`.
    pub nav_status: String,
    /// Flight mode name, or `UNKNOWN(n)`.
    pub mode: String,
    /// Position error, E N U, m.
    pub position_m: [f64; 3],
    /// Velocity error, E N U, m/s.
    pub velocity_mps: [f64; 3],
    /// Attitude error about body x, y, z, rad.
    pub attitude_rad: [f64; 3],
    /// Filter 1-sigma of the position, E N U; `None` where not provided.
    pub position_sigma_m: [Option<f32>; 3],
    /// Filter 1-sigma of the velocity, E N U.
    pub velocity_sigma_mps: [Option<f32>; 3],
    /// Filter 1-sigma of the attitude, body x y z.
    pub attitude_sigma_rad: [Option<f32>; 3],
    /// Distance from the state's tick to the nearest truth sample used, in
    /// ticks (ms); 0 when the pair is exact.
    pub truth_offset_ticks: u64,
}

#[derive(Debug, Clone, Copy)]
struct TruthSample {
    tick: u64,
    position_m: [f64; 3],
    velocity_mps: [f64; 3],
    q: [f64; 4],
}

impl TruthSample {
    fn new(t: &TruthState, tick: u64) -> Self {
        Self {
            tick,
            position_m: t.position_m,
            velocity_mps: t.velocity_mps,
            q: t.attitude_q,
        }
    }
}

enum Lookup {
    Found(TruthSample, u64),
    Later,
    Never,
}

/// Pairs states with truth and produces [`NavErrorView`]s.
#[derive(Debug, Default)]
pub struct NavErrorTracker {
    truths: VecDeque<TruthSample>,
    pending: VecDeque<(TelemetryState, PacketMeta)>,
}

impl NavErrorTracker {
    /// New tracker.
    pub fn new() -> Self {
        Self::default()
    }

    /// A state arrived at `rx`: its error if its truth is known.
    pub fn on_state(
        &mut self,
        s: &TelemetryState,
        meta: &PacketMeta,
        rx: Duration,
    ) -> Option<NavErrorView> {
        match self.lookup(meta.tick) {
            Lookup::Found(t, off) => Some(view(s, meta, rx, &t, off)),
            Lookup::Later => {
                if self.pending.len() == PENDING_KEEP {
                    self.pending.pop_front();
                }
                self.pending.push_back((*s, *meta));
                None
            }
            Lookup::Never => None,
        }
    }

    /// A truth sample arrived at `rx`: errors of the waiting states it
    /// completes, oldest first.
    pub fn on_truth(
        &mut self,
        t: &TruthState,
        meta: &PacketMeta,
        rx: Duration,
    ) -> Vec<NavErrorView> {
        let sample = TruthSample::new(t, meta.tick);
        if self
            .truths
            .back()
            .is_some_and(|b| b.tick > meta.tick.saturating_add(RESTART_TICKS))
        {
            self.truths.clear();
            self.pending.clear();
        }
        // Keep sorted by tick; replace a repeated tick.
        let at = self.truths.partition_point(|x| x.tick < meta.tick);
        match self.truths.get_mut(at) {
            Some(x) if x.tick == meta.tick => *x = sample,
            _ => self.truths.insert(at, sample),
        }
        while self.truths.len() > TRUTH_KEEP {
            self.truths.pop_front();
        }
        let mut out = Vec::new();
        let pending = std::mem::take(&mut self.pending);
        for (s, m) in pending {
            match self.lookup(m.tick) {
                Lookup::Found(t, off) => out.push(view(&s, &m, rx, &t, off)),
                Lookup::Later => self.pending.push_back((s, m)),
                Lookup::Never => {}
            }
        }
        out
    }

    fn lookup(&self, tick: u64) -> Lookup {
        let (Some(first), Some(last)) = (self.truths.front(), self.truths.back()) else {
            return Lookup::Later;
        };
        if tick > last.tick {
            // A state far ahead of all truth (sim restarted, or truth late
            // by more than the window) waits; the pending cap bounds it.
            return Lookup::Later;
        }
        if tick < first.tick {
            return Lookup::Never;
        }
        let i = self.truths.partition_point(|x| x.tick < tick);
        let b = self.truths[i];
        if b.tick == tick {
            return Lookup::Found(b, 0);
        }
        let a = self.truths[i - 1];
        if b.tick - a.tick > MAX_GAP_TICKS {
            return Lookup::Never;
        }
        let f = (tick - a.tick) as f64 / (b.tick - a.tick) as f64;
        let lerp3 = |x: [f64; 3], y: [f64; 3]| std::array::from_fn(|k| x[k] + f * (y[k] - x[k]));
        let off = (tick - a.tick).min(b.tick - tick);
        Lookup::Found(
            TruthSample {
                tick,
                position_m: lerp3(a.position_m, b.position_m),
                velocity_mps: lerp3(a.velocity_mps, b.velocity_mps),
                q: nlerp(a.q, b.q, f),
            },
            off,
        )
    }
}

fn sigma(v: [f32; 3]) -> [Option<f32>; 3] {
    v.map(|s| (s.is_finite() && s > 0.0).then_some(s))
}

fn view(
    s: &TelemetryState,
    meta: &PacketMeta,
    rx: Duration,
    t: &TruthSample,
    offset: u64,
) -> NavErrorView {
    let q_est = s.attitude_est_q.map(f64::from);
    NavErrorView {
        header: Header::new(meta, rx),
        nav_status: s.nav_status.to_string(),
        mode: s.mode.to_string(),
        position_m: std::array::from_fn(|k| f64::from(s.position_est_m[k]) - t.position_m[k]),
        velocity_mps: std::array::from_fn(|k| f64::from(s.velocity_est_mps[k]) - t.velocity_mps[k]),
        attitude_rad: attitude_error(q_est, t.q),
        position_sigma_m: sigma(s.position_sigma_m),
        velocity_sigma_mps: sigma(s.velocity_sigma_mps),
        attitude_sigma_rad: sigma(s.attitude_sigma_rad),
        truth_offset_ticks: offset,
    }
}

fn normalize(q: [f64; 4]) -> [f64; 4] {
    let n = q.iter().map(|v| v * v).sum::<f64>().sqrt();
    if n > f64::EPSILON && n.is_finite() {
        q.map(|v| v / n)
    } else {
        [1.0, 0.0, 0.0, 0.0]
    }
}

fn nlerp(a: [f64; 4], b: [f64; 4], f: f64) -> [f64; 4] {
    let dot: f64 = (0..4).map(|k| a[k] * b[k]).sum();
    let s = if dot < 0.0 { -1.0 } else { 1.0 };
    normalize(std::array::from_fn(|k| a[k] + f * (s * b[k] - a[k])))
}

fn mul(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let [aw, ax, ay, az] = a;
    let [bw, bx, by, bz] = b;
    [
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    ]
}

/// `Log(q_true⁻¹ ⊗ q_est)`: the rotation vector, in body axes, that takes
/// the true attitude to the estimate.
pub fn attitude_error(q_est: [f64; 4], q_true: [f64; 4]) -> [f64; 3] {
    let t = normalize(q_true);
    let e = normalize(q_est);
    let mut d = mul([t[0], -t[1], -t[2], -t[3]], e);
    if d[0] < 0.0 {
        d = d.map(|v| -v);
    }
    let v = [d[1], d[2], d[3]];
    let n = v.iter().map(|x| x * x).sum::<f64>().sqrt();
    if n < 1e-12 {
        return v.map(|x| 2.0 * x);
    }
    let angle = 2.0 * n.atan2(d[0]);
    v.map(|x| x * angle / n)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hs_msgs::NavStatus;

    fn meta(tick: u64) -> PacketMeta {
        PacketMeta {
            seq_count: 0,
            tick,
            met_us: tick * 1000,
        }
    }

    fn truth(x: f64, vx: f64) -> TruthState {
        TruthState {
            position_m: [x, 2.0, 10.0],
            velocity_mps: [vx, 0.0, -1.0],
            attitude_q: [1.0, 0.0, 0.0, 0.0],
            ..Default::default()
        }
    }

    fn state(x: f32, sigma: f32) -> TelemetryState {
        TelemetryState {
            nav_status: NavStatus::Nominal.into(),
            position_est_m: [x, 2.0, 10.5],
            velocity_est_mps: [0.0, 0.0, -1.0],
            attitude_est_q: [1.0, 0.0, 0.0, 0.0],
            position_sigma_m: [sigma; 3],
            ..Default::default()
        }
    }

    const RX: Duration = Duration::ZERO;

    #[test]
    fn exact_pair_either_order() {
        let mut t = NavErrorTracker::new();
        // Truth first.
        assert!(t.on_truth(&truth(1.0, 0.0), &meta(20), RX).is_empty());
        let e = t.on_state(&state(1.25, 0.5), &meta(20), RX).unwrap();
        assert_eq!(e.position_m, [0.25, 0.0, 0.5]);
        assert_eq!(e.position_sigma_m, [Some(0.5); 3]);
        assert_eq!(e.truth_offset_ticks, 0);
        assert_eq!(e.nav_status, "NOMINAL");
        // State first: it waits for its truth.
        assert!(t.on_state(&state(2.0, 0.5), &meta(40), RX).is_none());
        let e = t.on_truth(&truth(1.0, 0.0), &meta(40), RX);
        assert_eq!(e.len(), 1);
        assert_eq!(e[0].header.tick, 40);
        assert_eq!(e[0].position_m[0], 1.0);
    }

    #[test]
    fn interpolates_between_bracketing_truth() {
        let mut t = NavErrorTracker::new();
        t.on_truth(&truth(0.0, 0.0), &meta(100), RX);
        t.on_truth(&truth(2.0, 4.0), &meta(120), RX);
        let e = t.on_state(&state(1.0, 0.0), &meta(110), RX).unwrap();
        assert!(e.position_m[0].abs() < 1e-9);
        assert!((e.velocity_mps[0] + 2.0).abs() < 1e-9);
        assert_eq!(e.truth_offset_ticks, 10);
        // Sigma 0 is "not provided".
        assert_eq!(e.position_sigma_m, [None; 3]);
    }

    #[test]
    fn no_pair_across_a_truth_gap_or_before_the_window() {
        let mut t = NavErrorTracker::new();
        t.on_truth(&truth(0.0, 0.0), &meta(1000), RX);
        t.on_truth(&truth(0.0, 0.0), &meta(1500), RX);
        assert!(t.on_state(&state(0.0, 0.1), &meta(1200), RX).is_none());
        assert!(t.on_state(&state(0.0, 0.1), &meta(500), RX).is_none());
        assert!(t.pending.is_empty());
    }

    #[test]
    fn without_truth_nothing_is_produced_and_memory_is_bounded() {
        let mut t = NavErrorTracker::new();
        for k in 0..1000 {
            assert!(t.on_state(&state(0.0, 0.1), &meta(k * 20), RX).is_none());
        }
        assert_eq!(t.pending.len(), PENDING_KEEP);
        // Truth starts: the waiting states it covers are produced once.
        let e = t.on_truth(&truth(0.0, 0.0), &meta(999 * 20), RX);
        assert_eq!(e.len(), 1);
        assert!(t.pending.is_empty());
    }

    #[test]
    fn sim_restart_starts_over() {
        let mut t = NavErrorTracker::new();
        t.on_truth(&truth(0.0, 0.0), &meta(50_000), RX);
        t.on_truth(&truth(5.0, 0.0), &meta(20), RX);
        let e = t.on_state(&state(5.0, 0.1), &meta(20), RX).unwrap();
        assert_eq!(e.position_m[0], 0.0);
    }

    #[test]
    fn attitude_error_is_estimate_relative_to_truth_in_body_axes() {
        let rot = |axis: [f64; 3], a: f64| {
            let (s, c) = (a / 2.0).sin_cos();
            [c, axis[0] * s, axis[1] * s, axis[2] * s]
        };
        // Same attitude: zero.
        let q = rot([0.6, 0.8, 0.0], 0.3);
        assert!(attitude_error(q, q).iter().all(|v| v.abs() < 1e-12));
        // Truth yawed 90 degrees, estimate a further 0.01 rad about body x:
        // the error is about body x, not world x.
        let t = rot([0.0, 0.0, 1.0], std::f64::consts::FRAC_PI_2);
        let e = mul(t, rot([1.0, 0.0, 0.0], 0.01));
        let d = attitude_error(e, t);
        assert!((d[0] - 0.01).abs() < 1e-12 && d[1].abs() < 1e-12 && d[2].abs() < 1e-12);
        // Sign: estimate behind truth gives a negative error; q and -q agree.
        let d = attitude_error(t, mul(t, rot([0.0, 0.0, 1.0], 0.2)));
        assert!((d[2] + 0.2).abs() < 1e-12);
        let neg = t.map(|v| -v);
        let d2 = attitude_error(neg, mul(t, rot([0.0, 0.0, 1.0], 0.2)));
        assert!((d2[2] + 0.2).abs() < 1e-12);
    }
}
