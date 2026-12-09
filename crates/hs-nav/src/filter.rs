//! The filter of docs/nav.md sections 3 to 7, step by step in the order the
//! specification gives. Section numbers in the comments refer to it.
//!
//! The per-frame step ([`NavFilter::step`]) works on fixed-size arrays only:
//! no allocation, no `unsafe`, and no panic on any input. Integer counters
//! saturate or wrap instead of overflowing, and non-finite or out-of-order
//! input takes the paths of sections 3.1, 4.2 and 4.3.

// Index loops mirror the subscripts of docs/nav.md.
#![allow(clippy::needless_range_loop)]

use hs_msgs::{NavStatus, PacketMeta, SensorFrame};
use hs_sensorlog::{NavRecord, COVARIANCE_ENTRIES, NAV_COUNTS, STATE_NUMBERS};
use serde::Deserialize;

use crate::linalg::{
    backward, cholesky, cross, dot, forward, identity, matvec, mul, mul_t, norm3, skew, sym,
    transpose, Mat, Mat3, Vec3,
};
use crate::quat::{self, Quat};
use crate::Params;

/// Number of error states (section 2).
pub const N: usize = 19;
/// Error-state offsets (section 2).
const P: usize = 0;
const V: usize = 3;
const TH: usize = 6;
pub(crate) const BA: usize = 9;
pub(crate) const BG: usize = 12;
pub(crate) const BP: usize = 15;
pub(crate) const BH: usize = 18;

/// The 19 × 19 error-state covariance.
pub type Cov = Mat<N, N>;

/// Counter indices of `NavRecord.counts` (section 6.4).
pub mod count {
    /// A GNSS position update is applied.
    pub const GNSS_POS_ACCEPTED: usize = 0;
    /// A GNSS position update fails its gate or its factorization.
    pub const GNSS_POS_REJECTED: usize = 1;
    /// A GNSS velocity update is applied.
    pub const GNSS_VEL_ACCEPTED: usize = 2;
    /// A GNSS velocity update fails its gate or its factorization.
    pub const GNSS_VEL_REJECTED: usize = 3;
    /// An altimeter update is applied.
    pub const ALTIMETER_ACCEPTED: usize = 4;
    /// An altimeter update fails its gate or its factorization.
    pub const ALTIMETER_REJECTED: usize = 5;
    /// A GNSS fix is late or replaced.
    pub const GNSS_LATE: usize = 6;
    /// An altimeter sample is late or replaced.
    pub const ALTIMETER_LATE: usize = 7;
    /// A zero-velocity update is applied.
    pub const ZUPT_ACCEPTED: usize = 8;
    /// A zero-velocity update fails its gate or its factorization.
    pub const ZUPT_REJECTED: usize = 9;
    /// A GNSS reset is applied (section 7.4).
    pub const NAV_RESETS: usize = 10;
    /// Names, in index order.
    pub const NAMES: [&str; super::NAV_COUNTS] = [
        "gnss_pos_accepted",
        "gnss_pos_rejected",
        "gnss_vel_accepted",
        "gnss_vel_rejected",
        "altimeter_accepted",
        "altimeter_rejected",
        "gnss_late",
        "altimeter_late",
        "zupt_accepted",
        "zupt_rejected",
        "nav_resets",
    ];
}

/// Largest `fusion.lag_frames` the filter accepts (docs/nav.md section 9.2).
pub const MAX_LAG_FRAMES: u32 = 64;
/// Largest `alignment.frames` the filter accepts (docs/nav.md section 9.2).
pub const MAX_ALIGNMENT_FRAMES: u32 = 10_000;
/// The epoch buffer holds at most `L + 1` epochs, just before the oldest is
/// fused (section 4.1).
const BUFFER_CAPACITY: usize = MAX_LAG_FRAMES as usize + 1;

/// The `SensorFrame` fields the filter reads (docs/nav.md section 11.1 uses
/// the same names), plus the packet's `tick` and `met_us`.
#[derive(Debug, Clone, Copy, PartialEq, Default, Deserialize)]
#[serde(deny_unknown_fields)]
#[allow(missing_docs)]
pub struct Frame {
    pub tick: u64,
    pub met_us: u64,
    pub imu_valid: bool,
    pub imu_specific_force_mps2: Vec3,
    pub imu_angular_rate_radps: Vec3,
    pub gnss_position_m: Vec3,
    pub gnss_velocity_mps: Vec3,
    pub gnss_valid: bool,
    pub gnss_fix_count: u32,
    pub gnss_time_met_us: u64,
    pub altimeter_range_m: f64,
    pub altimeter_valid: bool,
    pub altimeter_count: u32,
    pub altimeter_time_met_us: u64,
}

impl Frame {
    /// The filter's view of a decoded `SensorFrame` packet: unit A of each
    /// kind (measurement management off, docs/nav.md section 12).
    pub fn from_packet(meta: &PacketMeta, f: &SensorFrame) -> Self {
        Self::from_packet_unit(meta, f, 0)
    }

    /// The `SensorFrame` whose units A, B and C of each kind all carry this
    /// frame's sample (the stage-3 sim stub's layout); no leg contact, no
    /// engine or gimbal readings, IMU counts zero.
    pub fn to_packet(&self) -> SensorFrame {
        let v9 = |a: &Vec3| {
            let mut out = [0.0; 9];
            for chunk in out.chunks_exact_mut(3) {
                chunk.copy_from_slice(a);
            }
            out
        };
        SensorFrame {
            imu_specific_force_mps2: v9(&self.imu_specific_force_mps2),
            imu_angular_rate_radps: v9(&self.imu_angular_rate_radps),
            imu_valid: [self.imu_valid; 3],
            gnss_position_m: v9(&self.gnss_position_m),
            gnss_velocity_mps: v9(&self.gnss_velocity_mps),
            gnss_valid: [self.gnss_valid; 3],
            gnss_fix_count: [self.gnss_fix_count; 3],
            gnss_time_met_us: [self.gnss_time_met_us; 3],
            altimeter_range_m: [self.altimeter_range_m; 3],
            altimeter_valid: [self.altimeter_valid; 3],
            altimeter_count: [self.altimeter_count; 3],
            altimeter_time_met_us: [self.altimeter_time_met_us; 3],
            ..SensorFrame::default()
        }
    }

    /// The single-unit view of unit `u` (0 = A) of each kind.
    pub fn from_packet_unit(meta: &PacketMeta, f: &SensorFrame, u: usize) -> Self {
        let v3 = |a: &[f64; 9]| [a[3 * u], a[3 * u + 1], a[3 * u + 2]];
        Self {
            tick: meta.tick,
            met_us: meta.met_us,
            imu_valid: f.imu_valid[u],
            imu_specific_force_mps2: v3(&f.imu_specific_force_mps2),
            imu_angular_rate_radps: v3(&f.imu_angular_rate_radps),
            gnss_position_m: v3(&f.gnss_position_m),
            gnss_velocity_mps: v3(&f.gnss_velocity_mps),
            gnss_valid: f.gnss_valid[u],
            gnss_fix_count: f.gnss_fix_count[u],
            gnss_time_met_us: f.gnss_time_met_us[u],
            altimeter_range_m: f.altimeter_range_m[u],
            altimeter_valid: f.altimeter_valid[u],
            altimeter_count: f.altimeter_count[u],
            altimeter_time_met_us: f.altimeter_time_met_us[u],
        }
    }
}

/// The nominal state (section 2).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct State {
    /// CoM position, world [m].
    pub p: Vec3,
    /// CoM velocity, world [m/s].
    pub v: Vec3,
    /// Attitude, body to world, `(w, x, y, z)`.
    pub q: Quat,
    /// Accelerometer bias, body [m/s²].
    pub ba: Vec3,
    /// Gyro bias, body [rad/s].
    pub bg: Vec3,
    /// GNSS position bias, world [m].
    pub bp: Vec3,
    /// Altimeter range bias [m].
    pub bh: f64,
}

impl State {
    /// The 20 numbers in the order of `NavRecord.state`.
    pub fn to_array(&self) -> [f64; STATE_NUMBERS] {
        let mut a = [0.0; STATE_NUMBERS];
        a[0..3].copy_from_slice(&self.p);
        a[3..6].copy_from_slice(&self.v);
        a[6..10].copy_from_slice(&self.q);
        a[10..13].copy_from_slice(&self.ba);
        a[13..16].copy_from_slice(&self.bg);
        a[16..19].copy_from_slice(&self.bp);
        a[19] = self.bh;
        a
    }
}

/// Why [`NavFilter::new`] refused its parameters.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ParamError(pub String);

impl std::fmt::Display for ParamError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for ParamError {}

fn all_finite<const K: usize>(a: &[f64; K]) -> bool {
    a.iter().all(|e| e.is_finite())
}

/// `Δt(t₁, t₀)` of section 1: the integer subtraction (exact), its
/// conversion to binary64, then one multiplication by 1e-6.
pub fn interval_s(t1_us: u64, t0_us: u64) -> f64 {
    (i128::from(t1_us) - i128::from(t0_us)) as f64 * 1e-6
}

// ---------------------------------------------------------------------------
// Propagation (section 3)
// ---------------------------------------------------------------------------

/// What the mechanization hands to the transition matrix.
struct Mechanized {
    x: State,
    rb: Mat3,
    f: Vec3,
    dq: Quat,
}

/// Section 3.1, steps 1 to 8.
fn mechanize(x: &State, f_meas: &Vec3, w_meas: &Vec3, dt: f64, g0: f64) -> Mechanized {
    let f = [
        f_meas[0] - x.ba[0],
        f_meas[1] - x.ba[1],
        f_meas[2] - x.ba[2],
    ];
    let w = [
        w_meas[0] - x.bg[0],
        w_meas[1] - x.bg[1],
        w_meas[2] - x.bg[2],
    ];
    let dq = quat::exp(&[w[0] * dt, w[1] * dt, w[2] * dt]);
    let q1 = quat::normalize(&quat::mul(&x.q, &dq));
    let r0 = quat::rot(&x.q);
    let r1 = quat::rot(&q1);
    let mut rb = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            rb[i][j] = 0.5 * (r0[i][j] + r1[i][j]);
        }
    }
    let mut a = matvec(&rb, &f);
    a[2] -= g0;
    let mut p1 = [0.0; 3];
    let mut v1 = [0.0; 3];
    for i in 0..3 {
        p1[i] = (x.p[i] + x.v[i] * dt) + ((0.5 * a[i]) * dt) * dt;
        v1[i] = x.v[i] + a[i] * dt;
    }
    Mechanized {
        x: State {
            p: p1,
            v: v1,
            q: q1,
            ba: x.ba,
            bg: x.bg,
            bp: x.bp,
            bh: x.bh,
        },
        rb,
        f,
        dq,
    }
}

/// The error-state transition `F` (section 3.3).
fn transition(rb: &Mat3, f: &Vec3, dq: &Quat, dt: f64) -> Cov {
    let mut fm = identity::<N>();
    for i in 0..3 {
        fm[P + i][V + i] = dt;
    }
    let rf = mul(rb, &skew(f));
    let rdq_t = transpose(&quat::rot(dq));
    for i in 0..3 {
        for j in 0..3 {
            fm[V + i][TH + j] = -rf[i][j] * dt;
            fm[V + i][BA + j] = -rb[i][j] * dt;
            fm[TH + i][TH + j] = rdq_t[i][j];
        }
        fm[TH + i][BG + i] = -dt;
    }
    fm
}

/// The diagonal of `Q` (section 3.4).
fn process_noise(p: &Params, dt: f64) -> [f64; N] {
    let mut qd = [0.0; N];
    let na = p.accel_noise_density_mps2_rthz;
    let ng = p.gyro_noise_density_radps_rthz;
    let sa = p.accel_bias_random_walk_mps2_rts;
    let sg = p.gyro_bias_random_walk_radps_rts;
    let sp = p.gnss_bias_random_walk_m_rts;
    let sh = p.altimeter_bias_random_walk_m_rts;
    for i in 0..3 {
        qd[V + i] = (na * na) * dt;
        qd[TH + i] = (ng * ng) * dt;
        qd[BA + i] = (sa * sa) * dt;
        qd[BG + i] = (sg * sg) * dt;
        qd[BP + i] = (sp * sp) * dt;
    }
    qd[BH] = (sh * sh) * dt;
    qd
}

/// One propagation step of state and covariance (sections 3.1 to 3.5).
pub(crate) fn propagate(
    params: &Params,
    x: &State,
    cov: &Cov,
    f: &Vec3,
    w: &Vec3,
    dt: f64,
) -> (State, Cov) {
    let m = mechanize(x, f, w, dt, params.g0_mps2);
    let fm = transition(&m.rb, &m.f, &m.dq, dt);
    let mut c = mul_t(&mul(&fm, cov), &fm);
    let qd = process_noise(params, dt);
    for i in 0..N {
        c[i][i] += qd[i];
    }
    (m.x, sym(&c))
}

// ---------------------------------------------------------------------------
// Measurement models (section 5)
// ---------------------------------------------------------------------------

/// GNSS position (section 5.1): the antenna position plus the receiver's
/// bias, `h` and `H`.
pub(crate) fn h_gnss_position(params: &Params, x: &State) -> (Vec3, Mat<3, N>) {
    let r = quat::rot(&x.q);
    let ra = params.gnss_antenna_body_m;
    let rr = matvec(&r, &ra);
    let h = [
        (x.p[0] + rr[0]) + x.bp[0],
        (x.p[1] + rr[1]) + x.bp[1],
        (x.p[2] + rr[2]) + x.bp[2],
    ];
    let mut hm = [[0.0; N]; 3];
    let rs = mul(&r, &skew(&ra));
    for i in 0..3 {
        hm[i][P + i] = 1.0;
        hm[i][BP + i] = 1.0;
        for j in 0..3 {
            hm[i][TH + j] = -rs[i][j];
        }
    }
    (h, hm)
}

/// Velocity of the body point `arm` (body frame, relative to the CoM):
/// `h = v + R (ω × arm)` and `H`, with `ω = w_meas − b_g` and `w_meas` the
/// fused epoch's angular rate (after the hold rule). Sections 5.2 and 5.4.
fn h_point_velocity(x: &State, w_meas: &Vec3, arm: &Vec3) -> (Vec3, Mat<3, N>) {
    let r = quat::rot(&x.q);
    let w = [
        w_meas[0] - x.bg[0],
        w_meas[1] - x.bg[1],
        w_meas[2] - x.bg[2],
    ];
    let wxr = cross(&w, arm);
    let rw = matvec(&r, &wxr);
    let h = [x.v[0] + rw[0], x.v[1] + rw[1], x.v[2] + rw[2]];
    let mut hm = [[0.0; N]; 3];
    let a = mul(&r, &skew(&wxr));
    let b = mul(&r, &skew(arm));
    for i in 0..3 {
        hm[i][V + i] = 1.0;
        for j in 0..3 {
            hm[i][TH + j] = -a[i][j];
            hm[i][BG + j] = b[i][j];
        }
    }
    (h, hm)
}

/// GNSS velocity (section 5.2): the antenna velocity.
fn h_gnss_velocity(params: &Params, x: &State, w_meas: &Vec3) -> (Vec3, Mat<3, N>) {
    h_point_velocity(x, w_meas, &params.gnss_antenna_body_m)
}

/// `r_b`: the base center relative to the CoM, body frame (section 5.4).
fn base_arm(params: &Params) -> Vec3 {
    [0.0, 0.0, -params.com_height_above_base_m]
}

/// ZUPT (section 5.4): the velocity of the base center.
fn h_zupt(params: &Params, x: &State, w_meas: &Vec3) -> (Vec3, Mat<3, N>) {
    h_point_velocity(x, w_meas, &base_arm(params))
}

/// Laser altimeter (section 5.3): the slant range `s` plus the altimeter's
/// bias, `h`, `H` and `c = R₃₃`.
pub(crate) fn h_altimeter(params: &Params, x: &State) -> (f64, Mat<1, N>, f64) {
    let r = quat::rot(&x.q);
    let rm = params.altimeter_mount_body_m;
    let c = r[2][2];
    let rho = r[2];
    let s = (x.p[2] + dot(&rho, &rm)) / c;
    let mut hm = [[0.0; N]; 1];
    hm[0][P + 2] = 1.0 / c;
    let jt = cross(&rho, &[-rm[0], -rm[1], s - rm[2]]);
    for j in 0..3 {
        hm[0][TH + j] = jt[j] / c;
    }
    hm[0][BH] = 1.0;
    (s + x.bh, hm, c)
}

/// Height of the base center above z = 0 (section 5.4).
fn base_height_m(params: &Params, x: &State) -> f64 {
    x.p[2] - quat::rot(&x.q)[2][2] * params.com_height_above_base_m
}

// ---------------------------------------------------------------------------
// Measurement update (section 6)
// ---------------------------------------------------------------------------

/// The gated Joseph-form update with injection and reset (sections 6.1 to
/// 6.3). Returns whether the measurement was accepted, and its `d²` once the
/// factorization succeeded (the innovation statistic the monitors of section
/// 12.8 average); `x` and `cov` change only if it was accepted.
#[allow(clippy::neg_cmp_op_on_partial_ord)] // `!(d2 <= gate)` also rejects NaN
fn update<const M: usize>(
    x: &mut State,
    cov: &mut Cov,
    z: &[f64; M],
    h: &[f64; M],
    hm: &Mat<M, N>,
    r: &[f64; M],
    gate: f64,
) -> (bool, Option<f64>) {
    // 6.1: innovation, its covariance and the gate.
    let mut y = [0.0; M];
    for i in 0..M {
        y[i] = z[i] - h[i];
    }
    let u: Mat<N, M> = mul_t(cov, hm);
    let mut s: Mat<M, M> = mul(hm, &u);
    for i in 0..M {
        s[i][i] += r[i];
    }
    let Some(l) = cholesky(&s) else {
        return (false, None);
    };
    let w = forward(&l, &y);
    let mut d2 = 0.0;
    for i in 0..M {
        d2 += w[i] * w[i];
    }
    if !(d2 <= gate) {
        return (false, Some(d2));
    }
    // 6.2: gain row by row, correction, Joseph form.
    let mut k: Mat<N, M> = [[0.0; M]; N];
    for row in 0..N {
        k[row] = backward(&l, &forward(&l, &u[row]));
    }
    let dx = matvec(&k, &y);
    let kh = mul(&k, hm);
    let mut a = [[0.0; N]; N];
    for i in 0..N {
        for j in 0..N {
            a[i][j] = (if i == j { 1.0 } else { 0.0 }) - kh[i][j];
        }
    }
    let mut c1 = mul_t(&mul(&a, cov), &a);
    for i in 0..N {
        for j in 0..N {
            let mut b = 0.0;
            for l in 0..M {
                b += (k[i][l] * r[l]) * k[j][l];
            }
            c1[i][j] += b;
        }
    }
    let c1 = sym(&c1);
    // 6.3: injection and reset.
    inject(x, &dx);
    let hs = skew(&[0.5 * dx[TH], 0.5 * dx[TH + 1], 0.5 * dx[TH + 2]]);
    let mut g = identity::<N>();
    for i in 0..3 {
        for j in 0..3 {
            g[TH + i][TH + j] -= hs[i][j];
        }
    }
    *cov = sym(&mul_t(&mul(&g, &c1), &g));
    (true, Some(d2))
}

/// Error injection (section 6.3, steps 1 and 2).
fn inject(x: &mut State, dx: &[f64; N]) {
    for i in 0..3 {
        x.p[i] += dx[P + i];
        x.v[i] += dx[V + i];
        x.ba[i] += dx[BA + i];
        x.bg[i] += dx[BG + i];
        x.bp[i] += dx[BP + i];
    }
    x.bh += dx[BH];
    let dq = quat::exp(&[dx[TH], dx[TH + 1], dx[TH + 2]]);
    x.q = quat::normalize(&quat::mul(&x.q, &dq));
}

// ---------------------------------------------------------------------------
// Epoch buffer (section 4.1)
// ---------------------------------------------------------------------------

/// A GNSS fix attached to an epoch.
#[derive(Debug, Clone, Copy, PartialEq)]
struct Gnss {
    time_us: u64,
    position: Vec3,
    velocity: Vec3,
}

/// One buffered epoch (section 4.1).
#[derive(Debug, Clone, Copy, PartialEq)]
struct Epoch {
    met_us: u64,
    imu_f: Vec3,
    imu_w: Vec3,
    held: bool,
    zupt: bool,
    gnss: Option<Gnss>,
    altimeter: Option<f64>,
}

const EMPTY_EPOCH: Epoch = Epoch {
    met_us: 0,
    imu_f: [0.0; 3],
    imu_w: [0.0; 3],
    held: false,
    zupt: false,
    gnss: None,
    altimeter: None,
};

/// A FIFO of epochs in a fixed array (no allocation).
#[derive(Debug, Clone)]
struct EpochBuffer {
    epochs: [Epoch; BUFFER_CAPACITY],
    start: usize,
    len: usize,
}

impl EpochBuffer {
    const fn new() -> Self {
        Self {
            epochs: [EMPTY_EPOCH; BUFFER_CAPACITY],
            start: 0,
            len: 0,
        }
    }

    fn len(&self) -> usize {
        self.len
    }

    fn slot(&self, i: usize) -> usize {
        (self.start + i) % BUFFER_CAPACITY
    }

    /// Appends the newest epoch. The filter fuses down to `L ≤ 64` epochs
    /// after every append, so the buffer is never full here; if it were, the
    /// oldest epoch would be overwritten rather than panicking.
    fn push(&mut self, e: Epoch) {
        let at = self.slot(self.len);
        self.epochs[at] = e;
        if self.len < BUFFER_CAPACITY {
            self.len += 1;
        } else {
            self.start = self.slot(1);
        }
    }

    fn pop_front(&mut self) -> Option<Epoch> {
        if self.len == 0 {
            return None;
        }
        let e = self.epochs[self.start];
        self.start = self.slot(1);
        self.len -= 1;
        Some(e)
    }

    fn iter(&self) -> impl Iterator<Item = &Epoch> + '_ {
        (0..self.len).map(move |i| &self.epochs[self.slot(i)])
    }

    fn find_mut(&mut self, met_us: u64) -> Option<&mut Epoch> {
        let at = (0..self.len)
            .map(|i| self.slot(i))
            .find(|&s| self.epochs[s].met_us == met_us)?;
        Some(&mut self.epochs[at])
    }

    fn any_held(&self) -> bool {
        self.iter().any(|e| e.held)
    }
}

// ---------------------------------------------------------------------------
// Innovation statistics (for the monitors of section 12.8)
// ---------------------------------------------------------------------------

/// The measurement of a gated update whose `d²` the monitors average.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum NisKind {
    /// A GNSS position update (section 5.1).
    GnssPosition,
    /// An altimeter update (section 5.3).
    Altimeter,
}

/// The `d²` of one frame's gated updates, in order, in a fixed array: one
/// frame fuses at most one epoch (section 4.2), so at most one of each; the
/// capacity covers a whole buffer anyway, and a further entry is dropped
/// rather than panicking.
#[derive(Debug, Clone)]
struct NisTrace {
    entries: [(NisKind, f64); 2 * BUFFER_CAPACITY],
    len: usize,
}

impl NisTrace {
    const fn new() -> Self {
        Self {
            entries: [(NisKind::GnssPosition, 0.0); 2 * BUFFER_CAPACITY],
            len: 0,
        }
    }

    fn clear(&mut self) {
        self.len = 0;
    }

    /// Records `d²` if the factorization succeeded (section 12.8: every
    /// gated update, accepted or not).
    fn push(&mut self, kind: NisKind, d2: Option<f64>) {
        if let Some(d2) = d2 {
            // At most one GNSS and one altimeter update per frame (section 4.2).
            debug_assert!(self.len < 2, "more than two gated updates in one frame");
            if self.len < self.entries.len() {
                self.entries[self.len] = (kind, d2);
                self.len += 1;
            }
        }
    }
}

// ---------------------------------------------------------------------------
// The filter (sections 4 and 7)
// ---------------------------------------------------------------------------

/// The navigation filter of docs/nav.md: one [`step`](Self::step) per
/// `SensorFrame`, in arrival order.
#[derive(Debug, Clone)]
pub struct NavFilter {
    params: Params,
    /// `cos(altimeter.max_tilt_rad)` (section 5.3).
    cos_max_tilt: f64,
    /// `us(fusion.gnss_outage_degraded_s)` (section 7.3).
    outage_degraded_us: u64,
    status: NavStatus,
    // Alignment (section 7.1).
    align_sum: Vec3,
    align_n: u32,
    // Fused state (section 4.1); meaningful once `initialized`.
    initialized: bool,
    x: State,
    cov: Cov,
    fused_met_us: u64,
    init_met_us: u64,
    last_pos_time_us: u64,
    last_imu: (Vec3, Vec3),
    buffer: EpochBuffer,
    counts: [u32; NAV_COUNTS],
    prev_gnss_count: u32,
    prev_alt_count: u32,
    prev_met_us: Option<u64>,
    /// Consecutive stationary frames (section 5.4).
    still_run: u32,
    /// Consecutive frames without a usable IMU sample (section 3.1).
    imu_hold: u32,
    // Divergence detection and recovery (section 7.4).
    invalid: bool,
    confirm: Option<u32>,
    /// Consecutive GNSS position rejections.
    reject_run: u32,
    /// Consecutive altimeter rejections while valid.
    alt_reject_run: u32,
    /// The record of the newest frame (section 10.2).
    record: NavRecord,
    /// The `d²` of the gated GNSS position and altimeter updates of the
    /// newest processed frame, in order (section 12.8 reads them).
    nis: NisTrace,
}

impl NavFilter {
    /// A filter with these parameters, uninitialized. Refuses a lag or an
    /// alignment length outside docs/nav.md section 9.2 (the bounds the
    /// fixed-size buffers rely on); the other checks of section 9.2 belong to
    /// the configuration readers (`hs_navcfg`).
    pub fn new(params: Params) -> Result<Self, ParamError> {
        if !(1..=MAX_LAG_FRAMES).contains(&params.lag_frames) {
            return Err(ParamError(format!(
                "lag_frames = {} is outside [1, {MAX_LAG_FRAMES}]",
                params.lag_frames
            )));
        }
        if !(1..=MAX_ALIGNMENT_FRAMES).contains(&params.alignment_frames) {
            return Err(ParamError(format!(
                "alignment_frames = {} is outside [1, {MAX_ALIGNMENT_FRAMES}]",
                params.alignment_frames
            )));
        }
        Ok(Self {
            cos_max_tilt: params.altimeter_max_tilt_rad.cos(),
            outage_degraded_us: hs_navcfg::seconds_to_us(params.gnss_outage_degraded_s),
            params,
            status: NavStatus::Uninitialized,
            align_sum: [0.0; 3],
            align_n: 0,
            initialized: false,
            x: State::default(),
            cov: [[0.0; N]; N],
            fused_met_us: 0,
            init_met_us: 0,
            last_pos_time_us: 0,
            last_imu: ([0.0; 3], [0.0; 3]),
            buffer: EpochBuffer::new(),
            counts: [0; NAV_COUNTS],
            prev_gnss_count: 0,
            prev_alt_count: 0,
            prev_met_us: None,
            still_run: 0,
            imu_hold: 0,
            invalid: false,
            confirm: None,
            reject_run: 0,
            alt_reject_run: 0,
            record: NavRecord::default(),
            nis: NisTrace::new(),
        })
    }

    /// The parameters.
    pub fn params(&self) -> &Params {
        &self.params
    }

    /// The current `nav_status`.
    pub fn status(&self) -> NavStatus {
        self.status
    }

    /// The counters of section 6.4.
    pub fn counts(&self) -> &[u32; NAV_COUNTS] {
        &self.counts
    }

    /// The fused state and covariance at `fused_met_us`, once initialized.
    pub fn fused(&self) -> Option<(&State, &Cov, u64)> {
        self.initialized
            .then_some((&self.x, &self.cov, self.fused_met_us))
    }

    /// The record of the last frame (section 10.2).
    pub fn record(&self) -> &NavRecord {
        &self.record
    }

    /// `met_us` of the last processed frame (section 4.2), if any.
    pub fn prev_met_us(&self) -> Option<u64> {
        self.prev_met_us
    }

    /// Consecutive stationary frames (section 5.4).
    pub fn still_run(&self) -> u32 {
        self.still_run
    }

    /// The `d²` of the newest processed frame's gated GNSS position and
    /// altimeter updates, in order (section 12.8).
    pub(crate) fn frame_nis(&self) -> &[(NisKind, f64)] {
        &self.nis.entries[..self.nis.len]
    }

    /// The buffered epochs, oldest first: `(met_us, f, ω)` (section 4.1).
    pub(crate) fn buffered(&self) -> impl Iterator<Item = (u64, &Vec3, &Vec3)> + '_ {
        self.buffer.iter().map(|e| (e.met_us, &e.imu_f, &e.imu_w))
    }

    /// The last usable IMU sample (section 3.1).
    pub(crate) fn last_imu(&self) -> &(Vec3, Vec3) {
        &self.last_imu
    }

    /// The fused-epoch covariance, once initialized (section 12.7 widens it).
    pub(crate) fn fused_cov_mut(&mut self) -> Option<&mut Cov> {
        self.initialized.then_some(&mut self.cov)
    }

    /// Processes one `SensorFrame` (section 4.2) and returns its record.
    pub fn step(&mut self, frame: &Frame) -> &NavRecord {
        // 1. Ignored frames: the previous record with this frame's tick and MET.
        if let Some(prev) = self.prev_met_us {
            if frame.met_us <= prev {
                self.record.tick = frame.tick;
                self.record.met_us = frame.met_us;
                return &self.record;
            }
        }
        self.nis.clear();
        // 2. IMU checks on the raw sample.
        let f = frame.imu_specific_force_mps2;
        let w = frame.imu_angular_rate_radps;
        let usable = frame.imu_valid && all_finite(&f) && all_finite(&w);
        self.still_run = if usable && self.stationary(&f, &w) {
            self.still_run.saturating_add(1)
        } else {
            0
        };
        self.imu_hold = if usable {
            0
        } else {
            self.imu_hold.saturating_add(1)
        };
        if self.initialized {
            // 4. Buffer the epoch.
            if usable {
                self.last_imu = (f, w);
            }
            self.buffer.push(Epoch {
                met_us: frame.met_us,
                imu_f: self.last_imu.0,
                imu_w: self.last_imu.1,
                held: !usable,
                zupt: self.still_run >= self.params.zupt_window_frames,
                gnss: None,
                altimeter: None,
            });
            // 5. Attach measurements, 6. fuse down to L epochs.
            self.attach(frame);
            while self.buffer.len() > self.params.lag_frames as usize {
                self.fuse_oldest();
            }
            // 7. IMU hold.
            if self.imu_hold >= self.params.max_imu_hold_frames {
                self.invalidate();
            }
            // 8. Status, in integer microseconds (section 7.3).
            let outage_us = frame.met_us.saturating_sub(self.last_pos_time_us);
            self.status = if self.invalid {
                NavStatus::Invalid
            } else if outage_us > self.outage_degraded_us {
                NavStatus::Degraded
            } else {
                NavStatus::Nominal
            };
        } else {
            // 3. Before initialization: alignment.
            self.align(frame, usable);
        }
        // 9. Remember the counts and the time.
        self.prev_gnss_count = frame.gnss_fix_count;
        self.prev_alt_count = frame.altimeter_count;
        self.prev_met_us = Some(frame.met_us);
        // 10. The record.
        self.write_record(frame);
        &self.record
    }

    /// The stationary test of section 5.4 on a usable raw sample.
    fn stationary(&self, f: &Vec3, w: &Vec3) -> bool {
        let p = &self.params;
        (norm3(f) - p.g0_mps2).abs() <= p.zupt_max_specific_force_error_mps2
            && norm3(w) <= p.zupt_max_rate_radps
    }

    /// Alignment (section 7.1).
    fn align(&mut self, frame: &Frame, usable: bool) {
        if usable {
            for i in 0..3 {
                self.align_sum[i] += frame.imu_specific_force_mps2[i];
            }
            self.align_n = self.align_n.saturating_add(1);
            self.status = NavStatus::Aligning;
        } else {
            self.align_sum = [0.0; 3];
            self.align_n = 0;
        }
        if self.align_n == self.params.alignment_frames {
            self.initialize(frame);
        }
    }

    /// Initial state and covariance (section 7.2).
    fn initialize(&mut self, frame: &Frame) {
        let p = &self.params;
        let n = f64::from(self.align_n);
        let m = [
            self.align_sum[0] / n,
            self.align_sum[1] / n,
            self.align_sum[2] / n,
        ];
        let norm = norm3(&m);
        let u = [m[0] / norm, m[1] / norm, m[2] / norm];
        let roll = u[1].atan2(u[2]);
        let pitch = (-u[0]).atan2((u[1] * u[1] + u[2] * u[2]).sqrt());
        let yaw = p.initial_yaw_rad;
        let qx = [(0.5 * roll).cos(), (0.5 * roll).sin(), 0.0, 0.0];
        let qy = [(0.5 * pitch).cos(), 0.0, (0.5 * pitch).sin(), 0.0];
        let qz = [(0.5 * yaw).cos(), 0.0, 0.0, (0.5 * yaw).sin()];
        let q = quat::normalize(&quat::mul(&quat::mul(&qz, &qy), &qx));
        let lever = matvec(&quat::rot(&q), &[0.0, 0.0, p.com_height_above_base_m]);
        let pad = p.launch_pad_position_m;
        self.x = State {
            p: [pad[0] + lever[0], pad[1] + lever[1], pad[2] + lever[2]],
            v: [0.0; 3],
            q,
            ba: [0.0; 3],
            bg: [0.0; 3],
            bp: [0.0; 3],
            bh: 0.0,
        };
        let ps = p.position_sigma_m;
        let vs = p.velocity_sigma_mps;
        let ts = p.tilt_sigma_rad;
        let ys = p.yaw_sigma_rad;
        let bas = p.accel_bias_instability_mps2;
        let bgs = p.gyro_bias_instability_radps;
        let bps = p.gnss_bias_sigma_m;
        let bhs = p.altimeter_bias_sigma_m;
        let diag = [
            ps[0] * ps[0],
            ps[1] * ps[1],
            ps[2] * ps[2],
            vs * vs,
            vs * vs,
            vs * vs,
            ts * ts,
            ts * ts,
            ys * ys,
            bas * bas,
            bas * bas,
            bas * bas,
            bgs * bgs,
            bgs * bgs,
            bgs * bgs,
            bps[0] * bps[0],
            bps[1] * bps[1],
            bps[2] * bps[2],
            bhs * bhs,
        ];
        self.cov = [[0.0; N]; N];
        for i in 0..N {
            self.cov[i][i] = diag[i];
        }
        self.fused_met_us = frame.met_us;
        self.init_met_us = frame.met_us;
        self.last_pos_time_us = frame.met_us;
        self.last_imu = (frame.imu_specific_force_mps2, frame.imu_angular_rate_radps);
        self.status = NavStatus::Nominal;
        self.initialized = true;
    }

    fn bump(&mut self, counter: usize) {
        self.counts[counter] = self.counts[counter].wrapping_add(1);
    }

    /// Attaching measurements (section 4.3).
    fn attach(&mut self, frame: &Frame) {
        if frame.gnss_fix_count != self.prev_gnss_count && frame.gnss_valid {
            let t = frame.gnss_time_met_us;
            let (position, velocity) = (frame.gnss_position_m, frame.gnss_velocity_mps);
            if t > self.init_met_us && all_finite(&position) && all_finite(&velocity) {
                let fix = Gnss {
                    time_us: t,
                    position,
                    velocity,
                };
                let late = match self.buffer.find_mut(t) {
                    None => true,
                    // A replaced fix counts as late.
                    Some(e) => e.gnss.replace(fix).is_some(),
                };
                if late {
                    self.bump(count::GNSS_LATE);
                }
            }
        }
        if frame.altimeter_count != self.prev_alt_count && frame.altimeter_valid {
            let t = frame.altimeter_time_met_us;
            let z = frame.altimeter_range_m;
            let p = &self.params;
            if t > self.init_met_us
                && z.is_finite()
                && p.altimeter_min_range_m <= z
                && z <= p.altimeter_max_range_m
            {
                let late = match self.buffer.find_mut(t) {
                    None => true,
                    Some(e) => e.altimeter.replace(z).is_some(),
                };
                if late {
                    self.bump(count::ALTIMETER_LATE);
                }
            }
        }
    }

    /// Fusing the oldest epoch (section 4.4).
    fn fuse_oldest(&mut self) {
        let Some(e) = self.buffer.pop_front() else {
            return;
        };
        let dt = interval_s(e.met_us, self.fused_met_us);
        let (x, cov) = propagate(&self.params, &self.x, &self.cov, &e.imu_f, &e.imu_w, dt);
        self.x = x;
        self.cov = cov;
        self.fused_met_us = e.met_us;
        if let Some(fix) = e.gnss {
            self.fuse_gnss(&e, &fix);
        }
        if let Some(range) = e.altimeter {
            self.fuse_altimeter(range);
        }
        if e.zupt {
            self.fuse_zupt(&e.imu_w);
        }
    }

    /// The filter becomes invalid and waits for a GNSS reset (section 7.4).
    fn invalidate(&mut self) {
        self.invalid = true;
        self.confirm = None;
        self.alt_reject_run = 0;
    }

    /// A GNSS reset from `e` needs a usable IMU sample at `e` and at every
    /// newer epoch, the ones left in the buffer (section 7.4).
    fn can_reset(&self, e: &Epoch) -> bool {
        !e.held && !self.buffer.any_held()
    }

    /// GNSS fusion with recovery (section 7.4).
    fn fuse_gnss(&mut self, e: &Epoch, fix: &Gnss) {
        if self.invalid && self.confirm.is_none() {
            // Waiting for a reset; otherwise the fix is used up, not counted.
            if self.can_reset(e) {
                self.gnss_reset(e, fix);
            }
            return;
        }
        let p = &self.params;
        let (h, hm) = h_gnss_position(p, &self.x);
        let s = p.gnss_position_sigma_m;
        let r = [s[0] * s[0], s[1] * s[1], s[2] * s[2]];
        let gate = p.gnss_position_chi2;
        let confirm_fixes = p.confirm_fixes;
        let reject_limit = p.gnss_reject_limit;
        let (accepted, d2) = update(&mut self.x, &mut self.cov, &fix.position, &h, &hm, &r, gate);
        self.nis.push(NisKind::GnssPosition, d2);
        if accepted {
            self.bump(count::GNSS_POS_ACCEPTED);
            self.last_pos_time_us = fix.time_us;
            self.reject_run = 0;
            if let Some(c) = self.confirm {
                let c = c.saturating_add(1);
                if c >= confirm_fixes {
                    self.confirm = None;
                    self.invalid = false;
                } else {
                    self.confirm = Some(c);
                }
            }
        } else {
            self.bump(count::GNSS_POS_REJECTED);
            self.reject_run = self.reject_run.saturating_add(1);
            if self.confirm.is_some() {
                // The reset was not confirmed: invalid stays true, wait for
                // the next reset.
                self.confirm = None;
                self.reject_run = 0;
                return;
            }
            if self.reject_run >= reject_limit {
                if self.can_reset(e) {
                    self.gnss_reset(e, fix);
                } else {
                    self.invalidate(); // a held IMU: the next usable fix resets
                }
                return;
            }
        }
        let p = &self.params;
        let (h, hm) = h_gnss_velocity(p, &self.x, &e.imu_w);
        let sv = p.gnss_velocity_sigma_mps;
        let r = [sv * sv; 3];
        let gate = p.gnss_velocity_chi2;
        if update(&mut self.x, &mut self.cov, &fix.velocity, &h, &hm, &r, gate).0 {
            self.bump(count::GNSS_VEL_ACCEPTED);
        } else {
            self.bump(count::GNSS_VEL_REJECTED);
        }
    }

    /// GNSS reset from epoch `e` (section 7.4).
    fn gnss_reset(&mut self, e: &Epoch, fix: &Gnss) {
        let p = &self.params;
        let r = quat::rot(&self.x.q);
        let ra = p.gnss_antenna_body_m;
        let rr = matvec(&r, &ra);
        let bg = self.x.bg;
        let w = [e.imu_w[0] - bg[0], e.imu_w[1] - bg[1], e.imu_w[2] - bg[2]];
        let rw = matvec(&r, &cross(&w, &ra));
        for i in 0..3 {
            self.x.p[i] = (fix.position[i] - rr[i]) - self.x.bp[i];
            self.x.v[i] = fix.velocity[i] - rw[i];
        }
        for i in 0..6 {
            for j in 0..N {
                self.cov[i][j] = 0.0;
                self.cov[j][i] = 0.0;
            }
        }
        // The new position error is -δb_p minus the fix's noise: the position takes the
        // bias's covariance, negated against every other state, plus the fix's variance.
        for i in 0..3 {
            for j in TH..N {
                self.cov[P + i][j] = -self.cov[BP + i][j];
                self.cov[j][P + i] = self.cov[P + i][j];
            }
        }
        let s = p.gnss_position_sigma_m;
        for i in 0..3 {
            for j in 0..3 {
                self.cov[P + i][P + j] = self.cov[BP + i][BP + j];
            }
            self.cov[P + i][P + i] = self.cov[BP + i][BP + i] + s[i] * s[i];
        }
        let sv = p.gnss_velocity_sigma_mps;
        for i in 0..3 {
            self.cov[V + i][V + i] = sv * sv;
        }
        let floor = p.reset_attitude_sigma_rad * p.reset_attitude_sigma_rad;
        for i in 0..3 {
            if self.cov[TH + i][TH + i] < floor {
                self.cov[TH + i][TH + i] = floor;
            }
        }
        self.bump(count::NAV_RESETS);
        self.last_pos_time_us = fix.time_us;
        self.invalid = true;
        self.confirm = Some(0);
        self.reject_run = 0;
        self.alt_reject_run = 0;
    }

    /// The altimeter update (section 5.3) with recovery (section 7.4), or
    /// its skip. A predicted range `h <= 0` is not a skip: the gate decides.
    #[allow(clippy::neg_cmp_op_on_partial_ord)] // a NaN tilt cosine is skipped too
    fn fuse_altimeter(&mut self, range: f64) {
        let p = &self.params;
        let (h, hm, c) = h_altimeter(p, &self.x);
        if !(c >= self.cos_max_tilt) {
            return; // too tilted: skipped
        }
        let r = [p.altimeter_sigma_m * p.altimeter_sigma_m];
        let gate = p.altimeter_chi2;
        let limit = p.altimeter_reject_limit;
        let (accepted, d2) = update(&mut self.x, &mut self.cov, &[range], &[h], &hm, &r, gate);
        self.nis.push(NisKind::Altimeter, d2);
        if accepted {
            self.bump(count::ALTIMETER_ACCEPTED);
            self.alt_reject_run = 0;
        } else {
            self.bump(count::ALTIMETER_REJECTED);
            if self.confirm.is_some() {
                // The altimeter refuses the reset: invalid stays true, the
                // next usable fix resets.
                self.confirm = None;
            } else if !self.invalid {
                self.alt_reject_run = self.alt_reject_run.saturating_add(1);
                if self.alt_reject_run >= limit {
                    self.invalidate(); // no reset: the next fix decides
                }
            }
        }
    }

    /// The zero-velocity update (section 5.4), or its skip; `w_meas` is the
    /// fused epoch's angular rate.
    fn fuse_zupt(&mut self, w_meas: &Vec3) {
        let p = &self.params;
        if !(base_height_m(p, &self.x) <= p.zupt_max_base_height_m
            && norm3(&self.x.v) <= p.zupt_max_speed_mps)
        {
            return; // not on the ground, or not slow: skipped
        }
        let (h, hm) = h_zupt(p, &self.x, w_meas);
        let r = [p.zupt_sigma_mps * p.zupt_sigma_mps; 3];
        let gate = p.zupt_chi2;
        if update(&mut self.x, &mut self.cov, &[0.0; 3], &h, &hm, &r, gate).0 {
            self.bump(count::ZUPT_ACCEPTED);
        } else {
            self.bump(count::ZUPT_REJECTED);
        }
    }

    /// The output (section 4.5): the fused state and covariance propagated
    /// through every buffered epoch, without measurement updates.
    pub fn output(&self) -> Option<(State, Cov)> {
        if !self.initialized {
            return None;
        }
        let mut x = self.x;
        let mut cov = self.cov;
        let mut t = self.fused_met_us;
        for e in self.buffer.iter() {
            (x, cov) = propagate(
                &self.params,
                &x,
                &cov,
                &e.imu_f,
                &e.imu_w,
                interval_s(e.met_us, t),
            );
            t = e.met_us;
        }
        Some((x, cov))
    }

    /// The record of section 10.2 for this frame.
    fn write_record(&mut self, frame: &Frame) {
        let out = self.output();
        let r = &mut self.record;
        r.tick = frame.tick;
        r.met_us = frame.met_us;
        r.nav_status = self.status.to_repr();
        r.counts = self.counts;
        match out {
            None => {
                r.fused_met_us = 0;
                r.state = [0.0; STATE_NUMBERS];
                r.covariance = [0.0; COVARIANCE_ENTRIES];
            }
            Some((x, cov)) => {
                r.fused_met_us = self.fused_met_us;
                r.state = x.to_array();
                let mut k = 0;
                for i in 0..N {
                    for j in i..N {
                        r.covariance[k] = cov[i][j];
                        k += 1;
                    }
                }
            }
        }
    }
}
