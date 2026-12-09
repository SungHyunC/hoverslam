//! Measurement management of the redundant sensors (docs/nav.md section 12):
//! the Rust port of `tools/nav/mm_ref.py`.
//!
//! Since protocol 4 the `SensorFrame` carries three units (A, B and C) of the
//! IMU, the GNSS receiver and the laser altimeter. [`ManagedNavFilter`] sits
//! in front of the unchanged [`NavFilter`]: per frame it checks each unit's
//! sample (section 12.2), assembles the receiver and altimeter epochs by
//! measurement time (12.10), compares the units (12.3 to 12.6, the
//! tie-break of 12.11), isolates a failed one and fuses the rest into one
//! single-unit [`Frame`] referred to unit A's mount, antenna and altimeter,
//! which the filter then steps on. When a kind's set of units changes it
//! widens the filter's bias variances of that kind (12.7); after the filter
//! step it evaluates the monitors (12.8).
//!
//! With `management.enabled = false` the filter reads unit A only and the
//! result is the stage-2 filter's, bit for bit.
//!
//! The arithmetic is section 8.1's, as in the filter: every sum starts from
//! 0.0 and adds its terms in the order section 12 writes them (oldest window
//! entry first), a square is `e·e`, `min` and `max` are the comparisons of
//! the reference (`max(a, b)` is `b` only if `b > a`), and nothing is
//! compensated or reordered, so that the management records agree with the
//! reference bit for bit. Section 12.12 lists every carried state; each has
//! a field here with the initial value it gives. The per-frame step
//! allocates nothing: the windows are fixed rings sized at construction.

// Index loops mirror the subscripts of docs/nav.md.
#![allow(clippy::needless_range_loop)]

use hs_msgs::{PacketMeta, SensorFrame};
use serde::Deserialize;

use hs_sensorlog::NavRecord;

use crate::filter::{
    h_altimeter, h_gnss_position, interval_s, propagate, Cov, Frame, NavFilter, NisKind,
    ParamError, State, BA, BG, BH, BP, N,
};
use crate::linalg::{cholesky, cross, dot, forward, matvec, mul, mul_t, Mat, Mat3, Vec3};
use crate::quat;
use crate::Params;

/// Units of each redundant kind (A = 0, B = 1, C = 2).
pub const UNITS: usize = 3;

/// `UnitHealth` values (interface/messages.toml).
pub mod health {
    /// Management is off.
    pub const NOT_MANAGED: u8 = 0;
    /// The latest sample passed every check.
    pub const OK: u8 = 1;
    /// No sample at the latest opportunity.
    pub const NO_SAMPLE: u8 = 2;
    /// The latest sample was implausible (section 12.2).
    pub const IMPLAUSIBLE: u8 = 3;
    /// The odd one out, the persistence count running.
    pub const SUSPECT: u8 = 4;
    /// Isolated for the flight.
    pub const ISOLATED: u8 = 5;
}

/// `IsolationReason` values (interface/messages.toml).
pub mod reason {
    /// Not isolated.
    pub const NONE: u8 = 0;
    /// 2-of-3 cross-comparison (section 12.4).
    pub const CROSS_COMPARE: u8 = 1;
    /// Consecutive implausible samples (section 12.2).
    pub const IMPLAUSIBLE: u8 = 2;
    /// The tie-break of two units (section 12.11).
    pub const TIE_BREAK: u8 = 3;
    /// The receivers' calibration on the pad (section 12.5).
    pub const CALIBRATION: u8 = 4;
}

/// `SensorSetStatus` values (interface/messages.toml).
pub mod set_status {
    /// Management is off.
    pub const NOT_MANAGED: u8 = 0;
    /// Three usable units.
    pub const TRIPLEX: u8 = 1;
    /// Two usable units.
    pub const DUPLEX: u8 = 2;
    /// Two usable units that miscompared at the latest epoch.
    pub const DUPLEX_DISAGREE: u8 = 3;
    /// One usable unit.
    pub const SIMPLEX: u8 = 4;
    /// No usable unit.
    pub const NONE: u8 = 5;
}

/// The kind digit of `SENSOR_ISOLATED`'s value (`reason × 100 + kind × 10 +
/// unit`).
pub mod kind {
    /// The IMUs.
    pub const IMU: u8 = 1;
    /// The GNSS receivers.
    pub const GNSS: u8 = 2;
    /// The laser altimeters.
    pub const ALTIMETER: u8 = 3;
}

/// Bits of `SensorHealth.monitor_flags` (section 12.8).
pub mod monitor_flag {
    /// Some `|b_p,i|` beyond its limit.
    pub const GNSS_BIAS: u32 = 1;
    /// `|b_h|` beyond its limit.
    pub const ALTIMETER_BIAS: u32 = 2;
    /// The GNSS position innovations' window mean beyond its limit.
    pub const GNSS_NIS: u32 = 4;
    /// The altimeter innovations' window mean beyond its limit.
    pub const ALTIMETER_NIS: u32 = 8;
}

/// Section 12.2: a finite component is implausible only beyond its range by
/// more than this many (noise sigma + bias sigma).
pub const RANGE_MARGIN_SIGMAS: f64 = 6.0;

/// Largest window and persistence count (docs/nav.md section 9.2).
pub const MAX_COUNT: u32 = hs_navcfg::MAX_MANAGEMENT_COUNT;

/// The pairs of units, in the order section 12 visits them.
const PAIRS: [(usize, usize); 3] = [(0, 1), (0, 2), (1, 2)];

/// Index in [`PAIRS`] of the pair `(a, b)`, `a < b`.
fn pair_index(a: usize, b: usize) -> usize {
    match (a, b) {
        (0, 1) => 0,
        (0, 2) => 1,
        _ => 2,
    }
}

/// SensorFrame period [us] (section 1).
const FRAME_PERIOD_US: u64 = hs_navcfg::FRAME_PERIOD_US;

// ---------------------------------------------------------------------------
// Mutation testing hooks (tests only)
// ---------------------------------------------------------------------------

/// The mutants of the reviews of section 12 (docs/nav.md section 12.9),
/// switched on per test thread so that the unit tests can show that the
/// reference vector catches each of them. Compiled out of every non-test
/// build.
#[cfg(test)]
pub(crate) mod mutant {
    use std::cell::Cell;

    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub enum Mutant {
        None,
        /// The tie-break on the newest residual instead of the window mean.
        TieBreakSingleFix,
        /// The tie-break's `S = R` (no `H P Hᵀ`).
        SEqualsR,
        /// `tie_break_separation × 0.5`.
        SeparationHalf,
        /// No withholding when two of three live units take part and miscompare.
        NoWithholding,
        /// The window sums newest entry first.
        NewestFirstSum,
        /// `≥` instead of `>` in the miscompare.
        MiscompareGe,
        /// The ω̂ shift only when an IMU sample was fused.
        ShiftOnlyWhenFused,
        /// No tilt skip of the altimeter epoch.
        NoTiltSkip,
        /// The statistic kept on isolation.
        StatisticKept,
        /// The GNSS NIS limit × 2.
        GnssNisLimitDouble,
        /// An implausible run that never resets.
        ImplausibleNeverResets,
        /// No `excluded` count for a missing sample.
        NoExcludedCount,
    }

    thread_local!(static CURRENT: Cell<Mutant> = const { Cell::new(Mutant::None) });

    pub fn set(m: Mutant) {
        CURRENT.with(|c| c.set(m));
    }

    pub fn is(m: Mutant) -> bool {
        CURRENT.with(|c| c.get() == m)
    }
}

/// Whether the named mutant is on: always false outside the unit tests.
macro_rules! mutated {
    ($m:ident) => {{
        #[cfg(test)]
        {
            mutant::is(mutant::Mutant::$m)
        }
        #[cfg(not(test))]
        {
            false
        }
    }};
}

// ---------------------------------------------------------------------------
// Arithmetic helpers (section 8.1, as the reference evaluates them)
// ---------------------------------------------------------------------------

/// `max(a, b)` of the reference: `b` if `b > a`, else `a` (exact for signed
/// zeros and NaN).
fn py_max(a: f64, b: f64) -> f64 {
    if b > a {
        b
    } else {
        a
    }
}

/// `min(a, b)` of the reference: `b` if `b < a`, else `a`.
fn py_min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// The middle value `max(min(a, b), min(max(a, b), c))` (section 12.4).
pub fn median3(a: f64, b: f64, c: f64) -> f64 {
    py_max(py_min(a, b), py_min(py_max(a, b), c))
}

/// Per component: the median of three, `(a + b) / 2` of two, or the one
/// value (section 12.4, step 6). `values` holds 1 to 3 vectors.
fn fuse<const M: usize>(values: &[[f64; M]]) -> [f64; M] {
    let mut out = [0.0; M];
    match values {
        [a, b, c] => {
            for i in 0..M {
                out[i] = median3(a[i], b[i], c[i]);
            }
        }
        [a, b] => {
            for i in 0..M {
                out[i] = (a[i] + b[i]) / 2.0;
            }
        }
        [a, ..] => out = *a,
        [] => {}
    }
    out
}

/// Every component finite and `|v_i| <= limits_i` (NaN fails).
fn within<const M: usize>(v: &[f64; M], limits: &[f64; M]) -> bool {
    (0..M).all(|i| v[i].is_finite() && v[i].abs() <= limits[i])
}

fn squared_norm<const M: usize>(e: &[f64; M]) -> f64 {
    let mut s = 0.0;
    for x in e {
        s += x * x;
    }
    s
}

// ---------------------------------------------------------------------------
// Fixed windows
// ---------------------------------------------------------------------------

/// A window of at most `capacity` vectors, oldest first: a ring allocated
/// once. Appending beyond the capacity drops the oldest entry.
#[derive(Debug, Clone)]
struct Window<const M: usize> {
    buf: Vec<[f64; M]>,
    start: usize,
    len: usize,
}

impl<const M: usize> Window<M> {
    fn new(capacity: usize) -> Self {
        Self {
            buf: vec![[0.0; M]; capacity.max(1)],
            start: 0,
            len: 0,
        }
    }

    fn capacity(&self) -> usize {
        self.buf.len()
    }

    fn len(&self) -> usize {
        self.len
    }

    fn clear(&mut self) {
        self.start = 0;
        self.len = 0;
    }

    fn push(&mut self, x: [f64; M]) {
        let cap = self.capacity();
        if self.len < cap {
            self.buf[(self.start + self.len) % cap] = x;
            self.len += 1;
        } else {
            self.buf[self.start] = x;
            self.start = (self.start + 1) % cap;
        }
    }

    /// The `k`-th entry, oldest first.
    fn get(&self, k: usize) -> &[f64; M] {
        &self.buf[(self.start + k) % self.capacity()]
    }

    /// The newest entry (the window is not empty).
    fn newest(&self) -> &[f64; M] {
        self.get(self.len - 1)
    }

    /// The mean per component: a sum from 0.0, oldest entry first, then
    /// divided by the number of entries.
    fn mean(&self) -> [f64; M] {
        let mut s = [0.0; M];
        for k in 0..self.len {
            let k = if mutated!(NewestFirstSum) {
                self.len - 1 - k
            } else {
                k
            };
            let e = self.get(k);
            for i in 0..M {
                s[i] += e[i];
            }
        }
        let n = self.len as f64;
        for v in &mut s {
            *v /= n;
        }
        s
    }
}

// ---------------------------------------------------------------------------
// Parameters (section 9.1)
// ---------------------------------------------------------------------------

/// Every value management reads, under the names of the reference's
/// `MgmtParams` (and of the reference vector's `management`).
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
#[allow(missing_docs)]
pub struct MgmtParams {
    pub enabled: bool,
    // vehicle.toml, per unit (unit A first)
    pub imu_mount_body_m: [Vec3; UNITS],
    pub imu_misalignment_rad: [Vec3; UNITS],
    pub gyro_range_radps: f64,
    pub accel_range_mps2: f64,
    pub accel_noise_density_mps2_rthz: f64,
    pub gyro_noise_density_radps_rthz: f64,
    pub accel_bias_instability_mps2: f64,
    pub gyro_bias_instability_radps: f64,
    pub gnss_antenna_body_m: [Vec3; UNITS],
    pub gnss_position_range_m: f64,
    pub gnss_velocity_range_mps: f64,
    pub gnss_position_sigma_m: Vec3,
    pub gnss_position_bias_sigma_m: Vec3,
    pub gnss_velocity_sigma_mps: f64,
    pub altimeter_mount_body_m: [Vec3; UNITS],
    pub altimeter_max_range_m: f64,
    pub altimeter_sigma_m: f64,
    pub altimeter_bias_sigma_m: f64,
    // nav.toml
    pub imu_window: u32,
    pub accel_threshold_mps2: f64,
    pub gyro_threshold_radps: f64,
    pub imu_isolate: u32,
    pub imu_implausible_isolate: u32,
    pub imu_set_change_misalignment_rad: f64,
    pub gnss_window: u32,
    pub gnss_position_threshold_m: Vec3,
    pub gnss_velocity_threshold_mps: f64,
    pub gnss_isolate: u32,
    pub gnss_implausible_isolate: u32,
    pub calibration_fixes: u32,
    pub calibration_limit_m: Vec3,
    pub gnss_set_change_sigma_m: Vec3,
    pub gnss_tie_break_separation: f64,
    pub altimeter_window: u32,
    pub altimeter_threshold_m: f64,
    pub altimeter_isolate: u32,
    pub altimeter_implausible_isolate: u32,
    pub altimeter_set_change_sigma_m: f64,
    pub altimeter_tie_break_separation: f64,
    pub gnss_bias_limit_sigmas: f64,
    pub altimeter_bias_limit_sigmas: f64,
    pub nis_window: u32,
    pub gnss_nis_limit: f64,
    pub altimeter_nis_limit: f64,
}

/// The `config/vehicle.toml` values management reads (docs/nav.md section
/// 9.1): the per-unit placement and each part's range and noise. Reading
/// vehicle.toml strictly is the simulator's reader's job; the replay tool
/// copies these out of it.
#[derive(Debug, Clone, PartialEq)]
#[allow(missing_docs)]
pub struct VehicleUnitValues {
    // [sensors.imu]
    pub imu_mount_body_m: [Vec3; UNITS],
    pub imu_misalignment_rad: [Vec3; UNITS],
    pub gyro_range_radps: f64,
    pub accel_range_mps2: f64,
    pub accel_noise_density_mps2_rthz: f64,
    pub gyro_noise_density_radps_rthz: f64,
    pub accel_bias_instability_mps2: f64,
    pub gyro_bias_instability_radps: f64,
    // [sensors.gnss]
    pub gnss_antenna_body_m: [Vec3; UNITS],
    pub gnss_position_range_m: f64,
    pub gnss_velocity_range_mps: f64,
    pub gnss_position_sigma_m: Vec3,
    pub gnss_position_bias_sigma_m: Vec3,
    pub gnss_velocity_sigma_mps: f64,
    // [sensors.altimeter]
    pub altimeter_mount_body_m: [Vec3; UNITS],
    pub altimeter_max_range_m: f64,
    pub altimeter_sigma_m: f64,
    pub altimeter_bias_sigma_m: f64,
}

impl MgmtParams {
    /// The parameters from the vehicle values and every management key of
    /// `nav` (already read and checked by [`hs_navcfg`]).
    pub fn from_config(v: &VehicleUnitValues, nav: &hs_navcfg::NavConfig) -> Self {
        let im = &nav.imu_management;
        let gm = &nav.gnss_management;
        let am = &nav.altimeter_management;
        let mo = &nav.monitor;
        Self {
            enabled: nav.management.enabled,
            imu_mount_body_m: v.imu_mount_body_m,
            imu_misalignment_rad: v.imu_misalignment_rad,
            gyro_range_radps: v.gyro_range_radps,
            accel_range_mps2: v.accel_range_mps2,
            accel_noise_density_mps2_rthz: v.accel_noise_density_mps2_rthz,
            gyro_noise_density_radps_rthz: v.gyro_noise_density_radps_rthz,
            accel_bias_instability_mps2: v.accel_bias_instability_mps2,
            gyro_bias_instability_radps: v.gyro_bias_instability_radps,
            gnss_antenna_body_m: v.gnss_antenna_body_m,
            gnss_position_range_m: v.gnss_position_range_m,
            gnss_velocity_range_mps: v.gnss_velocity_range_mps,
            gnss_position_sigma_m: v.gnss_position_sigma_m,
            gnss_position_bias_sigma_m: v.gnss_position_bias_sigma_m,
            gnss_velocity_sigma_mps: v.gnss_velocity_sigma_mps,
            altimeter_mount_body_m: v.altimeter_mount_body_m,
            altimeter_max_range_m: v.altimeter_max_range_m,
            altimeter_sigma_m: v.altimeter_sigma_m,
            altimeter_bias_sigma_m: v.altimeter_bias_sigma_m,
            imu_window: im.window_frames,
            accel_threshold_mps2: im.accel_threshold_mps2,
            gyro_threshold_radps: im.gyro_threshold_radps,
            imu_isolate: im.isolate_frames,
            imu_implausible_isolate: im.implausible_isolate_frames,
            imu_set_change_misalignment_rad: im.set_change_misalignment_rad,
            gnss_window: gm.window_fixes,
            gnss_position_threshold_m: gm.position_threshold_m,
            gnss_velocity_threshold_mps: gm.velocity_threshold_mps,
            gnss_isolate: gm.isolate_fixes,
            gnss_implausible_isolate: gm.implausible_isolate_fixes,
            calibration_fixes: gm.calibration_fixes,
            calibration_limit_m: gm.calibration_limit_m,
            gnss_set_change_sigma_m: gm.set_change_sigma_m,
            gnss_tie_break_separation: gm.tie_break_separation,
            altimeter_window: am.window_samples,
            altimeter_threshold_m: am.threshold_m,
            altimeter_isolate: am.isolate_samples,
            altimeter_implausible_isolate: am.implausible_isolate_samples,
            altimeter_set_change_sigma_m: am.set_change_sigma_m,
            altimeter_tie_break_separation: am.tie_break_separation,
            gnss_bias_limit_sigmas: mo.gnss_bias_limit_sigmas,
            altimeter_bias_limit_sigmas: mo.altimeter_bias_limit_sigmas,
            nis_window: mo.nis_window,
            gnss_nis_limit: mo.gnss_nis_limit,
            altimeter_nis_limit: mo.altimeter_nis_limit,
        }
    }

    /// The bounds the fixed windows rely on: every window and count in
    /// `[1, MAX_COUNT]` (docs/nav.md section 9.2; the configuration readers
    /// check the rest).
    fn check(&self) -> Result<(), ParamError> {
        for (name, v) in [
            ("imu_window", self.imu_window),
            ("imu_isolate", self.imu_isolate),
            ("imu_implausible_isolate", self.imu_implausible_isolate),
            ("gnss_window", self.gnss_window),
            ("gnss_isolate", self.gnss_isolate),
            ("gnss_implausible_isolate", self.gnss_implausible_isolate),
            ("calibration_fixes", self.calibration_fixes),
            ("altimeter_window", self.altimeter_window),
            ("altimeter_isolate", self.altimeter_isolate),
            (
                "altimeter_implausible_isolate",
                self.altimeter_implausible_isolate,
            ),
            ("nis_window", self.nis_window),
        ] {
            if !(1..=MAX_COUNT).contains(&v) {
                return Err(ParamError(format!(
                    "management {name} = {v} is outside [1, {MAX_COUNT}]"
                )));
            }
        }
        Ok(())
    }
}

/// Section 12.2: the plausibility limits, the range plus
/// [`RANGE_MARGIN_SIGMAS`] × (sigma + bias sigma).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RangeLimits {
    /// `|f_i|` [m/s²].
    pub accel: f64,
    /// `|ω_i|` [rad/s].
    pub gyro: f64,
    /// `|p_i|` [m].
    pub gnss_position: Vec3,
    /// `|v_i|` [m/s].
    pub gnss_velocity: f64,
    /// Smallest plausible range [m].
    pub altimeter_low: f64,
    /// Largest plausible range [m].
    pub altimeter_high: f64,
}

impl RangeLimits {
    /// The limits of section 12.2's table.
    pub fn new(m: &MgmtParams) -> Self {
        let k = RANGE_MARGIN_SIGMAS;
        // Per-sample sigma = density × √(frame rate).
        let root_rate = (1e6 / FRAME_PERIOD_US as f64).sqrt();
        let accel_sigma =
            m.accel_noise_density_mps2_rthz * root_rate + m.accel_bias_instability_mps2;
        let gyro_sigma =
            m.gyro_noise_density_radps_rthz * root_rate + m.gyro_bias_instability_radps;
        let alt_margin = k * (m.altimeter_sigma_m + m.altimeter_bias_sigma_m);
        let mut gnss_position = [0.0; 3];
        for i in 0..3 {
            gnss_position[i] = m.gnss_position_range_m
                + k * (m.gnss_position_sigma_m[i] + m.gnss_position_bias_sigma_m[i]);
        }
        Self {
            accel: m.accel_range_mps2 + k * accel_sigma,
            gyro: m.gyro_range_radps + k * gyro_sigma,
            gnss_position,
            gnss_velocity: m.gnss_velocity_range_mps + k * m.gnss_velocity_sigma_mps,
            altimeter_low: -alt_margin,
            altimeter_high: m.altimeter_max_range_m + alt_margin,
        }
    }
}

// ---------------------------------------------------------------------------
// Events
// ---------------------------------------------------------------------------

/// An event raised by management in a frame.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Event {
    /// `SENSOR_ISOLATED`, value `reason × 100 + kind × 10 + unit`.
    SensorIsolated(u32),
    /// `GNSS_CALIBRATED`, value the largest `|c_u,i|` [m].
    GnssCalibrated(f64),
    /// `NAV_MONITOR_CHANGE`, value the new flags.
    NavMonitorChange(u32),
}

impl Event {
    /// The `InfoCode` name.
    pub fn name(&self) -> &'static str {
        match self {
            Self::SensorIsolated(_) => "SENSOR_ISOLATED",
            Self::GnssCalibrated(_) => "GNSS_CALIBRATED",
            Self::NavMonitorChange(_) => "NAV_MONITOR_CHANGE",
        }
    }

    /// The event's value as `TelemetryEvent` carries it.
    pub fn value(&self) -> f64 {
        match *self {
            Self::SensorIsolated(v) | Self::NavMonitorChange(v) => f64::from(v),
            Self::GnssCalibrated(v) => v,
        }
    }
}

/// Most events one frame can raise: nine isolations, the calibration and a
/// monitor change.
const MAX_EVENTS: usize = 16;

/// The events of one frame, in the order they were raised.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Events {
    items: [Event; MAX_EVENTS],
    len: usize,
}

impl Default for Events {
    fn default() -> Self {
        Self {
            items: [Event::SensorIsolated(0); MAX_EVENTS],
            len: 0,
        }
    }
}

impl Events {
    fn clear(&mut self) {
        self.len = 0;
    }

    fn push(&mut self, e: Event) {
        // Each unit is isolated at most once in a flight: the capacity holds
        // every event of a frame.
        if self.len < MAX_EVENTS {
            self.items[self.len] = e;
            self.len += 1;
        }
    }

    /// The events, in order.
    pub fn as_slice(&self) -> &[Event] {
        &self.items[..self.len]
    }

    /// No event.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
}

// ---------------------------------------------------------------------------
// One sensor kind (sections 12.2, 12.4 and 12.11)
// ---------------------------------------------------------------------------

/// The filter's residuals of the units and the Cholesky factor of `S`, for
/// the tie-break (section 12.11); `None`: the tie-break declines.
type Evaluation<const R: usize> = Option<([[f64; R]; UNITS], Mat<R, R>)>;

/// Validity counters, pair windows, isolation, tie-break and fusion of one
/// kind with `M` compared components and `R` tie-break residual components.
#[derive(Debug, Clone)]
struct KindManager<const M: usize, const R: usize> {
    kind: u8,
    thresholds: [f64; M],
    window: usize,
    isolate_after: u32,
    implausible_after: u32,
    /// Receivers and altimeters: the tie-break's gate (the filter's chi²)
    /// and separation. The IMUs have none.
    tie_break: bool,
    gate: f64,
    separation: f64,
    isolated: [bool; UNITS],
    reason: [u8; UNITS],
    health: [u8; UNITS],
    statistic: [f64; UNITS],
    excluded: [u32; UNITS],
    implausible_run: [u32; UNITS],
    odd_run: [u32; UNITS],
    /// Epochs since the unit last took part, at most `window`.
    absent_run: [usize; UNITS],
    windows: [Window<M>; 3],
    disagree: bool,
    tie_windows: [Window<R>; UNITS],
    tie_unit: Option<usize>,
    tie_run: u32,
}

impl<const M: usize, const R: usize> KindManager<M, R> {
    #[allow(clippy::too_many_arguments)]
    fn new(
        kind: u8,
        thresholds: [f64; M],
        window: u32,
        isolate_after: u32,
        implausible_after: u32,
        tie_break: Option<(f64, f64)>,
    ) -> Self {
        let w = window as usize;
        let (gate, separation) = tie_break.unwrap_or((0.0, 0.0));
        Self {
            kind,
            thresholds,
            window: w,
            isolate_after,
            implausible_after,
            tie_break: tie_break.is_some(),
            gate,
            separation,
            isolated: [false; UNITS],
            reason: [reason::NONE; UNITS],
            health: [health::OK; UNITS],
            statistic: [0.0; UNITS],
            excluded: [0; UNITS],
            implausible_run: [0; UNITS],
            odd_run: [0; UNITS],
            absent_run: [0; UNITS],
            windows: [Window::new(w), Window::new(w), Window::new(w)],
            disagree: false,
            tie_windows: [Window::new(w), Window::new(w), Window::new(w)],
            tie_unit: None,
            tie_run: 0,
        }
    }

    fn live(&self) -> [bool; UNITS] {
        [!self.isolated[0], !self.isolated[1], !self.isolated[2]]
    }

    fn live_count(&self) -> usize {
        self.isolated.iter().filter(|&&i| !i).count()
    }

    /// Live and took part in at least one of the last `window` epochs.
    fn usable(&self, u: usize) -> bool {
        !self.isolated[u] && self.absent_run[u] < self.window
    }

    fn set_status(&self) -> u8 {
        match (0..UNITS).filter(|&u| self.usable(u)).count() {
            3 => set_status::TRIPLEX,
            2 if self.disagree => set_status::DUPLEX_DISAGREE,
            2 => set_status::DUPLEX,
            1 => set_status::SIMPLEX,
            _ => set_status::NONE,
        }
    }

    fn clear_tie(&mut self) {
        for w in &mut self.tie_windows {
            w.clear();
        }
        self.tie_unit = None;
        self.tie_run = 0;
    }

    fn isolate(&mut self, u: usize, why: u8, events: &mut Events) {
        self.isolated[u] = true;
        self.reason[u] = why;
        self.health[u] = health::ISOLATED;
        if !mutated!(StatisticKept) {
            self.statistic[u] = 0.0;
        }
        self.odd_run[u] = 0;
        for (k, &(a, b)) in PAIRS.iter().enumerate() {
            if a == u || b == u {
                self.windows[k].clear();
            }
        }
        self.clear_tie();
        events.push(Event::SensorIsolated(
            u32::from(why) * 100 + u32::from(self.kind) * 10 + u as u32,
        ));
    }

    /// Section 12.2 for a new sample of live unit `u`: whether it is
    /// plausible.
    fn judge(&mut self, u: usize, plausible: bool, events: &mut Events) -> bool {
        if !plausible {
            self.implausible_run[u] = self.implausible_run[u].saturating_add(1);
            self.health[u] = health::IMPLAUSIBLE;
            if self.implausible_run[u] >= self.implausible_after {
                self.isolate(u, reason::IMPLAUSIBLE, events);
            }
            return false;
        }
        if !mutated!(ImplausibleNeverResets) {
            self.implausible_run[u] = 0;
        }
        self.health[u] = health::OK;
        true
    }

    /// (miscompare, statistic) of pair `k` from its full window (section
    /// 12.4, step 3).
    fn pair_test(&self, k: usize) -> (bool, f64) {
        let w = &self.windows[k];
        if w.len() < self.window {
            return (false, 0.0);
        }
        let mean = w.mean();
        let mut stat = 0.0;
        let mut miss = false;
        for i in 0..M {
            let m = mean[i].abs();
            let thr = self.thresholds[i];
            stat = py_max(stat, m / thr);
            miss = miss
                || if mutated!(MiscompareGe) {
                    m >= thr
                } else {
                    m > thr
                };
        }
        (miss, stat)
    }

    /// Section 12.11: the unit to isolate, or none. Runs at every epoch with
    /// exactly two live units that both take part, so that the residual
    /// windows are full when needed.
    fn tie_break(
        &mut self,
        a: usize,
        b: usize,
        miss: bool,
        evaluate: &mut dyn FnMut() -> Evaluation<R>,
    ) -> Option<usize> {
        let Some((res, lo)) = evaluate() else {
            self.clear_tie();
            return None;
        };
        for u in [a, b] {
            self.tie_windows[u].push(res[u]);
        }
        if !miss || self.tie_windows[a].len() < self.window {
            self.tie_unit = None;
            self.tie_run = 0;
            return None;
        }
        let mut d2 = [0.0; UNITS];
        for u in [a, b] {
            let w = &self.tie_windows[u];
            let mean = if mutated!(TieBreakSingleFix) {
                *w.newest()
            } else {
                w.mean()
            };
            d2[u] = squared_norm(&forward(&lo, &mean));
        }
        let (near, far) = if d2[a] <= d2[b] { (a, b) } else { (b, a) };
        let separation = if mutated!(SeparationHalf) {
            self.separation * 0.5
        } else {
            self.separation
        };
        let verdict = d2[far] > self.gate && d2[near] <= separation * self.gate;
        if !verdict {
            self.tie_unit = None;
            self.tie_run = 0;
            return None;
        }
        self.tie_run = if self.tie_unit == Some(far) {
            self.tie_run.saturating_add(1)
        } else {
            1
        };
        self.tie_unit = Some(far);
        (self.tie_run >= self.isolate_after).then_some(far)
    }

    /// One epoch (section 12.4). `values[u]`: the mapped vector of live unit
    /// `u` if it takes part. Returns the fused vector, or none. `evaluate`
    /// gives the tie-break's residuals; only a kind with a tie-break calls it.
    fn compare_and_fuse(
        &mut self,
        values: &[Option<[f64; M]>; UNITS],
        events: &mut Events,
        evaluate: &mut dyn FnMut() -> Evaluation<R>,
    ) -> Option<[f64; M]> {
        let live = self.live();
        // 1. Participation.
        for u in 0..UNITS {
            if !live[u] {
                continue;
            }
            if values[u].is_some() {
                self.absent_run[u] = 0;
            } else {
                if self.health[u] != health::IMPLAUSIBLE {
                    self.health[u] = health::NO_SAMPLE;
                }
                if !mutated!(NoExcludedCount) {
                    self.excluded[u] = self.excluded[u].wrapping_add(1);
                }
                self.absent_run[u] = (self.absent_run[u] + 1).min(self.window);
            }
        }
        // 2. The pair windows.
        for (k, &(a, b)) in PAIRS.iter().enumerate() {
            if let (Some(xa), Some(xb)) = (&values[a], &values[b]) {
                let mut d = [0.0; M];
                for i in 0..M {
                    d[i] = xa[i] - xb[i];
                }
                self.windows[k].push(d);
            }
        }
        // 3. Miscompares and statistics.
        let mut miss = [false; 3];
        let mut stat = [0.0; 3];
        for (k, &(a, b)) in PAIRS.iter().enumerate() {
            if values[a].is_some() && values[b].is_some() {
                (miss[k], stat[k]) = self.pair_test(k);
            }
        }
        for u in 0..UNITS {
            if live[u] {
                let mut s: Option<f64> = None;
                for (k, &(a, b)) in PAIRS.iter().enumerate() {
                    if a == u || b == u {
                        s = Some(s.map_or(stat[k], |s| py_max(s, stat[k])));
                    }
                }
                self.statistic[u] = s.unwrap_or(0.0);
            }
        }
        let n_part = values.iter().filter(|v| v.is_some()).count();
        // 4. Three live.
        if self.live_count() == 3 {
            if n_part == 3 {
                for u in 0..UNITS {
                    let mut mine = [0usize; 2];
                    let mut n = 0;
                    let mut other = 0;
                    for (k, &(a, b)) in PAIRS.iter().enumerate() {
                        if a == u || b == u {
                            mine[n] = k;
                            n += 1;
                        } else {
                            other = k;
                        }
                    }
                    let odd = miss[mine[0]] && miss[mine[1]] && !miss[other];
                    self.odd_run[u] = if odd {
                        self.odd_run[u].saturating_add(1)
                    } else {
                        0
                    };
                    if odd {
                        self.health[u] = health::SUSPECT;
                    }
                }
                for u in 0..UNITS {
                    if self.odd_run[u] >= self.isolate_after {
                        self.isolate(u, reason::CROSS_COMPARE, events);
                    }
                }
            }
            // Fewer than three take part: every odd_run holds.
        } else {
            self.odd_run = [0; UNITS];
        }
        // 5. Two live.
        let mut part = [false; UNITS];
        for u in 0..UNITS {
            part[u] = values[u].is_some() && !self.isolated[u];
        }
        let n_live = self.live_count();
        let pair_of = |part: &[bool; UNITS]| -> Option<usize> {
            let mut it = (0..UNITS).filter(|&u| part[u]);
            match (it.next(), it.next(), it.next()) {
                (Some(a), Some(b), None) => Some(pair_index(a, b)),
                _ => None,
            }
        };
        self.disagree = false;
        if n_live == 2 && self.tie_break {
            if let Some(k) = pair_of(&part) {
                let (a, b) = PAIRS[k];
                if let Some(loser) = self.tie_break(a, b, miss[k], evaluate) {
                    self.isolate(loser, reason::TIE_BREAK, events);
                    part[loser] = false;
                } else if miss[k] {
                    self.disagree = true;
                }
            }
        } else if n_live == 2 {
            if let Some(k) = pair_of(&part) {
                if miss[k] {
                    self.disagree = true; // two disagreeing IMUs: their mean
                }
            }
        }
        if n_live != 2 {
            self.clear_tie();
        }
        // 6. Fusion.
        let withhold = n_live == 3
            && self.tie_break
            && !mutated!(NoWithholding)
            && pair_of(&part).is_some_and(|k| miss[k]);
        let mut chosen = [[0.0; M]; UNITS];
        let mut n = 0;
        for u in 0..UNITS {
            if part[u] {
                if let Some(x) = values[u] {
                    chosen[n] = x;
                    n += 1;
                }
            }
        }
        if n == 0 || withhold || (self.disagree && self.tie_break) {
            return None;
        }
        Some(fuse(&chosen[..n]))
    }
}

// ---------------------------------------------------------------------------
// Epochs by measurement time (section 12.10)
// ---------------------------------------------------------------------------

/// The pending samples of one kind (receivers or altimeters) and the time of
/// its last epoch.
#[derive(Debug, Clone)]
struct EpochAssembler<const M: usize> {
    timeout_us: u64,
    pending: [Option<(u64, [f64; M])>; UNITS],
    /// The newest plausible sample's time per unit.
    last_time: [Option<u64>; UNITS],
    /// `τ_last`.
    last_epoch: Option<u64>,
}

impl<const M: usize> EpochAssembler<M> {
    fn new(timeout_us: u64) -> Self {
        Self {
            timeout_us,
            pending: [None; UNITS],
            last_time: [None; UNITS],
            last_epoch: None,
        }
    }

    /// A new sample of live unit `u` measured at `t` (sections 12.2 and
    /// 12.10, step 1).
    #[allow(clippy::too_many_arguments)]
    fn offer<const R: usize>(
        &mut self,
        kind: &mut KindManager<M, R>,
        u: usize,
        t: u64,
        value: [f64; M],
        plausible_value: bool,
        met_us: u64,
        events: &mut Events,
    ) {
        let in_sequence = t <= met_us && self.last_time[u].is_none_or(|last| last < t);
        if !kind.judge(u, plausible_value && in_sequence, events) {
            return;
        }
        self.last_time[u] = Some(t);
        if self.last_epoch.is_some_and(|tau| t <= tau) {
            kind.health[u] = health::NO_SAMPLE; // late: its epoch ran without it
            return;
        }
        self.pending[u] = Some((t, value));
    }

    /// Steps 2 and 3: `(τ, values)` of the epoch due at this frame, or none.
    fn take<const R: usize>(
        &mut self,
        kind: &KindManager<M, R>,
        met_us: u64,
    ) -> Option<(u64, [Option<[f64; M]>; UNITS])> {
        let live = kind.live();
        for u in 0..UNITS {
            if !live[u] {
                self.pending[u] = None;
            }
        }
        let tau = (0..UNITS)
            .filter_map(|u| self.pending[u].map(|(t, _)| t))
            .min()?;
        let waiting = (0..UNITS).any(|u| kind.usable(u) && self.pending[u].is_none());
        if waiting && i128::from(met_us) - i128::from(tau) < i128::from(self.timeout_us) {
            return None;
        }
        let mut values = [None; UNITS];
        for u in 0..UNITS {
            if let Some((t, x)) = self.pending[u] {
                if t == tau {
                    values[u] = Some(x);
                    self.pending[u] = None;
                }
            }
        }
        self.last_epoch = Some(tau);
        Some((tau, values))
    }
}

// ---------------------------------------------------------------------------
// Frames and records
// ---------------------------------------------------------------------------

/// Every `SensorFrame` field management reads, per unit (unit `u`, axis `i`
/// at index `3u + i`), plus the packet's `tick` and `met_us`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
#[allow(missing_docs)]
pub struct UnitsFrame {
    pub tick: u64,
    pub met_us: u64,
    pub imu_specific_force_mps2: [f64; 9],
    pub imu_angular_rate_radps: [f64; 9],
    pub imu_valid: [bool; UNITS],
    pub imu_count: [u32; UNITS],
    pub gnss_position_m: [f64; 9],
    pub gnss_velocity_mps: [f64; 9],
    pub gnss_valid: [bool; UNITS],
    pub gnss_fix_count: [u32; UNITS],
    pub gnss_time_met_us: [u64; UNITS],
    pub altimeter_range_m: [f64; UNITS],
    pub altimeter_valid: [bool; UNITS],
    pub altimeter_count: [u32; UNITS],
    pub altimeter_time_met_us: [u64; UNITS],
}

fn unit3(a: &[f64; 9], u: usize) -> Vec3 {
    [a[3 * u], a[3 * u + 1], a[3 * u + 2]]
}

impl UnitsFrame {
    /// The fields of a decoded `SensorFrame` packet.
    pub fn from_packet(meta: &PacketMeta, f: &SensorFrame) -> Self {
        Self {
            tick: meta.tick,
            met_us: meta.met_us,
            imu_specific_force_mps2: f.imu_specific_force_mps2,
            imu_angular_rate_radps: f.imu_angular_rate_radps,
            imu_valid: f.imu_valid,
            imu_count: f.imu_count,
            gnss_position_m: f.gnss_position_m,
            gnss_velocity_mps: f.gnss_velocity_mps,
            gnss_valid: f.gnss_valid,
            gnss_fix_count: f.gnss_fix_count,
            gnss_time_met_us: f.gnss_time_met_us,
            altimeter_range_m: f.altimeter_range_m,
            altimeter_valid: f.altimeter_valid,
            altimeter_count: f.altimeter_count,
            altimeter_time_met_us: f.altimeter_time_met_us,
        }
    }

    /// The single-unit view of unit `u` (0 = A) of each kind: what the
    /// filter reads with management off.
    pub fn unit(&self, u: usize) -> Frame {
        Frame {
            tick: self.tick,
            met_us: self.met_us,
            imu_valid: self.imu_valid[u],
            imu_specific_force_mps2: unit3(&self.imu_specific_force_mps2, u),
            imu_angular_rate_radps: unit3(&self.imu_angular_rate_radps, u),
            gnss_position_m: unit3(&self.gnss_position_m, u),
            gnss_velocity_mps: unit3(&self.gnss_velocity_mps, u),
            gnss_valid: self.gnss_valid[u],
            gnss_fix_count: self.gnss_fix_count[u],
            gnss_time_met_us: self.gnss_time_met_us[u],
            altimeter_range_m: self.altimeter_range_m[u],
            altimeter_valid: self.altimeter_valid[u],
            altimeter_count: self.altimeter_count[u],
            altimeter_time_met_us: self.altimeter_time_met_us[u],
        }
    }
}

/// What management reports after a frame: `SensorHealth`'s management
/// fields (docs/icd.md section 7), the events and the fused single-unit
/// frame it gave the filter (section 12.1). Kinds in the order IMU, GNSS,
/// altimeter.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct MgmtRecord {
    /// `SensorSetStatus` per kind.
    pub set_status: [u8; 3],
    /// `UnitHealth` per kind and unit.
    pub health: [[u8; UNITS]; 3],
    /// `IsolationReason` per kind and unit.
    pub isolation: [[u8; UNITS]; 3],
    /// The test statistic per kind and unit.
    pub statistic: [[f64; UNITS]; 3],
    /// Samples not used, per kind and unit.
    pub excluded: [[u32; UNITS]; 3],
    /// The receivers' calibration is complete.
    pub gnss_calibrated: bool,
    /// Per receiver: its calibration offset `c_u` [m].
    pub gnss_calibration_m: [Vec3; UNITS],
    /// The monitor flags (section 12.8).
    pub monitor_flags: u32,
    /// The events raised at this frame.
    pub events: Events,
    /// The frame given to the filter (its `tick` and `met_us` are the
    /// input frame's).
    pub fused: Frame,
}

// ---------------------------------------------------------------------------
// The management state (section 12.12)
// ---------------------------------------------------------------------------

/// The fused GNSS fix (section 12.5).
#[derive(Debug, Clone, Copy, Default)]
struct FusedFix {
    valid: bool,
    count: u32,
    time: u64,
    position: Vec3,
    velocity: Vec3,
}

/// The fused altimeter sample (section 12.6).
#[derive(Debug, Clone, Copy, Default)]
struct FusedRange {
    valid: bool,
    count: u32,
    time: u64,
    range: f64,
}

#[derive(Debug, Clone)]
struct Manager {
    params: Params,
    m: MgmtParams,
    limits: RangeLimits,
    cos_max_tilt: f64,
    imu: KindManager<6, 1>,
    gnss: KindManager<6, 3>,
    alt: KindManager<1, 1>,
    gnss_epochs: EpochAssembler<6>,
    alt_epochs: EpochAssembler<1>,
    /// `M_u = R(Exp(misalignment_rad[u]))`.
    rot_units: [Mat3; UNITS],
    prev_imu_count: [Option<u32>; UNITS],
    prev_gnss_count: [Option<u32>; UNITS],
    prev_alt_count: [Option<u32>; UNITS],
    /// `ω̂ₙ₋₁`: the fused angular rate, held when none.
    omega: Vec3,
    /// `ω̂ₙ₋₂`.
    omega_prev: Vec3,
    fused_gnss: FusedFix,
    fused_alt: FusedRange,
    calibrated: bool,
    calibration_changed: bool,
    cal_sum: [Vec3; UNITS],
    cal_n: u32,
    calibration: [Vec3; UNITS],
    gnss_nis: Window<1>,
    alt_nis: Window<1>,
    flags: u32,
    /// This frame's fused IMU sample (for the filter at `τ`).
    frame_imu: Option<[f64; 6]>,
    /// The latest fused frame (an ignored frame repeats it).
    last_fused: Frame,
    events: Events,
}

/// The bias monitors of section 12.8 on the output state `s` (the record's
/// 20 numbers): a flag when an estimate is strictly beyond its limit.
fn bias_flags(s: &[f64], m: &MgmtParams, p: &Params) -> u32 {
    let mut flags = 0;
    if (0..3).any(|i| s[16 + i].abs() > m.gnss_bias_limit_sigmas * p.gnss_bias_sigma_m[i]) {
        flags |= monitor_flag::GNSS_BIAS;
    }
    if s[19].abs() > m.altimeter_bias_limit_sigmas * p.altimeter_bias_sigma_m {
        flags |= monitor_flag::ALTIMETER_BIAS;
    }
    flags
}

/// The filter at `τ` (section 12.11, step 1): the fused epoch propagated
/// through the buffered frames at or before `τ`, then on to `τ` with this
/// frame's fused IMU sample (the held one if none). None before
/// initialization or if `τ` precedes the fused epoch.
fn state_at(
    params: &Params,
    nav: &NavFilter,
    tau: u64,
    frame_imu: Option<[f64; 6]>,
) -> Option<(State, Cov)> {
    let (x0, cov0, t0) = nav.fused()?;
    if tau < t0 {
        return None;
    }
    let (mut x, mut cov, mut t) = (*x0, *cov0, t0);
    for (met, f, w) in nav.buffered() {
        if met > tau {
            break;
        }
        (x, cov) = propagate(params, &x, &cov, f, w, interval_s(met, t));
        t = met;
    }
    if t < tau {
        let (f, w) = match frame_imu {
            Some(s) => ([s[0], s[1], s[2]], [s[3], s[4], s[5]]),
            None => *nav.last_imu(),
        };
        (x, cov) = propagate(params, &x, &cov, &f, &w, interval_s(tau, t));
    }
    Some((x, cov))
}

/// The Cholesky factor of `S = H P Hᵀ + R` (section 6.2's order), or none.
fn innovation<const R: usize>(cov: &Cov, hm: &Mat<R, N>, rdiag: &[f64; R]) -> Option<Mat<R, R>> {
    let mut s: Mat<R, R> = if mutated!(SEqualsR) {
        [[0.0; R]; R]
    } else {
        mul(hm, &mul_t(cov, hm))
    };
    for i in 0..R {
        s[i][i] += rdiag[i];
    }
    cholesky(&s)
}

impl Manager {
    fn new(params: Params, m: MgmtParams) -> Result<Self, ParamError> {
        m.check()?;
        let mut position_thresholds = [0.0; 6];
        position_thresholds[0..3].copy_from_slice(&m.gnss_position_threshold_m);
        for i in 3..6 {
            position_thresholds[i] = m.gnss_velocity_threshold_mps;
        }
        let a = m.accel_threshold_mps2;
        let g = m.gyro_threshold_radps;
        let mut rot_units = [[[0.0; 3]; 3]; UNITS];
        for u in 0..UNITS {
            rot_units[u] = quat::rot(&quat::exp(&m.imu_misalignment_rad[u]));
        }
        Ok(Self {
            limits: RangeLimits::new(&m),
            cos_max_tilt: params.altimeter_max_tilt_rad.cos(),
            imu: KindManager::new(
                kind::IMU,
                [a, a, a, g, g, g],
                m.imu_window,
                m.imu_isolate,
                m.imu_implausible_isolate,
                None,
            ),
            gnss: KindManager::new(
                kind::GNSS,
                position_thresholds,
                m.gnss_window,
                m.gnss_isolate,
                m.gnss_implausible_isolate,
                Some((params.gnss_position_chi2, m.gnss_tie_break_separation)),
            ),
            alt: KindManager::new(
                kind::ALTIMETER,
                [m.altimeter_threshold_m],
                m.altimeter_window,
                m.altimeter_isolate,
                m.altimeter_implausible_isolate,
                Some((params.altimeter_chi2, m.altimeter_tie_break_separation)),
            ),
            gnss_epochs: EpochAssembler::new(hs_navcfg::seconds_to_us(params.max_gnss_latency_s)),
            alt_epochs: EpochAssembler::new(0),
            rot_units,
            prev_imu_count: [None; UNITS],
            prev_gnss_count: [None; UNITS],
            prev_alt_count: [None; UNITS],
            omega: [0.0; 3],
            omega_prev: [0.0; 3],
            fused_gnss: FusedFix::default(),
            fused_alt: FusedRange::default(),
            calibrated: false,
            calibration_changed: false,
            cal_sum: [[0.0; 3]; UNITS],
            cal_n: 0,
            calibration: [[0.0; 3]; UNITS],
            gnss_nis: Window::new(m.nis_window as usize),
            alt_nis: Window::new(m.nis_window as usize),
            flags: 0,
            frame_imu: None,
            last_fused: Frame::default(),
            events: Events::default(),
            params,
            m,
        })
    }

    /// `R(q)` of the latest estimate (the previous frame's record); before
    /// initialization the pad heading (section 12.1).
    fn attitude(&self, nav: &NavFilter) -> Mat3 {
        if nav.fused().is_some() {
            let s = &nav.record().state;
            return quat::rot(&[s[6], s[7], s[8], s[9]]);
        }
        let y = self.params.initial_yaw_rad;
        quat::rot(&[(0.5 * y).cos(), 0.0, 0.0, (0.5 * y).sin()])
    }

    // -- section 12.3: IMUs --

    fn imu_epoch(&mut self, frame: &UnitsFrame) -> Option<[f64; 6]> {
        let period = FRAME_PERIOD_US as f64 * 1e-6;
        let mut alpha = [0.0; 3];
        for i in 0..3 {
            alpha[i] = (self.omega[i] - self.omega_prev[i]) / period;
        }
        let lim_a = [self.limits.accel; 3];
        let lim_g = [self.limits.gyro; 3];
        let mut values = [None; UNITS];
        for u in 0..UNITS {
            let f = unit3(&frame.imu_specific_force_mps2, u);
            let w = unit3(&frame.imu_angular_rate_radps, u);
            let count = frame.imu_count[u];
            let fresh = frame.imu_valid[u] && self.prev_imu_count[u] != Some(count);
            self.prev_imu_count[u] = Some(count);
            if self.imu.isolated[u] || !fresh {
                continue;
            }
            let plausible = within(&f, &lim_a) && within(&w, &lim_g);
            if !self.imu.judge(u, plausible, &mut self.events) {
                continue;
            }
            let r = &self.rot_units[u];
            let fb = matvec(r, &f);
            let wb = matvec(r, &w);
            let mut d = [0.0; 3];
            for i in 0..3 {
                d[i] = self.m.imu_mount_body_m[0][i] - self.m.imu_mount_body_m[u][i];
            }
            let a1 = cross(&alpha, &d);
            let a2 = cross(&self.omega, &cross(&self.omega, &d));
            let mut x = [0.0; 6];
            for i in 0..3 {
                x[i] = fb[i] + a1[i] + a2[i];
                x[3 + i] = wb[i];
            }
            values[u] = Some(x);
        }
        let fused = self
            .imu
            .compare_and_fuse(&values, &mut self.events, &mut || None);
        // The shift runs at every processed frame; ω̂ holds when nothing was fused.
        if !mutated!(ShiftOnlyWhenFused) || fused.is_some() {
            self.omega_prev = self.omega;
        }
        if let Some(x) = fused {
            self.omega = [x[3], x[4], x[5]];
        }
        fused
    }

    // -- section 12.5: receivers --

    fn gnss_epoch(
        &mut self,
        nav: &NavFilter,
        frame: &UnitsFrame,
        omega: &Vec3,
    ) -> Option<(u64, [f64; 6])> {
        let met_us = frame.met_us;
        let lim_v = [self.limits.gnss_velocity; 3];
        for u in 0..UNITS {
            let count = frame.gnss_fix_count[u];
            let fresh = frame.gnss_valid[u] && self.prev_gnss_count[u] != Some(count);
            self.prev_gnss_count[u] = Some(count);
            if self.gnss.isolated[u] || !fresh {
                continue; // no new fix: nothing to judge
            }
            let t = frame.gnss_time_met_us[u];
            let p = unit3(&frame.gnss_position_m, u);
            let v = unit3(&frame.gnss_velocity_mps, u);
            let ok = within(&p, &self.limits.gnss_position) && within(&v, &lim_v);
            let mut x = [0.0; 6];
            x[0..3].copy_from_slice(&p);
            x[3..6].copy_from_slice(&v);
            self.gnss_epochs
                .offer(&mut self.gnss, u, t, x, ok, met_us, &mut self.events);
        }
        let (tau, fixes) = self.gnss_epochs.take(&self.gnss, met_us)?;
        let r = self.attitude(nav);
        let mut values = [None; UNITS];
        for u in 0..UNITS {
            let Some(fix) = fixes[u] else { continue };
            let mut d = [0.0; 3];
            for i in 0..3 {
                d[i] = self.m.gnss_antenna_body_m[0][i] - self.m.gnss_antenna_body_m[u][i];
            }
            let rd = matvec(&r, &d);
            let rv = matvec(&r, &cross(omega, &d));
            let c = self.calibration[u];
            let mut x = [0.0; 6];
            for i in 0..3 {
                x[i] = fix[i] + rd[i] - c[i];
                x[3 + i] = fix[3 + i] + rv[i];
            }
            values[u] = Some(x);
        }
        self.calibrate(nav, &mut values);
        let params = &self.params;
        let frame_imu = self.frame_imu;
        let rdiag = [
            params.gnss_position_sigma_m[0] * params.gnss_position_sigma_m[0],
            params.gnss_position_sigma_m[1] * params.gnss_position_sigma_m[1],
            params.gnss_position_sigma_m[2] * params.gnss_position_sigma_m[2],
        ];
        let mut evaluate = || -> Evaluation<3> {
            let (x, cov) = state_at(params, nav, tau, frame_imu)?;
            let (h, hm) = h_gnss_position(params, &x);
            let lo = innovation(&cov, &hm, &rdiag)?;
            let mut res = [[0.0; 3]; UNITS];
            for u in 0..UNITS {
                if let Some(v) = values[u] {
                    for i in 0..3 {
                        res[u][i] = v[i] - h[i];
                    }
                }
            }
            Some((res, lo))
        };
        let fused = self
            .gnss
            .compare_and_fuse(&values, &mut self.events, &mut evaluate)?;
        Some((tau, fused))
    }

    /// Section 12.5, calibration: on the pad, before the first calibration
    /// completes. Reads the filter as the previous frame left it.
    fn calibrate(&mut self, nav: &NavFilter, values: &mut [Option<[f64; 6]>; UNITS]) {
        if self.calibrated || values.iter().any(Option::is_none) || nav.fused().is_none() {
            return;
        }
        if nav.still_run() < self.params.zupt_window_frames {
            return;
        }
        let x: [[f64; 3]; UNITS] = std::array::from_fn(|u| {
            let v = values[u].unwrap_or_default();
            [v[0], v[1], v[2]]
        });
        let med = fuse(&x);
        for u in 0..UNITS {
            for i in 0..3 {
                self.cal_sum[u][i] += x[u][i] - med[i];
            }
        }
        self.cal_n += 1;
        if self.cal_n < self.m.calibration_fixes {
            return;
        }
        let n = f64::from(self.cal_n);
        for u in 0..UNITS {
            for i in 0..3 {
                self.calibration[u][i] = self.cal_sum[u][i] / n;
            }
        }
        self.calibrated = true;
        // GNSS_CALIBRATED first, then a SENSOR_ISOLATED per receiver beyond
        // the limit, in unit order.
        let mut largest: Option<f64> = None;
        for c in &self.calibration {
            for e in c {
                largest = Some(largest.map_or(e.abs(), |l| py_max(l, e.abs())));
            }
        }
        self.events
            .push(Event::GnssCalibrated(largest.unwrap_or(0.0)));
        for u in 0..UNITS {
            if (0..3).any(|i| self.calibration[u][i].abs() > self.m.calibration_limit_m[i]) {
                self.gnss.isolate(u, reason::CALIBRATION, &mut self.events);
                values[u] = None; // it takes no part in this epoch either
            }
        }
        for u in 0..UNITS {
            if let Some(v) = &mut values[u] {
                for i in 0..3 {
                    v[i] -= self.calibration[u][i];
                }
            }
        }
        self.calibration_changed = true;
    }

    // -- section 12.6: altimeters --

    #[allow(clippy::neg_cmp_op_on_partial_ord)] // `!(c >= cos)` also skips NaN
    fn altimeter_epoch(&mut self, nav: &NavFilter, frame: &UnitsFrame) -> Option<(u64, f64)> {
        let met_us = frame.met_us;
        for u in 0..UNITS {
            let count = frame.altimeter_count[u];
            let fresh = frame.altimeter_valid[u] && self.prev_alt_count[u] != Some(count);
            self.prev_alt_count[u] = Some(count);
            if self.alt.isolated[u] || !fresh {
                continue; // no new sample: nothing to judge
            }
            let t = frame.altimeter_time_met_us[u];
            let z = frame.altimeter_range_m[u];
            let ok =
                z.is_finite() && self.limits.altimeter_low <= z && z <= self.limits.altimeter_high;
            self.alt_epochs
                .offer(&mut self.alt, u, t, [z], ok, met_us, &mut self.events);
        }
        let (tau, samples) = self.alt_epochs.take(&self.alt, met_us)?;
        let r = self.attitude(nav);
        let c = r[2][2];
        if !(c >= self.cos_max_tilt) && !mutated!(NoTiltSkip) {
            return None; // the filter ignores the altimeters at this tilt (section 5.3)
        }
        let za = dot(&r[2], &self.m.altimeter_mount_body_m[0]);
        let mut values = [None; UNITS];
        for u in 0..UNITS {
            if let Some([z]) = samples[u] {
                let zu = dot(&r[2], &self.m.altimeter_mount_body_m[u]);
                values[u] = Some([z + (za - zu) / c]);
            }
        }
        let params = &self.params;
        let frame_imu = self.frame_imu;
        let s = params.altimeter_sigma_m;
        let rdiag = [s * s];
        let mut evaluate = || -> Evaluation<1> {
            let (x, cov) = state_at(params, nav, tau, frame_imu)?;
            let (h, hm, _) = h_altimeter(params, &x);
            let lo = innovation(&cov, &hm, &rdiag)?;
            let mut res = [[0.0; 1]; UNITS];
            for u in 0..UNITS {
                if let Some(v) = values[u] {
                    res[u][0] = v[0] - h;
                }
            }
            Some((res, lo))
        };
        let fused = self
            .alt
            .compare_and_fuse(&values, &mut self.events, &mut evaluate)?;
        Some((tau, fused[0]))
    }

    /// Section 12.7: the set of units of `which` changed.
    fn inflate(&self, nav: &mut NavFilter, which: u8) {
        let Some(cov) = nav.fused_cov_mut() else {
            return;
        };
        let m = &self.m;
        match which {
            kind::IMU => {
                let mis = m.imu_set_change_misalignment_rad * self.params.g0_mps2;
                for i in 0..3 {
                    cov[BA + i][BA + i] +=
                        m.accel_bias_instability_mps2 * m.accel_bias_instability_mps2 + mis * mis;
                    cov[BG + i][BG + i] +=
                        m.gyro_bias_instability_radps * m.gyro_bias_instability_radps;
                }
            }
            kind::GNSS => {
                for i in 0..3 {
                    let s = m.gnss_set_change_sigma_m[i];
                    cov[BP + i][BP + i] += s * s;
                }
            }
            _ => {
                let s = m.altimeter_set_change_sigma_m;
                cov[BH][BH] += s * s;
            }
        }
    }

    // -- section 12.8: monitors --

    fn monitors(&mut self, nav: &NavFilter) {
        for &(which, d2) in nav.frame_nis() {
            match which {
                NisKind::GnssPosition => self.gnss_nis.push([d2]),
                NisKind::Altimeter => self.alt_nis.push([d2]),
            }
        }
        let (m, p) = (&self.m, &self.params);
        let mut flags = 0;
        if nav.fused().is_some() {
            flags |= bias_flags(&nav.record().state, m, p);
        }
        let n = m.nis_window as usize;
        let gnss_limit = if mutated!(GnssNisLimitDouble) {
            m.gnss_nis_limit * 2.0
        } else {
            m.gnss_nis_limit
        };
        if self.gnss_nis.len() == n && self.gnss_nis.mean()[0] > gnss_limit {
            flags |= monitor_flag::GNSS_NIS;
        }
        if self.alt_nis.len() == n && self.alt_nis.mean()[0] > m.altimeter_nis_limit {
            flags |= monitor_flag::ALTIMETER_NIS;
        }
        if flags != self.flags {
            self.events.push(Event::NavMonitorChange(flags));
        }
        self.flags = flags;
    }

    /// Steps 1 and 2 of section 12.1 on a processed frame: the fused frame
    /// for the filter.
    fn front(&mut self, nav: &mut NavFilter, frame: &UnitsFrame) -> Frame {
        self.events.clear();
        let before = [self.imu.live(), self.gnss.live(), self.alt.live()];
        self.calibration_changed = false;
        let imu = self.imu_epoch(frame);
        self.frame_imu = imu;
        let omega = match imu {
            Some(x) => [x[3], x[4], x[5]],
            None => self.omega,
        };
        if let Some((tau, v)) = self.gnss_epoch(nav, frame, &omega) {
            let fg = &mut self.fused_gnss;
            fg.valid = true;
            fg.count = fg.count.wrapping_add(1);
            fg.time = tau;
            fg.position = [v[0], v[1], v[2]];
            fg.velocity = [v[3], v[4], v[5]];
        }
        if let Some((tau, z)) = self.altimeter_epoch(nav, frame) {
            let fa = &mut self.fused_alt;
            fa.valid = true;
            fa.count = fa.count.wrapping_add(1);
            fa.time = tau;
            fa.range = z;
        }
        // Section 12.7: a changed set widens its kind's bias variances, once
        // per frame, before the filter step; so does the GNSS calibration.
        if self.imu.live() != before[0] {
            self.inflate(nav, kind::IMU);
        }
        if self.gnss.live() != before[1] || self.calibration_changed {
            self.inflate(nav, kind::GNSS);
        }
        if self.alt.live() != before[2] {
            self.inflate(nav, kind::ALTIMETER);
        }
        let (fg, fa) = (&self.fused_gnss, &self.fused_alt);
        let (f, w) = match imu {
            Some(x) => ([x[0], x[1], x[2]], [x[3], x[4], x[5]]),
            None => ([0.0; 3], [0.0; 3]),
        };
        let fused = Frame {
            tick: frame.tick,
            met_us: frame.met_us,
            imu_specific_force_mps2: f,
            imu_angular_rate_radps: w,
            imu_valid: imu.is_some(),
            gnss_position_m: fg.position,
            gnss_velocity_mps: fg.velocity,
            gnss_valid: fg.valid,
            gnss_fix_count: fg.count,
            gnss_time_met_us: fg.time,
            altimeter_range_m: fa.range,
            altimeter_valid: fa.valid,
            altimeter_count: fa.count,
            altimeter_time_met_us: fa.time,
        };
        self.last_fused = fused;
        fused
    }

    fn record(&self, fused: Frame) -> MgmtRecord {
        let k = (&self.imu, &self.gnss, &self.alt);
        MgmtRecord {
            set_status: [k.0.set_status(), k.1.set_status(), k.2.set_status()],
            health: [k.0.health, k.1.health, k.2.health],
            isolation: [k.0.reason, k.1.reason, k.2.reason],
            statistic: [k.0.statistic, k.1.statistic, k.2.statistic],
            excluded: [k.0.excluded, k.1.excluded, k.2.excluded],
            gnss_calibrated: self.calibrated,
            gnss_calibration_m: self.calibration,
            monitor_flags: self.flags,
            events: self.events,
            fused,
        }
    }
}

// ---------------------------------------------------------------------------
// The managed filter
// ---------------------------------------------------------------------------

/// [`NavFilter`] behind measurement management (docs/nav.md section 12);
/// with management off, [`NavFilter`] on unit A.
#[derive(Debug, Clone)]
pub struct ManagedNavFilter {
    nav: NavFilter,
    manager: Option<Box<Manager>>,
    record: MgmtRecord,
}

impl ManagedNavFilter {
    /// The filter with these parameters; management applies if `mgmt` is
    /// given and enabled. Refuses what [`NavFilter::new`] refuses, and a
    /// management window or count outside `[1, MAX_COUNT]`.
    pub fn new(params: Params, mgmt: Option<MgmtParams>) -> Result<Self, ParamError> {
        let nav = NavFilter::new(params.clone())?;
        let manager = match mgmt {
            Some(m) if m.enabled => Some(Box::new(Manager::new(params, m)?)),
            _ => None,
        };
        Ok(Self {
            nav,
            manager,
            record: MgmtRecord::default(),
        })
    }

    /// Whether management applies.
    pub fn managed(&self) -> bool {
        self.manager.is_some()
    }

    /// The filter behind management.
    pub fn filter(&self) -> &NavFilter {
        &self.nav
    }

    /// Processes one `SensorFrame` (section 12.1, then section 4.2) and
    /// returns the filter's record and, with management on, management's.
    pub fn step(&mut self, frame: &UnitsFrame) -> (&NavRecord, Option<&MgmtRecord>) {
        let Some(m) = self.manager.as_deref_mut() else {
            return (self.nav.step(&frame.unit(0)), None);
        };
        if self
            .nav
            .prev_met_us()
            .is_some_and(|prev| frame.met_us <= prev)
        {
            // Ignored (section 4.2): management changes nothing either, and
            // its record repeats the previous one with no events, the fused
            // frame included.
            let fused = Frame {
                tick: frame.tick,
                met_us: frame.met_us,
                ..m.last_fused
            };
            m.events.clear();
            self.record = m.record(fused);
            return (self.nav.step(&fused), Some(&self.record));
        }
        let fused = m.front(&mut self.nav, frame);
        self.nav.step(&fused);
        m.monitors(&self.nav);
        self.record = m.record(fused);
        (self.nav.record(), Some(&self.record))
    }
}

#[cfg(test)]
mod tests;
