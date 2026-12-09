//! Sensor models. Every noise source draws from its own seeded stream
//! ([`crate::rng`]), so runs are deterministic per seed.
//!
//! **Redundant units** (docs/fdir.md section 3.2). The IMU, the GNSS receiver
//! and the altimeter come in three units, A, B and C, each simulated on its
//! own: its own noise streams ([`stream::unit`]: unit A keeps the stage-2
//! stream, so its samples do not change), turn-on bias and bias random walk,
//! mount or antenna, misalignment, latency and dispersed bias
//! ([`crate::dispersion::UnitDraw`]). The faults of [`crate::faults`] act on
//! one unit's sample after its model.
//!
//! | Sensor | Model |
//! |---|---|
//! | IMU | Truth specific force and body rate, averaged over the 10 ticks before the frame (ICD §6.2), in the unit's axes (its misalignment `m`, calibrated plus the dispersed residual: `v_unit = R(Exp(m))ᵀ v_body`), plus white noise `σ = N / sqrt(T)` (noise density `N`, averaging time `T`), a turn-on bias `~ N(0, bias instability)` and a bias random walk. Each unit sits at its structural mount `r` (`[sensors.imu] mount_body_m`, unit A at the nominal CoM), moved by `−c` with a CoM-offset dispersion `c`, adding `ω̇ × r + ω × (ω × r)` to the specific force ([`crate::dynamics::Plant::rk4_step_imu`]). |
//! | GNSS | Each receiver's antenna position and velocity (lever arm included) sampled at `rate_hz`, plus white noise and its bias, delivered after its latency (`[sensors.gnss] latency_s` per receiver, or the scenario's value for all). `gnss_fix_count` counts delivered fixes; `gnss_time_met_us` is the measurement time of the latest one. |
//! | Altimeter | Sampled at `rate_hz` on frame ticks: slant range along body −z from the unit's mount to the plane z = 0 plus white noise, clamped at 0; invalid (decided on the true range, before noise and bias) beyond `max_range_m`, when the beam is more than `max_incidence_rad` from vertical, or on a dropout (`dropout_probability`, own stream). Between samples the frame repeats the last one (`altimeter_count` unchanged). |
//! | Leg switch | Closed while its leg is compressed by more than `[sensors.legs] closure_compression_m`. |
//! | Chamber pressure | `p_max × T / T_max` plus white noise. |
//! | Gimbal resolver | Actual gimbal angles plus white noise. |

use std::collections::VecDeque;

use hs_msgs::{FlightMode, SensorFrame};

use crate::config::{VehicleConfig, SENSOR_UNITS};
use crate::dynamics::{Plant, State};
use crate::faults::{FaultSpec, Faults, Quantity, Sensor};
use crate::math::{Quat, Vec3};
use crate::rng::{stream, Rng};
use crate::scenario::SensorParams;

/// `x + b`, leaving `x` bit-for-bit untouched when there is no bias.
fn biased(x: f64, b: f64) -> f64 {
    if b == 0.0 {
        x
    } else {
        x + b
    }
}

fn noise3(rng: &mut Rng, sigma: Vec3) -> Vec3 {
    Vec3::new(
        rng.normal(sigma.x),
        rng.normal(sigma.y),
        rng.normal(sigma.z),
    )
}

/// Inertial measurement unit (accelerometer + gyro triad), one unit.
#[derive(Debug, Clone)]
pub struct Imu {
    rng: Rng,
    /// `Exp(m)` of the unit's misalignment, `None` when it is zero.
    misalignment: Option<Quat>,
    accel_white: f64,
    gyro_white: f64,
    accel_rw: f64,
    gyro_rw: f64,
    /// Current accelerometer bias, body [m/s^2].
    pub accel_bias: Vec3,
    /// Current gyro bias, body [rad/s].
    pub gyro_bias: Vec3,
    sum_sf: Vec3,
    sum_rate: Vec3,
    count: u32,
    last_sf: Vec3,
    last_rate: Vec3,
}

impl Imu {
    /// IMU unit `unit` (0 = A), whose frames average over `frame_dt` seconds.
    pub fn new(v: &VehicleConfig, p: &SensorParams, seed: u64, frame_dt: f64, unit: usize) -> Self {
        let s = p.noise_scale;
        let imu = &v.sensors.imu;
        let mut rng = Rng::new(seed, stream::unit(stream::IMU, unit));
        let accel_bias = noise3(
            &mut rng,
            Vec3::new(1.0, 1.0, 1.0) * (imu.accel_bias_instability_mps2 * s),
        );
        let gyro_bias = noise3(
            &mut rng,
            Vec3::new(1.0, 1.0, 1.0) * (imu.gyro_bias_instability_radps * s),
        );
        let sqrt_t = frame_dt.sqrt();
        let mut out = Self {
            rng,
            misalignment: None,
            accel_white: s * imu.accel_noise_density_mps2_rthz / sqrt_t,
            gyro_white: s * imu.gyro_noise_density_radps_rthz / sqrt_t,
            accel_rw: s * p.imu.accel_bias_random_walk_mps2_rts * sqrt_t,
            gyro_rw: s * p.imu.gyro_bias_random_walk_radps_rts * sqrt_t,
            accel_bias,
            gyro_bias,
            sum_sf: Vec3::ZERO,
            sum_rate: Vec3::ZERO,
            count: 0,
            last_sf: Vec3::ZERO,
            last_rate: Vec3::ZERO,
        };
        out.set_misalignment(Vec3::from_array(imu.misalignment_rad[unit]));
        out
    }

    /// Sets the unit's misalignment, the rotation vector `m` from body axes
    /// to the unit's axes (`v_unit = R(Exp(m))ᵀ v_body`, docs/nav.md section
    /// 12.3). Zero leaves the samples in body axes bit for bit.
    pub fn set_misalignment(&mut self, m: Vec3) {
        self.misalignment = (m != Vec3::ZERO).then(|| Quat::from_rotation_vector(m));
    }

    /// Adds one physics tick of truth to the averaging window.
    pub fn accumulate(&mut self, specific_force: Vec3, rate: Vec3) {
        self.sum_sf += specific_force;
        self.sum_rate += rate;
        self.count += 1;
        self.last_sf = specific_force;
        self.last_rate = rate;
    }

    /// Seeds the window with the instantaneous truth (used for the frame at tick 0).
    pub fn prime(&mut self, specific_force: Vec3, rate: Vec3) {
        if self.count == 0 {
            self.accumulate(specific_force, rate);
        }
    }

    /// Closes the window: returns (specific force, angular rate) with errors
    /// and advances the bias random walk by one frame.
    pub fn sample(&mut self) -> (Vec3, Vec3) {
        let (sf, rate) = if self.count > 0 {
            let n = f64::from(self.count);
            (self.sum_sf / n, self.sum_rate / n)
        } else {
            (self.last_sf, self.last_rate)
        };
        self.sum_sf = Vec3::ZERO;
        self.sum_rate = Vec3::ZERO;
        self.count = 0;
        let (sf, rate) = match self.misalignment {
            Some(q) => (q.rotate_inv(sf), q.rotate_inv(rate)),
            None => (sf, rate),
        };
        let ones = Vec3::new(1.0, 1.0, 1.0);
        let f = sf + self.accel_bias + noise3(&mut self.rng, ones * self.accel_white);
        let w = rate + self.gyro_bias + noise3(&mut self.rng, ones * self.gyro_white);
        self.accel_bias += noise3(&mut self.rng, ones * self.accel_rw);
        self.gyro_bias += noise3(&mut self.rng, ones * self.gyro_rw);
        (f, w)
    }
}

/// One GNSS fix.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct GnssFix {
    /// Tick at which the fix was measured.
    pub tick: u64,
    /// Antenna position, world [m].
    pub position: Vec3,
    /// Antenna velocity, world [m/s].
    pub velocity: Vec3,
}

/// GNSS receiver with fix rate and latency, one unit.
#[derive(Debug, Clone)]
pub struct Gnss {
    rng: Rng,
    antenna: Vec3,
    pos_sigma: Vec3,
    vel_sigma: f64,
    period_ticks: u64,
    first_fix_tick: u64,
    latency_ticks: u64,
    /// Release tick and fix; `None` is an epoch without a fix (a dropout).
    pending: VecDeque<(u64, Option<GnssFix>)>,
    /// Constant position bias, world [m] (dispersion).
    pub bias: Vec3,
    /// Latest delivered fix.
    pub latest: Option<GnssFix>,
    /// Number of delivered fixes.
    pub fix_count: u32,
    /// The latest epoch delivered a fix (false after an epoch without one).
    pub has_fix: bool,
}

/// Receiver `unit`'s latency [s]: the scenario's `[sensors.gnss] latency_s`
/// for every receiver if it gives one, else the vehicle file's per receiver.
#[must_use]
pub fn gnss_latency_s(v: &VehicleConfig, p: &SensorParams, unit: usize) -> f64 {
    p.gnss.latency_s.unwrap_or(v.sensors.gnss.latency_s[unit])
}

impl Gnss {
    /// Receiver `unit` (0 = A) for a physics rate of `rate_hz` ticks per second.
    pub fn new(v: &VehicleConfig, p: &SensorParams, seed: u64, rate_hz: u32, unit: usize) -> Self {
        let g = &v.sensors.gnss;
        let tick_rate = f64::from(rate_hz);
        Self {
            rng: Rng::new(seed, stream::unit(stream::GNSS, unit)),
            antenna: Vec3::from_array(g.antenna_body_m[unit]),
            pos_sigma: Vec3::from_array(g.position_sigma_m) * p.noise_scale,
            vel_sigma: g.velocity_sigma_mps * p.noise_scale,
            period_ticks: ((tick_rate / g.rate_hz).round() as u64).max(1),
            first_fix_tick: (p.gnss.first_fix_s * tick_rate).round() as u64,
            latency_ticks: (gnss_latency_s(v, p, unit) * tick_rate).round() as u64,
            bias: Vec3::ZERO,
            pending: VecDeque::new(),
            latest: None,
            fix_count: 0,
            has_fix: false,
        }
    }

    /// True if a measurement is taken at `tick`.
    pub fn is_epoch(&self, tick: u64) -> bool {
        tick >= self.first_fix_tick && (tick - self.first_fix_tick) % self.period_ticks == 0
    }

    /// Takes a measurement of the true state at `tick` (call only at epochs).
    pub fn measure(&mut self, tick: u64, s: &State) {
        let fix = self.take(tick, s);
        self.push(tick, Some(fix));
    }

    /// The fix of the true state at `tick`, with noise and bias, not yet
    /// queued (the faults act on it first).
    pub fn take(&mut self, tick: u64, s: &State) -> GnssFix {
        let mut fix = GnssFix {
            tick,
            position: Plant::point_world(s, self.antenna) + noise3(&mut self.rng, self.pos_sigma),
            velocity: Plant::point_velocity(s, self.antenna)
                + noise3(&mut self.rng, Vec3::new(1.0, 1.0, 1.0) * self.vel_sigma),
        };
        if self.bias != Vec3::ZERO {
            fix.position += self.bias;
        }
        fix
    }

    /// Queues the outcome of the epoch at `tick` for delivery one latency
    /// later: a fix, or `None` for an epoch without one.
    pub fn push(&mut self, tick: u64, fix: Option<GnssFix>) {
        self.pending.push_back((tick + self.latency_ticks, fix));
    }

    /// Delivers every fix whose latency has elapsed by `tick`.
    pub fn deliver(&mut self, tick: u64) {
        while let Some(&(release, fix)) = self.pending.front() {
            if release > tick {
                break;
            }
            self.pending.pop_front();
            self.has_fix = fix.is_some();
            if let Some(fix) = fix {
                self.latest = Some(fix);
                self.fix_count = self.fix_count.wrapping_add(1);
            }
        }
    }
}

/// One altimeter sample.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct AltimeterSample {
    /// Tick at which it was taken.
    pub tick: u64,
    /// Measured slant range [m] (`max_range_m` when invalid).
    pub range: f64,
    /// A return within range and incidence, no dropout.
    pub valid: bool,
}

/// Slant-range laser altimeter, beam along body −z.
#[derive(Debug, Clone)]
pub struct Altimeter {
    rng: Rng,
    dropout_rng: Rng,
    mount: Vec3,
    sigma: f64,
    max_range: f64,
    min_cos_incidence: f64,
    dropout_probability: f64,
    period_ticks: u64,
    /// Latest sample, if any.
    pub latest: Option<AltimeterSample>,
    /// Number of samples taken.
    pub count: u32,
    /// Constant range bias [m] (dispersion).
    pub bias: f64,
    /// The latest epoch delivered nothing (a dropout fault): the valid flag
    /// is off and `count` does not move.
    pub silent: bool,
}

impl Altimeter {
    /// Altimeter unit `unit` (0 = A) from the vehicle file, for a physics
    /// rate of `rate_hz` ticks per second.
    pub fn new(v: &VehicleConfig, p: &SensorParams, seed: u64, rate_hz: u32, unit: usize) -> Self {
        let a = &v.sensors.altimeter;
        Self {
            rng: Rng::new(seed, stream::unit(stream::ALTIMETER, unit)),
            dropout_rng: Rng::new(seed, stream::unit(stream::ALTIMETER_DROPOUT, unit)),
            mount: Vec3::from_array(a.mount_body_m[unit]),
            sigma: a.sigma_m * p.noise_scale,
            max_range: a.max_range_m,
            min_cos_incidence: a.max_incidence_rad.cos(),
            dropout_probability: a.dropout_probability,
            period_ticks: ((f64::from(rate_hz) / a.rate_hz).round() as u64).max(1),
            latest: None,
            count: 0,
            bias: 0.0,
            silent: false,
        }
    }

    /// True slant range along body −z from the mount to z = 0, if the beam
    /// hits the ground within the incidence limit.
    pub fn true_range(&self, s: &State) -> Option<f64> {
        let origin = Plant::point_world(s, self.mount);
        let dir_z = -s.q.rotate(Vec3::Z).z;
        if dir_z >= -1e-9 || -dir_z < self.min_cos_incidence {
            return None;
        }
        Some((origin.z / -dir_z).max(0.0))
    }

    /// True if a sample is taken at `tick`.
    pub fn is_epoch(&self, tick: u64) -> bool {
        tick % self.period_ticks == 0
    }

    /// Measured (range, valid).
    pub fn sample(&mut self, s: &State) -> (f64, bool) {
        let noise = self.rng.normal(self.sigma);
        let dropout =
            self.dropout_probability > 0.0 && self.dropout_rng.uniform() < self.dropout_probability;
        match self.true_range(s) {
            Some(r) if r <= self.max_range && !dropout => {
                (biased(r + noise, self.bias).max(0.0), true)
            }
            Some(_) | None => (self.max_range, false),
        }
    }

    /// Takes a sample at `tick` if it is a sampling epoch; returns the latest sample.
    pub fn update(&mut self, tick: u64, s: &State) -> AltimeterSample {
        self.update_with(tick, s, &mut Faults::default(), 0)
    }

    /// [`Self::update`] with the faults of the run acting on this unit
    /// (`unit`, 0 = A).
    pub fn update_with(
        &mut self,
        tick: u64,
        s: &State,
        faults: &mut Faults,
        unit: usize,
    ) -> AltimeterSample {
        if self.is_epoch(tick) || self.latest.is_none() {
            let (mut range, valid) = self.sample(s);
            self.silent = faults.dropped(tick, Sensor::Altimeter, unit);
            if !self.silent {
                let mut r = [range];
                let (acted, gross) = faults.apply(tick, unit, Quantity::Range, &mut r);
                // A physical fault reads like the model, never below 0; a
                // gross word is reported as it is.
                range = if acted && !gross { r[0].max(0.0) } else { r[0] };
                self.latest = Some(AltimeterSample { tick, range, valid });
                self.count = self.count.wrapping_add(1);
            }
        }
        let mut out = self.latest.unwrap_or_default();
        out.valid &= !self.silent;
        out
    }
}

/// White-noise channel (chamber pressure, gimbal resolver).
#[derive(Debug, Clone)]
pub struct NoisyChannel {
    rng: Rng,
    sigma: f64,
}

impl NoisyChannel {
    /// Channel with its own stream.
    pub fn new(seed: u64, stream_id: u64, sigma: f64) -> Self {
        Self {
            rng: Rng::new(seed, stream_id),
            sigma,
        }
    }

    /// `value + N(0, σ)`.
    pub fn sample(&mut self, value: f64) -> f64 {
        value + self.rng.normal(self.sigma)
    }
}

/// What an IMU unit delivered last: specific force, rate and sample count.
#[derive(Debug, Clone, Copy, Default)]
struct ImuOutput {
    sf: [f64; 3],
    rate: [f64; 3],
    count: u32,
}

/// The full sensor suite.
#[derive(Debug, Clone)]
pub struct Sensors {
    /// IMU units A, B, C.
    pub imu: [Imu; SENSOR_UNITS],
    /// GNSS receivers A, B, C.
    pub gnss: [Gnss; SENSOR_UNITS],
    /// Altimeters A, B, C.
    pub altimeter: [Altimeter; SENSOR_UNITS],
    /// The run's sensor faults.
    pub faults: Faults,
    imu_out: [ImuOutput; SENSOR_UNITS],
    calibrated_misalignment: [[f64; 3]; SENSOR_UNITS],
    chamber: NoisyChannel,
    resolver: NoisyChannel,
    chamber_pressure_max: f64,
    max_thrust: f64,
    chamber_bias: f64,
    resolver_bias: [f64; 2],
    leg_closure_m: f64,
}

/// A unit-major `SensorFrame` array (unit u, axis i at index 3u + i).
fn unit_major(units: [[f64; 3]; SENSOR_UNITS]) -> [f64; 9] {
    let mut out = [0.0; 9];
    for (chunk, u) in out.chunks_exact_mut(3).zip(units) {
        chunk.copy_from_slice(&u);
    }
    out
}

/// IMU sample count at physics tick `tick`: one sample per frame, the first
/// (tick 0) counted as 1; wraps at 2^32.
fn tick_count(tick: u64) -> u32 {
    (tick / u64::from(crate::FSW_RATE_DIVIDER)).wrapping_add(1) as u32
}

/// The seed of the sensor-noise streams: `seed` itself for salt 0, else the
/// seed mixed with the salt ([`crate::scenario::SensorParams::noise_salt`]).
#[must_use]
pub fn noise_seed(seed: u64, salt: u64) -> u64 {
    seed ^ salt.wrapping_mul(0x9E37_79B9_7F4A_7C15)
}

impl Sensors {
    /// Sensor suite for a run, with the scenario's fault table.
    pub fn new(
        v: &VehicleConfig,
        p: &SensorParams,
        faults: &[FaultSpec],
        seed: u64,
        rate_hz: u32,
        frame_dt: f64,
    ) -> Self {
        let seed = noise_seed(seed, p.noise_salt);
        Self {
            imu: std::array::from_fn(|u| Imu::new(v, p, seed, frame_dt, u)),
            gnss: std::array::from_fn(|u| Gnss::new(v, p, seed, rate_hz, u)),
            altimeter: std::array::from_fn(|u| Altimeter::new(v, p, seed, rate_hz, u)),
            faults: Faults::new(faults, seed),
            imu_out: [ImuOutput::default(); SENSOR_UNITS],
            calibrated_misalignment: v.sensors.imu.misalignment_rad,
            chamber: NoisyChannel::new(
                seed,
                stream::CHAMBER_PRESSURE,
                v.sensors.chamber_pressure.sigma_pa * p.noise_scale,
            ),
            resolver: NoisyChannel::new(
                seed,
                stream::GIMBAL_RESOLVER,
                p.gimbal_resolver.sigma_rad * p.noise_scale,
            ),
            chamber_pressure_max: v.engine.chamber_pressure_max_pa,
            max_thrust: v.engine.max_thrust_n,
            chamber_bias: 0.0,
            resolver_bias: [0.0; 2],
            leg_closure_m: v.sensors.legs.closure_compression_m,
        }
    }

    /// Applies the sensor-bias part of a dispersion draw: each unit's
    /// receiver and altimeter bias and IMU residual misalignment.
    pub fn apply_dispersion(&mut self, d: &crate::dispersion::Draw) {
        let u = &d.units;
        for k in 0..SENSOR_UNITS {
            self.gnss[k].bias = Vec3::from_array(u.gnss_position_bias_m[k]);
            self.altimeter[k].bias = u.altimeter_bias_m[k];
            self.imu[k].set_misalignment(
                Vec3::from_array(self.calibrated_misalignment[k])
                    + Vec3::from_array(u.imu_misalignment_rad[k]),
            );
        }
        self.chamber_bias = d.chamber_pressure_bias_pa;
        self.resolver_bias = d.gimbal_resolver_bias_rad;
    }

    /// Seeds every IMU unit's window with the instantaneous truth (the frame at tick 0).
    pub fn prime_imu(&mut self, specific_force: Vec3, rate: Vec3) {
        for imu in &mut self.imu {
            imu.prime(specific_force, rate);
        }
    }

    /// Adds one physics tick of truth to every IMU unit's window: the
    /// specific force at each unit's mount and the body rate.
    pub fn accumulate_imu(&mut self, specific_force: [Vec3; SENSOR_UNITS], rate: Vec3) {
        for (imu, sf) in self.imu.iter_mut().zip(specific_force) {
            imu.accumulate(sf, rate);
        }
    }

    /// True if the receivers measure at `tick` (they share their epochs).
    pub fn is_gnss_epoch(&self, tick: u64) -> bool {
        self.gnss[0].is_epoch(tick)
    }

    /// Every receiver measures the true state at `tick` (call only at
    /// epochs); the faults act on each fix before it is queued.
    pub fn measure_gnss(&mut self, tick: u64, s: &State) {
        for (u, g) in self.gnss.iter_mut().enumerate() {
            let mut fix = g.take(tick, s);
            if self.faults.dropped(tick, Sensor::Gnss, u) {
                g.push(tick, None);
                continue;
            }
            let mut p = fix.position.to_array();
            let mut v = fix.velocity.to_array();
            if self.faults.apply(tick, u, Quantity::Position, &mut p).0 {
                fix.position = Vec3::from_array(p);
            }
            if self.faults.apply(tick, u, Quantity::Velocity, &mut v).0 {
                fix.velocity = Vec3::from_array(v);
            }
            g.push(tick, Some(fix));
        }
    }

    /// Arms the faults whose event comes at `tick` ([`Faults::observe`]).
    pub fn observe(
        &mut self,
        tick: u64,
        mode: FlightMode,
        liftoff_met_s: Option<f64>,
        base_height_m: f64,
        vertical_speed_mps: f64,
    ) {
        if !self.faults.is_empty() {
            self.faults
                .observe(tick, mode, liftoff_met_s, base_height_m, vertical_speed_mps);
        }
    }

    fn imu_unit(&mut self, tick: u64, u: usize) -> (ImuOutput, bool) {
        let (sf, rate) = self.imu[u].sample();
        if self.faults.dropped(tick, Sensor::Imu, u) {
            return (self.imu_out[u], false);
        }
        let mut out = ImuOutput {
            sf: sf.to_array(),
            rate: rate.to_array(),
            count: tick_count(tick),
        };
        self.faults.apply(tick, u, Quantity::Accel, &mut out.sf);
        self.faults.apply(tick, u, Quantity::Gyro, &mut out.rate);
        self.imu_out[u] = out;
        (out, true)
    }

    /// Builds the `SensorFrame` for the state at `tick`; `leg_compression_m`
    /// is each leg's compression in the order of the leg layout.
    ///
    /// Every unit is its own model (docs/fdir.md section 3.2), with its
    /// faults. A leg switch is closed when its leg is compressed beyond
    /// `[sensors.legs] closure_compression_m`, unless a fault holds it.
    pub fn frame(
        &mut self,
        tick: u64,
        s: &State,
        thrust_n: f64,
        gimbal: [f64; 2],
        leg_compression_m: &[f64],
    ) -> SensorFrame {
        let mut imu = [ImuOutput::default(); SENSOR_UNITS];
        let mut imu_valid = [false; SENSOR_UNITS];
        for u in 0..SENSOR_UNITS {
            self.gnss[u].deliver(tick);
            (imu[u], imu_valid[u]) = self.imu_unit(tick, u);
        }
        let alt: [AltimeterSample; SENSOR_UNITS] =
            std::array::from_fn(|u| self.altimeter[u].update_with(tick, s, &mut self.faults, u));
        let fix: [GnssFix; SENSOR_UNITS] =
            std::array::from_fn(|u| self.gnss[u].latest.unwrap_or_default());
        let pc_true = if self.max_thrust > 0.0 {
            self.chamber_pressure_max * thrust_n / self.max_thrust
        } else {
            0.0
        };
        let gnss = &self.gnss;
        let gnss_time = |u: usize| {
            if gnss[u].latest.is_some() {
                crate::met_us(fix[u].tick)
            } else {
                0
            }
        };
        let mut leg_contact = [false; crate::config::MAX_LEGS as usize];
        for (i, (closed, &c)) in leg_contact.iter_mut().zip(leg_compression_m).enumerate() {
            *closed = self.faults.leg(tick, i, c > self.leg_closure_m);
        }
        SensorFrame {
            imu_specific_force_mps2: unit_major(imu.map(|o| o.sf)),
            imu_angular_rate_radps: unit_major(imu.map(|o| o.rate)),
            imu_valid,
            imu_count: imu.map(|o| o.count),
            gnss_position_m: unit_major(fix.map(|f| f.position.to_array())),
            gnss_velocity_mps: unit_major(fix.map(|f| f.velocity.to_array())),
            gnss_valid: std::array::from_fn(|u| gnss[u].latest.is_some() && gnss[u].has_fix),
            gnss_fix_count: std::array::from_fn(|u| gnss[u].fix_count),
            gnss_time_met_us: std::array::from_fn(gnss_time),
            altimeter_range_m: alt.map(|a| a.range),
            altimeter_valid: alt.map(|a| a.valid),
            altimeter_count: std::array::from_fn(|u| self.altimeter[u].count),
            altimeter_time_met_us: alt.map(|a| crate::met_us(a.tick)),
            leg_contact,
            engine_chamber_pressure_pa: biased(self.chamber.sample(pc_true), self.chamber_bias),
            gimbal_angle_meas_rad: [
                biased(self.resolver.sample(gimbal[0]), self.resolver_bias[0]),
                biased(self.resolver.sample(gimbal[1]), self.resolver_bias[1]),
            ],
        }
    }
}

#[cfg(test)]
mod noise_seed_tests {
    use super::noise_seed;

    #[test]
    fn salt_zero_keeps_the_seed_and_salts_differ() {
        for seed in [0, 1, 7, u64::MAX] {
            assert_eq!(noise_seed(seed, 0), seed);
            assert_ne!(noise_seed(seed, 1), seed);
            assert_ne!(noise_seed(seed, 1), noise_seed(seed, 2));
        }
        // Not a seed shift: salt 1 on seed 1 is not seed 0 or 2.
        assert!(![0, 2].contains(&noise_seed(1, 1)));
    }
}
