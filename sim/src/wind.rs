//! Wind: a steady component, seeded first-order Gauss-Markov gusts and
//! optional continuous turbulence (Dryden, low-altitude form).
//!
//! **Gusts.** Each world axis carries an independent gust process
//! `g[k+1] = a g[k] + σ sqrt(1 − a²) w[k]`, `a = exp(−dt/τ)`, `w ~ N(0, 1)`,
//! which is stationary with standard deviation σ and correlation time τ.
//! The process starts in its stationary distribution, so there is no
//! start-up transient.
//!
//! **Turbulence** (`[wind.turbulence] model = "dryden"`): the Dryden
//! low-altitude model of MIL-F-8785C §3.7.2, scale lengths and intensities
//! included (h in feet, valid 10 ft ≤ h ≤ 1000 ft). MIL-HDBK-1797 writes the
//! same spectra with `2 L_w = h` and `L_u = 2 L_v`; this is the 8785C
//! convention throughout, so `L_w = h` is not a mistake for `h/2`:
//!
//! ```text
//! L_w = h            L_u = L_v = h / (0.177 + 0.000823 h)^1.2
//! σ_w = 0.1 W20      σ_u = σ_v = σ_w / (0.177 + 0.000823 h)^0.4
//! Φ_u(Ω) = σ_u² (2 L_u / π) / (1 + (L_u Ω)²)
//! Φ_v(Ω) = σ_v² (L_v / π) (1 + 3 (L_v Ω)²) / (1 + (L_v Ω)²)²     (w alike)
//! ```
//!
//! `W20` is the mean wind speed 20 ft (6.1 m) above ground. Spatial
//! frequency Ω maps to time through Taylor's frozen-turbulence hypothesis,
//! `ω = Ω V`, with `V` the vehicle's speed through the mean wind field,
//! floored at `min_airspeed_mps` (a hovering vehicle in calm air would
//! otherwise see infinitely slow turbulence). The axes follow the low-altitude
//! convention: u along the horizontal steady-wind direction (world +x when
//! the steady wind is calm), v horizontal to its left, w up.
//!
//! Shaping filters with time constant `T = L / V`, driven by unit white noise:
//!
//! * u: first-order, `u = σ_u z₁`, with `z₁` a unit-variance Gauss-Markov
//!   process of time constant `T_u` (exact discretization, like the gusts);
//! * v and w: `(1 + √3 T s) / (1 + T s)²`, realized as
//!   `y = (σ/√2) (√3 z₁ + (1 − √3) z₂)` with `z₂ = z₁ / (1 + T s)`, which has
//!   exactly the Dryden spectrum and variance σ² (z₂ uses a zero-order-hold
//!   step, accurate while `dt/T ≪ 1`: at the 10 ft clamp `T_w = 3.05 m / V`,
//!   so `dt/T_w ≤ 0.01` for `V ≤ 30 m/s`, where the hold adds about 0.3 % to
//!   the w variance).
//!
//! The filter states start in the stationary joint distribution of the
//! continuous-time filter (`var z₂ = ½`, `cov(z₁, z₂) = ½`; the discrete
//! chain's own stationary moments differ by O(dt/T)). Altitude and airspeed are re-evaluated
//! every step, so σ, L and T follow the flight. Below 10 ft the 10 ft values
//! are used, above 1000 ft the 1000 ft values.

use std::f64::consts::SQRT_2;

use crate::math::Vec3;
use crate::rng::{stream, Rng};
use crate::scenario::{TurbulenceModel, TurbulenceParams, Wind as WindParams};

/// Feet per metre.
const FT_PER_M: f64 = 1.0 / 0.3048;
/// Altitude range of the low-altitude model [ft].
const DRYDEN_MIN_ALT_FT: f64 = 10.0;
const DRYDEN_MAX_ALT_FT: f64 = 1000.0;

/// Dryden low-altitude scale lengths [m] and intensities [m/s] at height
/// `h_m` above ground for a 20 ft wind speed `w20_mps`:
/// `([L_u, L_v, L_w], [σ_u, σ_v, σ_w])`.
pub fn dryden_low_altitude(h_m: f64, w20_mps: f64) -> ([f64; 3], [f64; 3]) {
    let h_ft = (h_m * FT_PER_M).clamp(DRYDEN_MIN_ALT_FT, DRYDEN_MAX_ALT_FT);
    let d = 0.177 + 0.000823 * h_ft;
    let l_uv = h_ft / d.powf(1.2) / FT_PER_M;
    let l_w = h_ft / FT_PER_M;
    let s_w = 0.1 * w20_mps;
    let s_uv = s_w / d.powf(0.4);
    ([l_uv, l_uv, l_w], [s_uv, s_uv, s_w])
}

/// Dryden turbulence state.
#[derive(Debug, Clone)]
pub struct Turbulence {
    w20: f64,
    min_airspeed: f64,
    dt: f64,
    /// Unit axes of u, v, w in world coordinates.
    axes: [Vec3; 3],
    /// First filter state per axis (unit variance).
    z1: [f64; 3],
    /// Second filter state of v and w (index 0 unused).
    z2: [f64; 3],
    /// Current turbulence velocity, world [m/s].
    velocity: Vec3,
    rng: Rng,
}

impl Turbulence {
    /// Turbulence for a run with `seed`, with the u axis along `steady`.
    fn new(p: &TurbulenceParams, steady: Vec3, seed: u64, dt: f64, altitude_m: f64) -> Self {
        let mut rng = Rng::new(seed, stream::TURBULENCE);
        let h = Vec3::new(steady.x, steady.y, 0.0);
        let u = if h.norm() > 1e-6 {
            h / h.norm()
        } else {
            Vec3::X
        };
        let axes = [u, Vec3::Z.cross(u), Vec3::Z];
        let mut z1 = [0.0; 3];
        let mut z2 = [0.0; 3];
        for i in 0..3 {
            z1[i] = rng.gaussian();
            z2[i] = 0.5 * z1[i] + 0.5 * rng.gaussian();
        }
        let mut t = Self {
            w20: p.w20_mps,
            min_airspeed: p.min_airspeed_mps,
            dt,
            axes,
            z1,
            z2,
            velocity: Vec3::ZERO,
            rng,
        };
        t.velocity = t.output(altitude_m);
        t
    }

    fn output(&self, altitude_m: f64) -> Vec3 {
        let (_, sigma) = dryden_low_altitude(altitude_m, self.w20);
        let u = sigma[0] * self.z1[0];
        let k = 3f64.sqrt();
        let v = sigma[1] / SQRT_2 * (k * self.z1[1] + (1.0 - k) * self.z2[1]);
        let w = sigma[2] / SQRT_2 * (k * self.z1[2] + (1.0 - k) * self.z2[2]);
        self.axes[0] * u + self.axes[1] * v + self.axes[2] * w
    }

    /// Advances the filters by one step at height `altitude_m` above ground
    /// and speed `airspeed_mps` through the mean wind.
    fn step(&mut self, altitude_m: f64, airspeed_mps: f64) {
        let (l, _) = dryden_low_altitude(altitude_m, self.w20);
        let v = airspeed_mps.max(self.min_airspeed);
        for i in 0..3 {
            let a = (-self.dt * v / l[i]).exp();
            let b = (1.0 - a * a).sqrt();
            let z1 = self.z1[i];
            if i > 0 {
                self.z2[i] = a * self.z2[i] + (1.0 - a) * z1;
            }
            self.z1[i] = a * z1 + b * self.rng.gaussian();
        }
        self.velocity = self.output(altitude_m);
    }
}

/// Wind state.
#[derive(Debug, Clone)]
pub struct Wind {
    steady: Vec3,
    sigma: Vec3,
    a: f64,
    b: f64,
    gust: Vec3,
    rng: Rng,
    turbulence: Option<Turbulence>,
}

impl Wind {
    /// Wind for a run with `seed`, stepped every `dt` seconds, with the
    /// vehicle starting at height `altitude_m` above ground.
    pub fn new(p: &WindParams, seed: u64, dt: f64, altitude_m: f64) -> Self {
        let mut rng = Rng::new(seed, stream::WIND);
        let sigma = Vec3::from_array(p.gust_sigma_mps);
        let a = (-dt / p.gust_time_constant_s).exp();
        let b = (1.0 - a * a).sqrt();
        let gust = Vec3::new(
            rng.normal(sigma.x),
            rng.normal(sigma.y),
            rng.normal(sigma.z),
        );
        let steady = Vec3::from_array(p.steady_mps);
        let turbulence = match p.turbulence.model {
            TurbulenceModel::None => None,
            TurbulenceModel::Dryden => {
                Some(Turbulence::new(&p.turbulence, steady, seed, dt, altitude_m))
            }
        };
        Self {
            steady,
            sigma,
            a,
            b,
            gust,
            rng,
            turbulence,
        }
    }

    /// Current wind velocity, world [m/s].
    pub fn velocity(&self) -> Vec3 {
        match &self.turbulence {
            None => self.steady + self.gust,
            Some(t) => self.steady + self.gust + t.velocity,
        }
    }

    /// Current turbulence component, world [m/s] (zero without turbulence).
    pub fn turbulence(&self) -> Vec3 {
        self.turbulence.as_ref().map_or(Vec3::ZERO, |t| t.velocity)
    }

    /// Advances gusts and turbulence by one step. `altitude_m` is the
    /// vehicle's height above ground, `vehicle_vel` its world velocity.
    pub fn step(&mut self, altitude_m: f64, vehicle_vel: Vec3) {
        let w = Vec3::new(
            self.rng.normal(self.sigma.x),
            self.rng.normal(self.sigma.y),
            self.rng.normal(self.sigma.z),
        );
        self.gust = self.gust * self.a + w * self.b;
        if let Some(t) = &mut self.turbulence {
            let airspeed = (vehicle_vel - self.steady).norm();
            t.step(altitude_m, airspeed);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn steady_wind_without_gusts_is_constant() {
        let p = WindParams {
            steady_mps: [3.0, -1.0, 0.0],
            ..Default::default()
        };
        let mut w = Wind::new(&p, 1, 0.001, 0.0);
        for _ in 0..100 {
            w.step(10.0, Vec3::ZERO);
        }
        assert_eq!(w.velocity(), Vec3::new(3.0, -1.0, 0.0));
        assert_eq!(w.turbulence(), Vec3::ZERO);
    }

    #[test]
    fn gust_statistics_match_parameters() {
        let p = WindParams {
            steady_mps: [0.0; 3],
            gust_sigma_mps: [2.0, 0.0, 0.0],
            gust_time_constant_s: 0.5,
            ..Default::default()
        };
        let mut w = Wind::new(&p, 11, 0.01, 0.0);
        let n = 400_000;
        let (mut s, mut s2) = (0.0, 0.0);
        for _ in 0..n {
            w.step(0.0, Vec3::ZERO);
            let g = w.velocity().x;
            s += g;
            s2 += g * g;
        }
        let mean = s / n as f64;
        let sd = (s2 / n as f64 - mean * mean).sqrt();
        // 4000 s of data, 8000 correlation times: a few percent of sigma.
        assert!(mean.abs() < 0.1, "mean {mean}");
        assert!((sd - 2.0).abs() < 0.1, "sd {sd}");
        assert_eq!(w.velocity().y, 0.0);
    }

    #[test]
    fn dryden_scales_match_mil_hdbk_1797() {
        // h = 20 ft, W20 = 15 kt (light): sigma_w = 1.5 kt,
        // sigma_u = sigma_w / (0.177 + 0.01646)^0.4, L_u = 20 / (0.19346)^1.2 ft.
        let kt = 0.514_444;
        let (l, s) = dryden_low_altitude(20.0 * 0.3048, 15.0 * kt);
        assert!((s[2] - 1.5 * kt).abs() < 1e-12);
        let d: f64 = 0.177 + 0.000823 * 20.0;
        assert!((s[0] - 1.5 * kt / d.powf(0.4)).abs() < 1e-9);
        assert!((l[0] - 20.0 / d.powf(1.2) * 0.3048).abs() < 1e-9);
        assert!((l[2] - 20.0 * 0.3048).abs() < 1e-9);
        // Below 10 ft the 10 ft values hold.
        assert_eq!(
            dryden_low_altitude(0.5, 5.0),
            dryden_low_altitude(3.048, 5.0)
        );
    }

    fn dryden_run(seed: u64, h: f64, airspeed_steady: f64, n: usize) -> Vec<Vec3> {
        let p = WindParams {
            steady_mps: [0.0, airspeed_steady, 0.0],
            turbulence: TurbulenceParams {
                model: TurbulenceModel::Dryden,
                w20_mps: 10.0,
                min_airspeed_mps: 1.0,
            },
            ..Default::default()
        };
        let mut w = Wind::new(&p, seed, 0.01, h);
        (0..n)
            .map(|_| {
                w.step(h, Vec3::ZERO);
                w.turbulence()
            })
            .collect()
    }

    #[test]
    fn dryden_variance_and_correlation_match_the_spectrum() {
        // h = 5 m, vehicle at rest in a 10 m/s wind along +y: u is world +y,
        // v is world -x, w is up. T_w = 0.5 s, T_u = L_u / 10 ~ 4 s.
        let h = 5.0;
        let n = 600_000; // 6000 s
        let xs = dryden_run(3, h, 10.0, n);
        let (l, sigma) = dryden_low_altitude(h, 10.0);
        let sd = |f: &dyn Fn(&Vec3) -> f64| {
            let m = xs.iter().map(f).sum::<f64>() / n as f64;
            (xs.iter().map(|x| (f(x) - m).powi(2)).sum::<f64>() / n as f64).sqrt()
        };
        let su = sd(&|x| x.y);
        let sv = sd(&|x| -x.x);
        let sw = sd(&|x| x.z);
        assert!((su / sigma[0] - 1.0).abs() < 0.08, "u {su} vs {}", sigma[0]);
        assert!((sv / sigma[1] - 1.0).abs() < 0.08, "v {sv} vs {}", sigma[1]);
        assert!((sw / sigma[2] - 1.0).abs() < 0.04, "w {sw} vs {}", sigma[2]);
        // Longitudinal autocorrelation at lag T_u is 1/e (first-order spectrum).
        let lag = (l[0] / 10.0 / 0.01).round() as usize;
        let c0: f64 = xs.iter().map(|x| x.y * x.y).sum();
        let c1: f64 = xs.windows(lag + 1).map(|w| w[0].y * w[lag].y).sum();
        let r = c1 / c0;
        assert!((r - (-1.0f64).exp()).abs() < 0.08, "rho(T_u) {r}");
        // Vertical: Dryden autocorrelation at lag T is (1 - 1/2) e^-1 = 0.184.
        let lag = (l[2] / 10.0 / 0.01).round() as usize;
        let c0: f64 = xs.iter().map(|x| x.z * x.z).sum();
        let c1: f64 = xs.windows(lag + 1).map(|w| w[0].z * w[lag].z).sum();
        let r = c1 / c0;
        assert!((r - 0.5 * (-1.0f64).exp()).abs() < 0.04, "rho_w(T_w) {r}");
    }

    #[test]
    fn turbulence_is_seeded() {
        let a = dryden_run(5, 10.0, 3.0, 1000);
        let b = dryden_run(5, 10.0, 3.0, 1000);
        let c = dryden_run(6, 10.0, 3.0, 1000);
        assert_eq!(a, b);
        assert_ne!(a, c);
    }
}
