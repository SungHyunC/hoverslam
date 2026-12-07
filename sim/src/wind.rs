//! Wind: a steady component plus seeded first-order Gauss-Markov gusts.
//!
//! Each world axis carries an independent gust process
//! `g[k+1] = a g[k] + σ sqrt(1 − a²) w[k]`, `a = exp(−dt/τ)`, `w ~ N(0, 1)`,
//! which is stationary with standard deviation σ and correlation time τ.
//! The process starts in its stationary distribution, so there is no
//! start-up transient.

use crate::math::Vec3;
use crate::rng::{stream, Rng};
use crate::scenario::Wind as WindParams;

/// Wind state.
#[derive(Debug, Clone)]
pub struct Wind {
    steady: Vec3,
    sigma: Vec3,
    a: f64,
    b: f64,
    gust: Vec3,
    rng: Rng,
}

impl Wind {
    /// Wind for a run with `seed`, stepped every `dt` seconds.
    pub fn new(p: &WindParams, seed: u64, dt: f64) -> Self {
        let mut rng = Rng::new(seed, stream::WIND);
        let sigma = Vec3::from_array(p.gust_sigma_mps);
        let a = (-dt / p.gust_time_constant_s).exp();
        let b = (1.0 - a * a).sqrt();
        let gust = Vec3::new(
            rng.normal(sigma.x),
            rng.normal(sigma.y),
            rng.normal(sigma.z),
        );
        Self {
            steady: Vec3::from_array(p.steady_mps),
            sigma,
            a,
            b,
            gust,
            rng,
        }
    }

    /// Current wind velocity, world [m/s].
    pub fn velocity(&self) -> Vec3 {
        self.steady + self.gust
    }

    /// Advances the gust process by one step.
    pub fn step(&mut self) {
        let w = Vec3::new(
            self.rng.normal(self.sigma.x),
            self.rng.normal(self.sigma.y),
            self.rng.normal(self.sigma.z),
        );
        self.gust = self.gust * self.a + w * self.b;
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
        let mut w = Wind::new(&p, 1, 0.001);
        for _ in 0..100 {
            w.step();
        }
        assert_eq!(w.velocity(), Vec3::new(3.0, -1.0, 0.0));
    }

    #[test]
    fn gust_statistics_match_parameters() {
        let p = WindParams {
            steady_mps: [0.0; 3],
            gust_sigma_mps: [2.0, 0.0, 0.0],
            gust_time_constant_s: 0.5,
        };
        let mut w = Wind::new(&p, 11, 0.01);
        let n = 400_000;
        let (mut s, mut s2) = (0.0, 0.0);
        for _ in 0..n {
            w.step();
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
}
