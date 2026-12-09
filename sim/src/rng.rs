//! Seeded, portable random numbers.
//!
//! The simulator implements its own generator (xoshiro256++ seeded through
//! SplitMix64) rather than depending on an external crate, so the random
//! u64 stream for a given seed can never change under a dependency upgrade.
//!
//! Bit-identical replay of a whole run is narrower than that: Gaussian
//! deviates use `f64::ln` and the physics uses `sin_cos`, `exp`, `acos` and
//! `atan2`, which come from the platform math library (glibc libm on Linux).
//! A recorded seed reproduces the run bit for bit on the same target and
//! toolchain family (CI: x86_64 Linux, glibc); on another OS, architecture or
//! libm the last bits can differ and the trajectory then diverges slowly.
//! `tests/golden.rs` pins seed 1 of the hover scenario on the CI target.
//!
//! Each consumer (wind, IMU, GNSS, ...) gets its own independent stream,
//! derived from the run seed and a fixed stream id. Adding a new consumer or
//! drawing more numbers in one model therefore never perturbs the others.

/// Stream ids. Never renumber: that would change every seeded run.
pub mod stream {
    /// Wind gusts.
    pub const WIND: u64 = 1;
    /// IMU noise and bias.
    pub const IMU: u64 = 2;
    /// GNSS noise.
    pub const GNSS: u64 = 3;
    /// Altimeter noise.
    pub const ALTIMETER: u64 = 4;
    /// Chamber-pressure transducer noise.
    pub const CHAMBER_PRESSURE: u64 = 5;
    /// Gimbal resolver noise.
    pub const GIMBAL_RESOLVER: u64 = 6;
    /// Altimeter dropouts (separate from its noise, so a dropout probability of
    /// 0 leaves every other draw unchanged).
    pub const ALTIMETER_DROPOUT: u64 = 7;
    /// Dryden turbulence.
    pub const TURBULENCE: u64 = 8;
    /// Per-run dispersions: each dispersed quantity draws from its own
    /// stream `DISPERSION_BASE + index` (see `crate::dispersion`).
    pub const DISPERSION_BASE: u64 = 0x100;
    /// Redundant units B and C of a sensor kind: see [`unit`].
    pub const UNIT_BASE: u64 = 0x200;
    /// Sensor faults: see [`fault`].
    pub const FAULT_BASE: u64 = 0x300;

    /// The stream of fault `fault` (its index in the scenario's `[[faults]]`
    /// table) on unit `unit` (noise growth, intermittent dropout; see
    /// `crate::faults`): `FAULT_BASE + 4 fault + unit`, one per unit, so a
    /// `unit = "all"` fault draws each unit's samples independently.
    #[must_use]
    pub const fn fault(fault: usize, unit: usize) -> u64 {
        FAULT_BASE + 4 * fault as u64 + unit as u64
    }

    /// The stream of unit `unit` (0 = A, 1 = B, 2 = C) of a per-unit sensor
    /// stream (`IMU`, `GNSS`, `ALTIMETER`, `ALTIMETER_DROPOUT`). Unit A keeps
    /// the stage-2 stream itself, so its samples do not change; units B and C
    /// draw from `UNIT_BASE + 4 stream + unit`, apart from every other stream.
    #[must_use]
    pub const fn unit(stream: u64, unit: usize) -> u64 {
        if unit == 0 {
            stream
        } else {
            UNIT_BASE + 4 * stream + unit as u64
        }
    }
}

/// SplitMix64 step, used to expand a seed into generator state.
fn splitmix64(state: &mut u64) -> u64 {
    *state = state.wrapping_add(0x9E37_79B9_7F4A_7C15);
    let mut z = *state;
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// xoshiro256++ pseudo-random generator with a cached Gaussian deviate.
#[derive(Debug, Clone)]
pub struct Rng {
    s: [u64; 4],
    spare: Option<f64>,
}

impl Rng {
    /// Generator for `stream` of the run seeded with `seed`.
    pub fn new(seed: u64, stream: u64) -> Self {
        let mut sm = seed ^ stream.wrapping_mul(0xD1B5_4A32_D192_ED03);
        let mut s = [0u64; 4];
        for word in &mut s {
            *word = splitmix64(&mut sm);
        }
        if s == [0; 4] {
            s[0] = 1;
        }
        Self { s, spare: None }
    }

    /// Next 64 random bits.
    pub fn next_u64(&mut self) -> u64 {
        let s = &mut self.s;
        let result = s[0].wrapping_add(s[3]).rotate_left(23).wrapping_add(s[0]);
        let t = s[1] << 17;
        s[2] ^= s[0];
        s[3] ^= s[1];
        s[1] ^= s[2];
        s[0] ^= s[3];
        s[2] ^= t;
        s[3] = s[3].rotate_left(45);
        result
    }

    /// Uniform in [0, 1) with 53 bits of resolution.
    pub fn uniform(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 * (1.0 / (1u64 << 53) as f64)
    }

    /// Standard normal deviate (Marsaglia polar method).
    pub fn gaussian(&mut self) -> f64 {
        if let Some(g) = self.spare.take() {
            return g;
        }
        loop {
            let u = 2.0 * self.uniform() - 1.0;
            let v = 2.0 * self.uniform() - 1.0;
            let s = u * u + v * v;
            if s > 0.0 && s < 1.0 {
                let m = (-2.0 * s.ln() / s).sqrt();
                self.spare = Some(v * m);
                return u * m;
            }
        }
    }

    /// Normal deviate with standard deviation `sigma` (0 gives exactly 0).
    pub fn normal(&mut self, sigma: f64) -> f64 {
        if sigma == 0.0 {
            0.0
        } else {
            sigma * self.gaussian()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn streams_are_reproducible_and_distinct() {
        let a: Vec<u64> = (0..4).map(|_| Rng::new(7, 1).next_u64()).collect();
        assert!(a.windows(2).all(|w| w[0] == w[1]));
        let mut x = Rng::new(7, 1);
        let mut y = Rng::new(7, 2);
        let mut z = Rng::new(8, 1);
        let (vx, vy, vz) = (x.next_u64(), y.next_u64(), z.next_u64());
        assert_ne!(vx, vy);
        assert_ne!(vx, vz);
    }

    #[test]
    fn unit_streams_keep_unit_a_and_collide_with_nothing() {
        use super::stream::*;
        let base = [
            WIND,
            IMU,
            GNSS,
            ALTIMETER,
            CHAMBER_PRESSURE,
            GIMBAL_RESOLVER,
            ALTIMETER_DROPOUT,
            TURBULENCE,
        ];
        let mut ids: Vec<u64> = base.to_vec();
        for s in [IMU, GNSS, ALTIMETER, ALTIMETER_DROPOUT] {
            assert_eq!(unit(s, 0), s);
            ids.extend([unit(s, 1), unit(s, 2)]);
        }
        let mut sorted = ids.clone();
        sorted.sort_unstable();
        sorted.dedup();
        assert_eq!(sorted.len(), ids.len(), "{ids:?}");
        // Below the fault streams, above the dispersion streams.
        assert!(ids
            .iter()
            .all(|&i| i < DISPERSION_BASE || (UNIT_BASE..FAULT_BASE).contains(&i)));
    }

    #[test]
    fn known_first_value_is_stable() {
        // Guards the "u64 stream of a seed never changes" promise: if this
        // changes, every recorded seed changes meaning.
        let mut r = Rng::new(1, 0);
        let first = r.next_u64();
        let mut again = Rng::new(1, 0);
        assert_eq!(first, again.next_u64());
        assert_eq!(first, 0xCFC5_D07F_6F03_C29B, "got {first:#X}");
    }

    #[test]
    fn xoshiro_reference_vector() {
        // Reference implementation (Blackman & Vigna) from state {1, 2, 3, 4}.
        let mut r = Rng {
            s: [1, 2, 3, 4],
            spare: None,
        };
        assert_eq!(r.next_u64(), 41_943_041);
        assert_eq!(r.next_u64(), 58_720_359);
    }

    #[test]
    fn gaussian_moments() {
        let mut r = Rng::new(42, 9);
        let n = 200_000;
        let (mut sum, mut sq) = (0.0, 0.0);
        for _ in 0..n {
            let g = r.gaussian();
            sum += g;
            sq += g * g;
        }
        let mean = sum / n as f64;
        let var = sq / n as f64 - mean * mean;
        assert!(mean.abs() < 0.01, "mean {mean}");
        assert!((var - 1.0).abs() < 0.01, "var {var}");
    }

    #[test]
    fn uniform_range() {
        let mut r = Rng::new(3, 3);
        for _ in 0..10_000 {
            let u = r.uniform();
            assert!((0.0..1.0).contains(&u));
        }
    }
}
