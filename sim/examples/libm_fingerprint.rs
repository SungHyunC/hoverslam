//! libm fingerprint of the Dryden turbulence inputs, for comparing hosts
//! (docs/sil.md, "Determinism").
//!
//! The SIL flights are bit-identical per host but not across CPUs; the first
//! difference seen between CI and a development host is 1 ULP in the IMU
//! specific force when the vehicle crosses the Dryden model's 10 ft clamp,
//! where `powf` and `exp` in `sim/src/wind.rs` start taking new inputs. This
//! prints the bit patterns of exactly those calls over heights from 3.0 to
//! 30.0 m, through the same code (`hs_sim::wind::dryden_low_altitude` and the
//! `exp(-dt v / L)` of the shaping filters), plus a hash per section. Two hosts
//! whose libm gives different results for these inputs print different hashes;
//! the full listing (`--out`) shows the first input that differs.
//!
//! ```text
//! cargo run --release -p hs-sim --example libm_fingerprint -- --out fingerprint.txt
//! ```

use std::fmt::Write as _;
use std::io::Write as _;

use hs_sim::wind::dryden_low_altitude;

/// Feet per metre, as in `sim/src/wind.rs`.
const FT_PER_M: f64 = 1.0 / 0.3048;
/// Physics step [s].
const DT: f64 = 0.001;
/// Speeds through the air mass [m/s]: the 1 m/s floor, the calm scenario's
/// steady wind, the wind variants' 6 m/s and a fast divert.
const SPEEDS: [f64; 4] = [1.0, 2.236_067_977_499_79, 6.0, 12.0];
/// W20 values of the CI scenarios [m/s].
const W20: [f64; 2] = [7.7, 6.0];

/// FNV-1a over the bit patterns.
struct Hash(u64);

impl Hash {
    fn new() -> Self {
        Self(0xcbf2_9ce4_8422_2325)
    }
    fn add(&mut self, x: f64) {
        for b in x.to_bits().to_be_bytes() {
            self.0 ^= u64::from(b);
            self.0 = self.0.wrapping_mul(0x0100_0000_01b3);
        }
    }
}

fn main() -> std::io::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let out = args
        .iter()
        .position(|a| a == "--out")
        .and_then(|i| args.get(i + 1));

    let mut listing = String::new();
    let mut pow_hash = Hash::new();
    let mut exp_hash = Hash::new();
    let mut dryden_hash = Hash::new();
    let mut n = 0_u32;
    // 3.000 m to 30.000 m in 1 mm steps: the clamp (10 ft = 3.048 m) and the
    // hover and divert heights.
    for i in 0..=27_000_u32 {
        let h_m = 3.0 + f64::from(i) * 0.001;
        let h_ft = (h_m * FT_PER_M).clamp(10.0, 1000.0);
        let d = 0.177 + 0.000823 * h_ft;
        let p12 = d.powf(1.2);
        let p04 = d.powf(0.4);
        pow_hash.add(p12);
        pow_hash.add(p04);
        let _ = write!(
            listing,
            "{h_m:.3} d {:016x} pow1.2 {:016x} pow0.4 {:016x}",
            d.to_bits(),
            p12.to_bits(),
            p04.to_bits()
        );
        for (wi, w20) in W20.into_iter().enumerate() {
            let (l, s) = dryden_low_altitude(h_m, w20);
            for x in l.iter().chain(s.iter()) {
                dryden_hash.add(*x);
            }
            if wi == 0 {
                let _ = write!(
                    listing,
                    " L_uv {:016x} L_w {:016x} s_uv {:016x}",
                    l[0].to_bits(),
                    l[2].to_bits(),
                    s[0].to_bits()
                );
            }
            for (vi, v) in SPEEDS.into_iter().enumerate() {
                for li in [l[0], l[2]] {
                    let a = (-DT * v / li).exp();
                    exp_hash.add(a);
                    if wi == 0 && vi == 0 {
                        let _ = write!(listing, " exp {:016x}", a.to_bits());
                    }
                }
            }
        }
        listing.push('\n');
        n += 1;
    }
    // Dense sweeps of the same functions over the ranges the flights reach
    // (d from 10 ft to 100 ft, exp arguments down to -dt * 30 m/s / 3.048 m),
    // so a libm difference that the 1 mm grid misses still shows.
    let mut dense_pow = Hash::new();
    let mut dense_exp = Hash::new();
    const DENSE: u32 = 1_000_000;
    for i in 0..DENSE {
        let t = f64::from(i) / f64::from(DENSE);
        let d = 0.185_23 + t * (0.259_3 - 0.185_23);
        dense_pow.add(d.powf(1.2));
        dense_pow.add(d.powf(0.4));
        dense_exp.add((-0.01 * t).exp());
    }
    println!(
        "libm fingerprint: {n} heights 3.000-30.000 m, W20 {W20:?} m/s, speeds {SPEEDS:?} m/s"
    );
    println!("  pow (d^1.2, d^0.4)              {:016x}", pow_hash.0);
    println!("  exp (-dt v / L)                 {:016x}", exp_hash.0);
    println!("  dryden_low_altitude (L, sigma)  {:016x}", dryden_hash.0);
    println!(
        "  pow, {DENSE} d in [0.18523, 0.2593]   {:016x}",
        dense_pow.0
    );
    println!(
        "  exp, {DENSE} x in [-0.01, 0]          {:016x}",
        dense_exp.0
    );
    if let Some(path) = out {
        std::fs::File::create(path)?.write_all(listing.as_bytes())?;
        println!("  listing: {path}");
    }
    Ok(())
}
