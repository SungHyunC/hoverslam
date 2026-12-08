//! No input makes the filter panic: every frame is processed or ignored
//! (docs/nav.md section 4.2), whatever its values and order. Tests build with
//! overflow checks, so this also covers the counters and the time arithmetic.

use hs_nav::{Frame, NavFilter, Params};
use hs_sensorlog::NavRecord;
use serde::Deserialize;

#[derive(Deserialize)]
struct Vector {
    params: Params,
    frames: Vec<Frame>,
}

fn vector() -> Vector {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../interface/nav/reference_vector.json"
    );
    serde_json::from_str(&std::fs::read_to_string(path).unwrap()).unwrap()
}

/// xorshift64*: deterministic, so a failure reproduces.
struct Rng(u64);

impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }

    fn chance(&mut self, percent: u64) -> bool {
        self.next() % 100 < percent
    }

    fn f64(&mut self) -> f64 {
        const SPECIAL: [f64; 12] = [
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::MAX,
            f64::MIN,
            0.0,
            -0.0,
            f64::MIN_POSITIVE,
            5e-324,
            1e150,
            -1e-150,
            9.80665,
        ];
        if self.chance(50) {
            SPECIAL[self.below(SPECIAL.len())]
        } else {
            f64::from_bits(self.next())
        }
    }

    fn u64(&mut self) -> u64 {
        const SPECIAL: [u64; 5] = [0, 1, u64::MAX, u64::MAX - 1, 1 << 63];
        if self.chance(50) {
            SPECIAL[self.below(SPECIAL.len())]
        } else {
            self.next()
        }
    }

    fn u32(&mut self) -> u32 {
        (self.u64() >> 32) as u32
    }

    fn vec3(&mut self) -> [f64; 3] {
        [self.f64(), self.f64(), self.f64()]
    }
}

/// Sets one field of `f` to an arbitrary value.
fn perturb(f: &mut Frame, rng: &mut Rng) {
    let i = rng.below(14);
    let k = rng.below(3);
    match i {
        0 => f.tick = rng.u64(),
        1 => f.met_us = rng.u64(),
        2 => f.imu_valid = !f.imu_valid,
        3 => f.imu_specific_force_mps2[k] = rng.f64(),
        4 => f.imu_angular_rate_radps[k] = rng.f64(),
        5 => f.gnss_position_m[k] = rng.f64(),
        6 => f.gnss_velocity_mps[k] = rng.f64(),
        7 => f.gnss_valid = !f.gnss_valid,
        8 => f.gnss_fix_count = rng.u32(),
        9 => f.gnss_time_met_us = rng.u64(),
        10 => f.altimeter_range_m = rng.f64(),
        11 => f.altimeter_valid = !f.altimeter_valid,
        12 => f.altimeter_count = rng.u32(),
        _ => f.altimeter_time_met_us = rng.u64(),
    }
}

fn random_frame(rng: &mut Rng) -> Frame {
    Frame {
        tick: rng.u64(),
        met_us: rng.u64(),
        imu_valid: rng.chance(50),
        imu_specific_force_mps2: rng.vec3(),
        imu_angular_rate_radps: rng.vec3(),
        gnss_position_m: rng.vec3(),
        gnss_velocity_mps: rng.vec3(),
        gnss_valid: rng.chance(50),
        gnss_fix_count: rng.u32(),
        gnss_time_met_us: rng.u64(),
        altimeter_range_m: rng.f64(),
        altimeter_valid: rng.chance(50),
        altimeter_count: rng.u32(),
        altimeter_time_met_us: rng.u64(),
    }
}

/// Runs `frames` and checks what holds for any input.
fn run(params: &Params, frames: &[Frame], what: &str) {
    let mut nav = NavFilter::new(params.clone()).unwrap();
    let mut prev = NavRecord::default();
    for (n, f) in frames.iter().enumerate() {
        let r = nav.step(f);
        assert_eq!((r.tick, r.met_us), (f.tick, f.met_us), "{what}, frame {n}");
        assert!(r.nav_status <= 4, "{what}, frame {n}");
        for c in 0..r.counts.len() {
            assert!(
                r.counts[c] >= prev.counts[c],
                "{what}, frame {n}: counter {c} decreased"
            );
        }
        prev = r.clone();
    }
}

/// Parameter sets at the limits of section 9.2.
fn param_variants(base: &Params) -> Vec<(&'static str, Params)> {
    let mut short = base.clone();
    short.lag_frames = 1;
    short.alignment_frames = 1;
    short.zupt_window_frames = 1;
    short.gnss_reject_limit = 1;
    short.confirm_fixes = 1;
    short.max_imu_hold_frames = 1;
    let mut long = base.clone();
    long.lag_frames = hs_nav::MAX_LAG_FRAMES as u32;
    long.max_gnss_latency_s = 0.6;
    vec![
        ("vector params", base.clone()),
        ("limits 1", short),
        ("lag 64", long),
    ]
}

#[test]
fn perturbed_values_do_not_panic() {
    let v = vector();
    for (name, params) in param_variants(&v.params) {
        for seed in 1..=6u64 {
            let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
            let mut frames = v.frames.clone();
            for f in &mut frames {
                if rng.chance(8) {
                    for _ in 0..=rng.below(3) {
                        perturb(f, &mut rng);
                    }
                }
            }
            run(&params, &frames, &format!("{name}, seed {seed}"));
        }
    }
}

#[test]
fn reordered_repeated_and_dropped_frames_do_not_panic() {
    let v = vector();
    for (name, params) in param_variants(&v.params) {
        for seed in 1..=6u64 {
            let mut rng = Rng(seed.wrapping_mul(0xD1B5_4A32_D192_ED03));
            let mut frames = Vec::with_capacity(v.frames.len() * 2);
            let mut i = 0;
            while i < v.frames.len() {
                match rng.below(20) {
                    // Repeat the frame, or an earlier one.
                    0 => frames.push(v.frames[i.saturating_sub(rng.below(8))].clone()),
                    // Swap with the next.
                    1 if i + 1 < v.frames.len() => {
                        frames.push(v.frames[i + 1].clone());
                        frames.push(v.frames[i].clone());
                        i += 1;
                    }
                    // Drop a run of frames (a gap in MET).
                    2 => i += rng.below(30),
                    _ => frames.push(v.frames[i].clone()),
                }
                i += 1;
            }
            run(&params, &frames, &format!("{name}, seed {seed}"));
        }
    }
}

#[test]
fn arbitrary_frames_do_not_panic() {
    let v = vector();
    for (name, params) in param_variants(&v.params) {
        for seed in 1..=4u64 {
            let mut rng = Rng(seed.wrapping_mul(0x94D0_49BB_1331_11EB));
            // Random frames, then the vector's frames: the filter must keep
            // processing frames after any garbage.
            let mut frames: Vec<Frame> = (0..500).map(|_| random_frame(&mut rng)).collect();
            frames.extend(v.frames.iter().cloned());
            run(&params, &frames, &format!("{name}, seed {seed}"));
            // Mostly valid frames with arbitrary values in the measurements.
            let frames: Vec<Frame> = v
                .frames
                .iter()
                .map(|f| {
                    let mut f = f.clone();
                    f.gnss_position_m = rng.vec3();
                    f.altimeter_range_m = rng.f64();
                    f
                })
                .collect();
            run(
                &params,
                &frames,
                &format!("{name}, wild measurements, seed {seed}"),
            );
        }
    }
}

#[test]
fn a_frame_at_the_end_of_time_is_processed() {
    let v = vector();
    let mut frames = v.frames.clone();
    let last = frames.last().unwrap().clone();
    for met in [u64::MAX - 1, u64::MAX] {
        let mut f = last.clone();
        f.met_us = met;
        f.tick = met;
        f.gnss_time_met_us = met;
        f.altimeter_time_met_us = met;
        f.gnss_fix_count = f.gnss_fix_count.wrapping_add(1);
        f.altimeter_count = f.altimeter_count.wrapping_add(1);
        frames.push(f);
    }
    run(&v.params, &frames, "end of time");
}
