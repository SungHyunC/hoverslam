//! Unit A is the stage-2 sensor (docs/fdir.md FDIR-1): with redundant units
//! and their per-unit models, unit A's samples stay those of the stage-2
//! simulator bit for bit. The hashes below are of unit A's `SensorFrame`
//! fields (and the leg, chamber-pressure and resolver fields) over whole
//! built-in flights of the dispersed scenarios, as the stage-3 stub on main
//! (29c2aeb) produced them. The dispersed flights move every mount with the
//! CoM offset and draw every bias, so they cover unit A's lever arm and its
//! dispersed biases.

use hs_msgs::SensorFrame;
use hs_sim::config::VehicleConfig;
use hs_sim::control::{BuiltinController, FlightComputer};
use hs_sim::scenario::Scenario;
use hs_sim::sim::Simulation;

/// FNV-1a 64 over unit A's fields of every frame of a built-in flight.
fn unit_a_hash(text: &str, seed: u64) -> (u64, usize) {
    let v = VehicleConfig::baseline();
    let s = Scenario::parse(text).unwrap();
    let mut sim = Simulation::new(&v, &s, seed);
    let mut c = BuiltinController::new(&v, &s.mission);
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    let mut put = |x: u64| {
        for b in x.to_le_bytes() {
            h ^= u64::from(b);
            h = h.wrapping_mul(0x0000_0100_0000_01b3);
        }
    };
    let mut frames = 0;
    for _ in 0..s.duration_ticks() {
        if sim.end().is_some() {
            break;
        }
        if sim.tick() % 10 == 0 {
            let f: SensorFrame = sim.sensor_frame();
            for x in f.imu_specific_force_mps2[..3]
                .iter()
                .chain(&f.imu_angular_rate_radps[..3])
                .chain(&f.gnss_position_m[..3])
                .chain(&f.gnss_velocity_mps[..3])
                .chain(&f.altimeter_range_m[..1])
                .chain(std::iter::once(&f.engine_chamber_pressure_pa))
                .chain(&f.gimbal_angle_meas_rad)
            {
                put(x.to_bits());
            }
            for x in [
                u64::from(f.imu_valid[0]),
                u64::from(f.imu_count[0]),
                u64::from(f.gnss_valid[0]),
                u64::from(f.gnss_fix_count[0]),
                f.gnss_time_met_us[0],
                u64::from(f.altimeter_valid[0]),
                u64::from(f.altimeter_count[0]),
                f.altimeter_time_met_us[0],
            ] {
                put(x);
            }
            for &l in &f.leg_contact {
                put(u64::from(l));
            }
            let cmd = c.cycle(&f, &sim.truth()).unwrap();
            sim.command(cmd);
            frames += 1;
        }
        sim.step();
    }
    (h, frames)
}

#[test]
fn unit_a_samples_are_the_stage_2_samples() {
    let cases = [
        (
            "hover_dispersed",
            include_str!("../scenarios/hover_dispersed.toml"),
            1,
            GOLDEN_HOVER_DISPERSED_SEED_1,
        ),
        (
            "precision_landing",
            include_str!("../scenarios/precision_landing.toml"),
            2,
            GOLDEN_PRECISION_SEED_2,
        ),
    ];
    for (name, text, seed, (want_hash, want_frames)) in cases {
        let (hash, frames) = unit_a_hash(text, seed);
        eprintln!("{name} seed {seed}: unit A hash {hash:#018X} over {frames} frames");
        assert_eq!(frames, want_frames, "{name}");
        // Bit-identical replay holds on the CI target (src/rng.rs).
        if cfg!(all(target_os = "linux", target_arch = "x86_64")) {
            assert_eq!(
                hash, want_hash,
                "{name} seed {seed}: unit A hash {hash:#018X}"
            );
        }
    }
}

/// (hash, frames) on main 29c2aeb, x86_64 Linux.
const GOLDEN_HOVER_DISPERSED_SEED_1: (u64, usize) = (0xA0FB_3BD9_5BDF_3329, 3621);
/// (hash, frames) on main 29c2aeb, x86_64 Linux.
const GOLDEN_PRECISION_SEED_2: (u64, usize) = (0x590D_909F_DF1D_562A, 4744);
