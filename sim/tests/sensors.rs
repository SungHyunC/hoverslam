//! Sensor noise statistics, rates, latency and validity.

use hs_msgs::{ActuatorCommand, SensorFrame};
use hs_sim::config::VehicleConfig;
use hs_sim::dynamics::{Plant, State};
use hs_sim::math::{Quat, Vec3};
use hs_sim::scenario::{Scenario, SensorParams};
use hs_sim::sensors::{Altimeter, Gnss, Imu};
use hs_sim::sim::Simulation;

struct Stats {
    n: f64,
    sum: f64,
    sum_sq: f64,
}

impl Stats {
    fn new() -> Self {
        Self {
            n: 0.0,
            sum: 0.0,
            sum_sq: 0.0,
        }
    }
    fn add(&mut self, x: f64) {
        self.n += 1.0;
        self.sum += x;
        self.sum_sq += x * x;
    }
    fn mean(&self) -> f64 {
        self.sum / self.n
    }
    fn sd(&self) -> f64 {
        (self.sum_sq / self.n - self.mean() * self.mean()).sqrt()
    }
}

fn params_without_bias_walk() -> SensorParams {
    let mut p = SensorParams::default();
    p.imu.accel_bias_random_walk_mps2_rts = 0.0;
    p.imu.gyro_bias_random_walk_radps_rts = 0.0;
    p
}

#[test]
fn imu_white_noise_matches_noise_density() {
    let v = VehicleConfig::baseline();
    let p = params_without_bias_walk();
    let mut imu = Imu::new(&v, &p, 5, 0.01, 0);
    let bias_a = imu.accel_bias;
    let bias_g = imu.gyro_bias;
    let truth_sf = Vec3::new(0.1, -0.2, 9.8);
    let truth_rate = Vec3::new(0.01, 0.0, -0.02);
    let (mut ax, mut gz) = (Stats::new(), Stats::new());
    for _ in 0..50_000 {
        for _ in 0..10 {
            imu.accumulate(truth_sf, truth_rate);
        }
        let (f, w) = imu.sample();
        ax.add(f.x - truth_sf.x);
        gz.add(w.z - truth_rate.z);
    }
    // Averaging white noise of density N over T = 10 ms: sigma = N / sqrt(T).
    let sigma_a = v.sensors.imu.accel_noise_density_mps2_rthz / 0.1;
    let sigma_g = v.sensors.imu.gyro_noise_density_radps_rthz / 0.1;
    assert!(
        (ax.sd() / sigma_a - 1.0).abs() < 0.02,
        "accel sd {} vs {sigma_a}",
        ax.sd()
    );
    assert!(
        (gz.sd() / sigma_g - 1.0).abs() < 0.02,
        "gyro sd {} vs {sigma_g}",
        gz.sd()
    );
    // The mean is the (constant) turn-on bias.
    assert!((ax.mean() - bias_a.x).abs() < 4.0 * sigma_a / ax.n.sqrt());
    assert!((gz.mean() - bias_g.z).abs() < 4.0 * sigma_g / gz.n.sqrt());
}

#[test]
fn imu_turn_on_bias_spread_matches_bias_instability() {
    let v = VehicleConfig::baseline();
    let p = params_without_bias_walk();
    let mut b = Stats::new();
    for seed in 0..4000 {
        let imu = Imu::new(&v, &p, seed, 0.01, 0);
        b.add(imu.accel_bias.y);
    }
    let sigma = v.sensors.imu.accel_bias_instability_mps2;
    assert!(
        (b.sd() / sigma - 1.0).abs() < 0.05,
        "bias sd {} vs {sigma}",
        b.sd()
    );
    assert!(b.mean().abs() < 4.0 * sigma / b.n.sqrt());
}

#[test]
fn imu_bias_random_walk_grows_with_sqrt_time() {
    let v = VehicleConfig::baseline();
    let mut p = SensorParams::default();
    p.imu.gyro_bias_random_walk_radps_rts = 1e-3;
    let mut end = Stats::new();
    for seed in 0..1000 {
        let mut imu = Imu::new(&v, &p, seed, 0.01, 0);
        let b0 = imu.gyro_bias.x;
        for _ in 0..100 {
            imu.accumulate(Vec3::ZERO, Vec3::ZERO);
            imu.sample();
        }
        end.add(imu.gyro_bias.x - b0);
    }
    // 100 frames of 10 ms = 1 s: sd = 1e-3 * sqrt(1 s).
    assert!((end.sd() / 1e-3 - 1.0).abs() < 0.08, "walk sd {}", end.sd());
}

fn hover_state(z: f64) -> State {
    State {
        pos: Vec3::new(1.0, 2.0, z),
        vel: Vec3::new(0.5, -0.3, 1.0),
        q: Quat::IDENTITY,
        omega: Vec3::ZERO,
        mass: 1000.0,
    }
}

#[test]
fn gnss_noise_rate_and_latency() {
    let v = VehicleConfig::baseline();
    let mut p = SensorParams::default();
    p.gnss.latency_s = Some(0.05);
    let mut gnss = Gnss::new(&v, &p, 9, 1000, 0);
    let s = hover_state(10.0);
    let antenna_z = 10.0 + v.sensors.gnss.antenna_body_m[0][2];
    let (mut ex, mut ez, mut evx) = (Stats::new(), Stats::new(), Stats::new());
    let mut fixes = 0;
    for tick in 0..2_000_000u64 {
        if gnss.is_epoch(tick) {
            gnss.measure(tick, &s);
        }
        if tick % 10 == 0 {
            let before = gnss.fix_count;
            gnss.deliver(tick);
            if gnss.fix_count != before {
                fixes += 1;
                // Fix measured at tick - 50 (epochs every 100 ticks).
                assert_eq!(tick % 100, 50, "fix delivered at tick {tick}");
                let f = gnss.latest.unwrap();
                ex.add(f.position.x - 1.0);
                ez.add(f.position.z - antenna_z);
                evx.add(f.velocity.x - 0.5);
            }
        }
    }
    assert_eq!(fixes, 20_000); // 10 Hz over 2000 s
    let g = &v.sensors.gnss;
    assert!(
        (ex.sd() / g.position_sigma_m[0] - 1.0).abs() < 0.03,
        "x sd {}",
        ex.sd()
    );
    assert!(
        (ez.sd() / g.position_sigma_m[2] - 1.0).abs() < 0.03,
        "z sd {}",
        ez.sd()
    );
    assert!(
        (evx.sd() / g.velocity_sigma_mps - 1.0).abs() < 0.03,
        "vx sd {}",
        evx.sd()
    );
    assert!(ex.mean().abs() < 4.0 * g.position_sigma_m[0] / ex.n.sqrt());
}

#[test]
fn altimeter_noise_range_limit_and_slant_geometry() {
    let v = VehicleConfig::baseline();
    let p = SensorParams::default();
    let mut alt = Altimeter::new(&v, &p, 3, 1000, 0);
    let mount = v.sensors.altimeter.mount_body_m[0][2];
    let s = hover_state(20.0);
    let mut e = Stats::new();
    for _ in 0..40_000 {
        let (r, ok) = alt.sample(&s);
        assert!(ok);
        e.add(r - (20.0 + mount));
    }
    let sigma = v.sensors.altimeter.sigma_m;
    assert!((e.sd() / sigma - 1.0).abs() < 0.02, "sd {}", e.sd());
    assert!(e.mean().abs() < 4.0 * sigma / e.n.sqrt());

    // Tilted 25 deg: slant range h / cos(25 deg).
    let tilted = State {
        q: Quat::from_axis_angle(Vec3::X, 25f64.to_radians()),
        ..hover_state(20.0)
    };
    let mount_world_z = Plant::point_world(
        &tilted,
        Vec3::from_array(v.sensors.altimeter.mount_body_m[0]),
    )
    .z;
    let r = alt.true_range(&tilted).unwrap();
    assert!((r - mount_world_z / 25f64.to_radians().cos()).abs() < 1e-12);
    // Beyond the 30 deg incidence limit: no return.
    let steep = State {
        q: Quat::from_axis_angle(Vec3::X, 35f64.to_radians()),
        ..hover_state(20.0)
    };
    assert!(alt.true_range(&steep).is_none());

    // Beyond max range: invalid.
    let (_, ok) = alt.sample(&hover_state(150.0));
    assert!(!ok);
    // Pointing above the horizon: invalid.
    let inverted = State {
        q: Quat::from_axis_angle(Vec3::X, 2.0),
        ..hover_state(20.0)
    };
    assert!(alt.true_range(&inverted).is_none());
}

fn frames(seed: u64, extra: &str, n: usize) -> Vec<SensorFrame> {
    let v = VehicleConfig::baseline();
    let s = Scenario::parse(&format!(
        "[scenario]\nname = \"t\"\nduration_s = 100.0\n{extra}"
    ))
    .unwrap();
    let mut sim = Simulation::new(&v, &s, seed);
    let mut out = Vec::new();
    for _ in 0..n {
        out.push(sim.sensor_frame());
        sim.command(ActuatorCommand::default());
        for _ in 0..10 {
            sim.step();
        }
    }
    out
}

#[test]
fn frames_on_the_pad_read_one_g_up() {
    let fr = frames(4, "", 500);
    let mut fz = Stats::new();
    for f in &fr[1..] {
        fz.add(f.imu_specific_force_mps2[2]);
        assert_eq!(f.imu_valid, [true; 3]);
        assert_eq!(f.altimeter_valid, [true; 3]);
        assert!(f.altimeter_range_m[0] < 0.1);
        // Every leg rests on the pad, its switch closed.
        assert_eq!(
            f.leg_contact,
            [true, true, true, true, false, false, false, false]
        );
    }
    assert!((fz.mean() - 9.80665).abs() < 2e-3, "mean {}", fz.mean());
    // GNSS: first fix at tick 0, delivered after the 50 ms latency.
    assert!(!fr[0].gnss_valid[0]);
    assert!(fr[5].gnss_valid[0]);
    assert_eq!(fr[5].gnss_fix_count, [1; 3]);
    assert_eq!(fr[499].gnss_fix_count, [50; 3]);
}

#[test]
fn noise_scale_zero_gives_perfect_sensors() {
    let fr = frames(4, "[sensors]\nnoise_scale = 0.0", 50);
    let f = &fr[20];
    assert!((f.imu_specific_force_mps2[2] - 9.80665).abs() < 1e-9);
    // Rounding-level contact rates only.
    assert!(f.imu_angular_rate_radps.iter().all(|w| w.abs() < 1e-15));
    assert_eq!(f.engine_chamber_pressure_pa, 0.0);
    assert_eq!(f.gimbal_angle_meas_rad, [0.0; 2]);
}

#[test]
fn chamber_pressure_noise() {
    let fr = frames(8, "", 3000);
    let mut pc = Stats::new();
    for f in &fr {
        pc.add(f.engine_chamber_pressure_pa);
    }
    let sigma = VehicleConfig::baseline().sensors.chamber_pressure.sigma_pa;
    assert!((pc.sd() / sigma - 1.0).abs() < 0.05, "sd {}", pc.sd());
}

#[test]
fn sensor_streams_are_seeded() {
    let a = frames(1, "", 30);
    let b = frames(1, "", 30);
    let c = frames(2, "", 30);
    assert_eq!(a, b);
    assert_ne!(a, c);
}

#[test]
fn altimeter_rate_and_dropouts_follow_the_vehicle_file() {
    let mut v = VehicleConfig::baseline();
    v.sensors.altimeter.rate_hz = 20.0;
    v.sensors.altimeter.dropout_probability = 0.25;
    let p = SensorParams::default();
    let s = hover_state(20.0);
    let mut alt = Altimeter::new(&v, &p, 9, 1000, 0);
    let mut dropouts = 0u32;
    // Frames every 10 ticks; a 20 Hz sensor samples every 50 ticks.
    for frame in 0..20_000u64 {
        let tick = frame * 10;
        let sample = alt.update(tick, &s);
        assert_eq!(sample.tick, tick - tick % 50);
        assert_eq!(u64::from(alt.count), frame / 5 + 1);
        if tick % 50 == 0 && !sample.valid {
            dropouts += 1;
        }
    }
    let rate = f64::from(dropouts) / 4000.0;
    assert!((rate - 0.25).abs() < 0.03, "dropout rate {rate}");

    // Dropouts come from their own stream: the noise of the samples that
    // return is the same as without dropouts.
    let mut clean = Altimeter::new(&VehicleConfig::baseline(), &p, 9, 1000, 0);
    let mut lossy = Altimeter::new(&v, &p, 9, 1000, 0);
    for _ in 0..1000 {
        let (a, _) = clean.sample(&s);
        let (b, ok) = lossy.sample(&s);
        if ok {
            assert_eq!(a, b);
        }
    }
}

#[test]
fn vehicle_file_rejects_bad_altimeter_specs() {
    let base = include_str!("../../config/vehicle.toml");
    for (from, to) in [
        ("rate_hz = 100.0", "rate_hz = 30.0"),
        ("rate_hz = 100.0", "rate_hz = 200.0"),
        ("dropout_probability = 0.0", "dropout_probability = 1.5"),
        (
            "max_incidence_rad = 0.5235987755982988",
            "max_incidence_rad = 2.0",
        ),
        ("schema_version = 4", "schema_version = 2"),
        ("leg_count = 4", "leg_count = 2"),
        ("leg_count = 4", "leg_count = 9"),
        (
            "first_leg_azimuth_rad = 0.7853981633974483",
            "first_leg_azimuth_rad = nan",
        ),
    ] {
        assert!(base.contains(from), "{from}");
        assert!(
            VehicleConfig::parse(&base.replace(from, to)).is_err(),
            "{to} accepted"
        );
    }
    assert!(VehicleConfig::parse(&base.replace("rate_hz = 100.0", "rate_hz = 25.0")).is_ok());
}

#[test]
fn a_schema_2_vehicle_file_says_the_leg_layout_moved() {
    // A schema-2 file has no leg layout in [geometry]; the schema is reported, not the key.
    let base = include_str!("../../config/vehicle.toml");
    let old: String = base
        .replace("schema_version = 4", "schema_version = 2")
        .lines()
        .filter(|l| !l.starts_with("leg_count") && !l.starts_with("first_leg_azimuth_rad"))
        .map(|l| format!("{l}\n"))
        .collect();
    let err = format!("{:#}", VehicleConfig::parse(&old).unwrap_err());
    assert!(
        err.contains("unsupported vehicle schema_version 2 (this build reads 4)"),
        "{err}"
    );
    assert!(err.contains("schema 2 is no longer supported"), "{err}");
    assert!(
        err.contains("moved from the scenario's [contact] to [geometry]"),
        "{err}"
    );
}
