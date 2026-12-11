//! Redundant sensor units and their faults (docs/fdir.md sections 3.2 and
//! 6). The flights are built-in ones: the built-in controller flies on the
//! truth, so a sensor fault never changes the trajectory, and a faulty
//! flight's frames can be compared with the fault-free flight's field by
//! field.

use hs_msgs::{ActuatorCommand, SensorFrame};
use hs_sim::config::VehicleConfig;
use hs_sim::control::{BuiltinController, FlightComputer};
use hs_sim::dispersion::Draw;
use hs_sim::math::{Quat, Vec3};
use hs_sim::runner::{run, summarize, RunOptions};
use hs_sim::scenario::Scenario;
use hs_sim::sim::Simulation;

const HOVER: &str = include_str!("../scenarios/hover.toml");

struct Flight {
    frames: Vec<SensorFrame>,
    truth: Vec<[f64; 3]>,
    /// The flight mode at each tick of a frame's first step, as the faults
    /// see it.
    modes: Vec<hs_msgs::FlightMode>,
    sim: Simulation,
}

/// A built-in flight of `base` plus `extra` TOML for `seconds`.
fn fly_on(base: &str, extra: &str, seed: u64, seconds: f64) -> Flight {
    let v = VehicleConfig::baseline();
    let s = Scenario::parse(&format!("{base}\n{extra}")).unwrap();
    let mut sim = Simulation::new(&v, &s, seed);
    let mut c = BuiltinController::new(&v, &s.mission);
    let (mut frames, mut truth, mut modes) = (Vec::new(), Vec::new(), Vec::new());
    let ticks = (seconds * 1000.0) as u64;
    while sim.tick() < ticks {
        if sim.tick() % 10 == 0 {
            let f = sim.sensor_frame();
            let cmd = c.cycle(&f, &sim.truth()).unwrap();
            sim.command(cmd);
            frames.push(f);
            truth.push(sim.state().pos.to_array());
        }
        sim.step();
        if sim.tick() % 10 == 1 {
            modes.push(sim.truth().mode);
        }
    }
    Flight {
        frames,
        truth,
        modes,
        sim,
    }
}

fn fly(extra: &str, seconds: f64) -> Flight {
    fly_on(HOVER, extra, 3, seconds)
}

/// A frame split into the fields of each sensor unit, as bit patterns.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
enum Group {
    Imu(usize),
    Gnss(usize),
    Altimeter(usize),
    Leg(usize),
    Other,
}

/// (group, field name, bits) for every field of a frame.
fn fields(f: &SensorFrame) -> Vec<(Group, &'static str, u64)> {
    let mut out = Vec::new();
    for u in 0..3 {
        for i in 0..3 {
            out.push((
                Group::Imu(u),
                "sf",
                f.imu_specific_force_mps2[3 * u + i].to_bits(),
            ));
            out.push((
                Group::Imu(u),
                "rate",
                f.imu_angular_rate_radps[3 * u + i].to_bits(),
            ));
            out.push((
                Group::Gnss(u),
                "pos",
                f.gnss_position_m[3 * u + i].to_bits(),
            ));
            out.push((
                Group::Gnss(u),
                "vel",
                f.gnss_velocity_mps[3 * u + i].to_bits(),
            ));
        }
        out.push((Group::Imu(u), "valid", u64::from(f.imu_valid[u])));
        out.push((Group::Imu(u), "count", u64::from(f.imu_count[u])));
        out.push((Group::Gnss(u), "valid", u64::from(f.gnss_valid[u])));
        out.push((Group::Gnss(u), "count", u64::from(f.gnss_fix_count[u])));
        out.push((Group::Gnss(u), "time", f.gnss_time_met_us[u]));
        out.push((
            Group::Altimeter(u),
            "range",
            f.altimeter_range_m[u].to_bits(),
        ));
        out.push((
            Group::Altimeter(u),
            "valid",
            u64::from(f.altimeter_valid[u]),
        ));
        out.push((
            Group::Altimeter(u),
            "count",
            u64::from(f.altimeter_count[u]),
        ));
        out.push((Group::Altimeter(u), "time", f.altimeter_time_met_us[u]));
    }
    for (i, &l) in f.leg_contact.iter().enumerate() {
        out.push((Group::Leg(i), "contact", u64::from(l)));
    }
    out.push((Group::Other, "pc", f.engine_chamber_pressure_pa.to_bits()));
    for g in f.gimbal_angle_meas_rad {
        out.push((Group::Other, "gimbal", g.to_bits()));
    }
    out
}

/// The fields that differ between two flights, per frame.
fn differing(a: &Flight, b: &Flight) -> Vec<std::collections::BTreeSet<(Group, &'static str)>> {
    assert_eq!(a.frames.len(), b.frames.len());
    a.frames
        .iter()
        .zip(&b.frames)
        .map(|(x, y)| {
            fields(x)
                .into_iter()
                .zip(fields(y))
                .filter(|(p, q)| p.2 != q.2)
                .map(|(p, _)| (p.0, p.1))
                .collect()
        })
        .collect()
}

const FRAME_S: f64 = 0.01;

/// The first frame that carries a sample taken at or after `met_s`: frame
/// k is built at tick 10k, before that tick's step, so a fault armed at a
/// tick shows from the next frame on.
fn frame_of(met_s: f64) -> usize {
    (met_s / FRAME_S + 1e-6).floor() as usize + 1
}

fn hover_entry(f: &Flight) -> f64 {
    f.sim.faults().records()[0]
        .onset_met_s
        .expect("the fault armed")
}

/// Every kind of fault on every unit of every kind: the fault reaches only
/// that unit's fields of the SensorFrame, the trajectory is unchanged, and
/// the unit is back on its fault-free samples once the fault ends (its own
/// noise streams are drawn as if there were no fault).
#[test]
fn each_fault_reaches_only_its_unit_and_ends_cleanly() {
    let base = fly("", 16.0);
    let kinds = [
        ("imu", "kind = \"value\"\nvalue = 1e300"),
        ("imu", "kind = \"value\"\nquantity = \"gyro\"\nvalue = nan"),
        ("imu", "kind = \"stuck\""),
        (
            "imu",
            "kind = \"bias\"\nquantity = \"accel\"\nmagnitude = [0.5, 0.0, 0.0]",
        ),
        (
            "imu",
            "kind = \"ramp\"\nquantity = \"gyro\"\nmagnitude = 0.05\nramp_s = 2.0",
        ),
        (
            "imu",
            "kind = \"drift\"\nquantity = \"accel\"\naxis = 2\nrate = 0.1",
        ),
        (
            "imu",
            "kind = \"noise\"\nquantity = \"accel\"\nmagnitude = 0.2",
        ),
        ("imu", "kind = \"dropout\""),
        (
            "gnss",
            "kind = \"value\"\nquantity = \"position\"\nvalue = 1e12",
        ),
        ("gnss", "kind = \"stuck\""),
        (
            "gnss",
            "kind = \"bias\"\nquantity = \"position\"\nmagnitude = [15.0, 0.0, 8.0]",
        ),
        (
            "gnss",
            "kind = \"ramp\"\nquantity = \"position\"\nmagnitude = [15.0, 0.0, 8.0]\nramp_s = 60.0",
        ),
        (
            "gnss",
            "kind = \"drift\"\nquantity = \"velocity\"\nrate = [0.0, 0.1, 0.0]",
        ),
        (
            "gnss",
            "kind = \"noise\"\nquantity = \"position\"\nmagnitude = 2.0",
        ),
        ("gnss", "kind = \"dropout\""),
        ("gnss", "kind = \"dropout\"\nprobability = 0.5"),
        ("altimeter", "kind = \"value\"\nvalue = -1.0"),
        ("altimeter", "kind = \"stuck\""),
        ("altimeter", "kind = \"bias\"\nmagnitude = 8.0"),
        (
            "altimeter",
            "kind = \"ramp\"\nmagnitude = -0.4\nramp_s = 1.0",
        ),
        ("altimeter", "kind = \"drift\"\nrate = 0.3"),
        ("altimeter", "kind = \"noise\"\nmagnitude = 0.5"),
        ("altimeter", "kind = \"dropout\""),
    ];
    for (sensor, kind) in kinds {
        for (u, name) in ["A", "B", "C"].into_iter().enumerate() {
            let extra = format!(
                "[[faults]]\nsensor = \"{sensor}\"\nunit = \"{name}\"\n{kind}\nafter = \"HOVER\"\nonset_s = 1.0\nduration_s = 3.0\n"
            );
            let f = fly(&extra, 16.0);
            let what = format!("{sensor} {name}: {kind}");
            assert_eq!(f.truth, base.truth, "{what}: the trajectory moved");
            let own = match sensor {
                "imu" => Group::Imu(u),
                "gnss" => Group::Gnss(u),
                _ => Group::Altimeter(u),
            };
            let onset = hover_entry(&f);
            // A receiver's fault shows on the fixes measured from the onset,
            // and the last faulty fix stays in the frame until the next one
            // arrives: one 100 ms fix period plus the 50 ms latency; a count
            // frozen by a dropout stays behind for good.
            let first = frame_of(onset);
            let end = frame_of(onset + 3.0) + if sensor == "gnss" { 15 } else { 0 };
            let diffs = differing(&base, &f);
            for (k, d) in diffs.iter().enumerate() {
                assert!(
                    d.iter().all(|g| g.0 == own),
                    "{what}: frame {k} differs in {d:?}"
                );
                if k < first || (k > end + 1 && !kind.contains("dropout")) {
                    assert!(
                        d.is_empty(),
                        "{what}: frame {k} differs outside the fault: {d:?} (onset {onset})"
                    );
                }
            }
            assert!(
                diffs[first..=end]
                    .iter()
                    .any(|d| d.iter().any(|g| g.0 == own)),
                "{what}: the fault never showed"
            );
            if kind.contains("dropout") && !kind.contains("probability") {
                // After a dropout only the counts stay behind.
                for (k, (x, y)) in base.frames.iter().zip(&f.frames).enumerate().skip(end + 2) {
                    for (p, q) in fields(x).into_iter().zip(fields(y)) {
                        if p.0 == own && p.1 != "count" {
                            assert_eq!(p.2, q.2, "{what}: frame {k} field {}", p.1);
                        }
                    }
                }
            }
        }
    }
}

fn v3(a: &[f64; 9], u: usize) -> [f64; 3] {
    [a[3 * u], a[3 * u + 1], a[3 * u + 2]]
}

/// S1 and S2: the 1e300 and NaN words, exactly where and when they are due.
#[test]
fn gross_values_are_injected_as_given() {
    let base = fly("", 14.0);
    let f = fly(
        "[[faults]]\nid = \"S1\"\nsensor = \"imu\"\nunit = \"C\"\nkind = \"value\"\nquantity = \"gyro\"\nvalue = 1e300\nafter = \"HOVER\"\nonset_s = 0.5\nduration_s = 0.01\n",
        14.0,
    );
    let k = frame_of(hover_entry(&f));
    let hits: Vec<usize> = f
        .frames
        .iter()
        .enumerate()
        .filter(|(_, x)| x.imu_angular_rate_radps[6..].contains(&1e300))
        .map(|(i, _)| i)
        .collect();
    assert_eq!(hits, vec![k], "one frame of 1e300");
    assert_eq!(v3(&f.frames[k].imu_angular_rate_radps, 2), [1e300; 3]);
    assert_eq!(
        f.frames[k].imu_specific_force_mps2,
        base.frames[k].imu_specific_force_mps2
    );
    assert!(f.frames[k].imu_valid[2]);

    let f = fly(
        "[[faults]]\nsensor = \"altimeter\"\nunit = \"C\"\nkind = \"value\"\nvalue = nan\nafter = \"HOVER\"\n",
        14.0,
    );
    let k = frame_of(hover_entry(&f));
    assert!(f.frames[k..]
        .iter()
        .all(|x| x.altimeter_range_m[2].is_nan() && x.altimeter_valid[2]));
    assert!(f.frames[..k]
        .iter()
        .all(|x| !x.altimeter_range_m[2].is_nan()));
}

/// S5 and S6: a receiver's offset and ramp, on the fixes measured from the
/// onset, exactly the fault-free fix plus the offset.
#[test]
fn receiver_offset_and_ramp_follow_their_law() {
    let base = fly("", 16.0);
    for (kind, law) in [
        ("kind = \"bias\"\nmagnitude = [15.0, 0.0, 8.0]", 0usize),
        (
            "kind = \"ramp\"\nmagnitude = [15.0, 0.0, 8.0]\nramp_s = 2.0",
            1,
        ),
    ] {
        let f = fly(
            &format!("[[faults]]\nsensor = \"gnss\"\nunit = \"C\"\nquantity = \"position\"\n{kind}\nafter = \"HOVER\"\nonset_s = 0.5\n"),
            16.0,
        );
        let onset = hover_entry(&f);
        let mut seen = 0;
        for (x, y) in base.frames.iter().zip(&f.frames) {
            let measured = y.gnss_time_met_us[2] as f64 * 1e-6;
            let (p0, p) = (v3(&x.gnss_position_m, 2), v3(&y.gnss_position_m, 2));
            if measured + 1e-9 < onset {
                assert_eq!(p, p0);
                continue;
            }
            let k = if law == 0 {
                1.0
            } else {
                ((measured - onset) / 2.0).min(1.0)
            };
            let want = [p0[0] + 15.0 * k, p0[1], p0[2] + 8.0 * k];
            for i in 0..3 {
                assert!(
                    (p[i] - want[i]).abs() < 1e-9,
                    "{kind} at {measured}: {p:?} vs {want:?}"
                );
            }
            assert_eq!(v3(&x.gnss_velocity_mps, 2), v3(&y.gnss_velocity_mps, 2));
            seen += 1;
        }
        assert!(seen > 100, "{seen}");
    }
}

/// S4 and S8: a lost unit; its valid flag off, its count frozen, the IMU
/// holding its last sample.
#[test]
fn dropouts_freeze_the_count_and_clear_the_flag() {
    let f = fly(
        "[[faults]]\nsensor = \"imu\"\nunit = \"C\"\nkind = \"dropout\"\nafter = \"HOVER\"\nonset_s = 1.0\n\
         [[faults]]\nsensor = \"gnss\"\nunit = \"A\"\nkind = \"dropout\"\nafter = \"HOVER\"\nonset_s = 1.0\n",
        14.0,
    );
    let k = frame_of(f.sim.faults().records()[0].onset_met_s.unwrap());
    let last = &f.frames[k - 1];
    for x in &f.frames[k..] {
        assert!(!x.imu_valid[2]);
        assert_eq!(x.imu_count[2], last.imu_count[2]);
        assert_eq!(
            v3(&x.imu_specific_force_mps2, 2),
            v3(&last.imu_specific_force_mps2, 2)
        );
        assert!(x.imu_valid[0] && x.imu_valid[1]);
    }
    // The receiver: the fixes measured before the onset still arrive, then
    // the first missed epoch clears the flag (within a 100 ms fix period
    // plus the 50 ms latency) and the count stays.
    let settled = &f.frames[k + 15..];
    assert!(settled
        .iter()
        .all(|x| !x.gnss_valid[0] && x.gnss_fix_count[0] == settled[0].gnss_fix_count[0]));
    assert!(settled.iter().all(|x| x.gnss_valid[1] && x.gnss_valid[2]));
}

/// S11: 0.4 m short from 0.8 m base height on the way down, clamped at 0
/// as the reading of a physical altimeter.
#[test]
fn under_read_from_a_base_height() {
    let base = fly("", 34.0);
    let f = fly(
        "[[faults]]\nsensor = \"altimeter\"\nunit = \"B\"\nkind = \"bias\"\nmagnitude = -0.4\nafter = \"below_height\"\nheight_m = 0.8\n",
        34.0,
    );
    let onset = f.sim.faults().records()[0]
        .onset_met_s
        .expect("armed on the way down");
    assert!(onset > 20.0, "{onset}");
    let k = frame_of(onset);
    for (x, y) in base.frames[k..].iter().zip(&f.frames[k..]) {
        assert_eq!(
            y.altimeter_range_m[1],
            (x.altimeter_range_m[1] - 0.4).max(0.0)
        );
    }
    assert!(f.frames[k..].iter().any(|y| y.altimeter_range_m[1] == 0.0));
}

/// L1, L2 and L5: leg switches closed in flight, stuck, and open on the pad.
#[test]
fn leg_switch_faults() {
    let base = fly("", 14.0);
    let f = fly(
        "[[faults]]\nsensor = \"leg\"\nunit = 3\nkind = \"open\"\n\
         [[faults]]\nsensor = \"leg\"\nunit = 0\nkind = \"closed\"\nafter = \"HOVER\"\nonset_s = 0.5\nduration_s = 0.02\n\
         [[faults]]\nsensor = \"leg\"\nunit = 1\nkind = \"closed\"\nafter = \"liftoff\"\nonset_s = 2.0\n",
        14.0,
    );
    let r = f.sim.faults().records();
    // On the pad: every switch closed but leg 3's.
    assert_eq!(base.frames[50].leg_contact[..4], [true; 4]);
    assert_eq!(f.frames[50].leg_contact[..4], [true, true, true, false]);
    // Leg 0 closed for two frames in HOVER (20 ms).
    let k = frame_of(r[1].onset_met_s.unwrap());
    let closed0: Vec<usize> = (0..f.frames.len())
        .filter(|&i| f.frames[i].leg_contact[0] && !base.frames[i].leg_contact[0])
        .collect();
    assert_eq!(closed0, vec![k, k + 1]);
    // Leg 1 closed from 2 s after liftoff on.
    let k = frame_of(r[2].onset_met_s.unwrap());
    let liftoff = f.sim.monitor().stats.liftoff_met_s.unwrap();
    assert!((r[2].onset_met_s.unwrap() - liftoff - 2.0).abs() < 1e-9);
    assert!(f.frames[k..].iter().all(|x| x.leg_contact[1]));
    assert!(base.frames[k..].iter().all(|x| !x.leg_contact[1]));
    assert_eq!(f.truth, base.truth);
}

/// C1: every receiver drifts together, 0.05 m/s east from 9 s after
/// liftoff; nothing else moves.
#[test]
fn common_gnss_drift() {
    let base = fly("", 20.0);
    let f = fly(
        "[[faults]]\nid = \"C1\"\nsensor = \"gnss\"\nunit = \"all\"\nkind = \"drift\"\nquantity = \"position\"\nrate = [0.05, 0.0, 0.0]\nafter = \"liftoff\"\nonset_s = 9.0\n",
        20.0,
    );
    let onset = f.sim.faults().records()[0].onset_met_s.unwrap();
    let mut late = 0;
    for (x, y) in base.frames.iter().zip(&f.frames) {
        for u in 0..3 {
            let t = y.gnss_time_met_us[u] as f64 * 1e-6;
            let drift = 0.05 * (t - onset).max(0.0);
            let (p0, p) = (v3(&x.gnss_position_m, u), v3(&y.gnss_position_m, u));
            assert!((p[0] - p0[0] - drift).abs() < 1e-9, "unit {u} at {t}");
            assert_eq!((p[1], p[2]), (p0[1], p0[2]));
            if drift > 0.1 {
                late += 1;
            }
        }
        let other: Vec<_> = fields(x)
            .into_iter()
            .zip(fields(y))
            .filter(|(p, q)| p.2 != q.2 && !matches!(p.0, Group::Gnss(_)))
            .collect();
        assert!(other.is_empty());
    }
    assert!(late > 0);
}

/// Each unit is its own model: its own noise stream and turn-on bias, so
/// the units' errors are uncorrelated, each with the part's spread.
#[test]
fn units_draw_from_independent_streams() {
    let f = fly("", 1.9); // on the pad, at rest
    let n = f.frames.len() - 1;
    let g = 9.80665;
    let mut e = [[0.0; 3]; 3]; // mean error per unit, accel x, y, gyro z
    let mut series: Vec<[f64; 3]> = Vec::new();
    for x in &f.frames[1..] {
        let s = [0, 1, 2].map(|u| x.imu_specific_force_mps2[3 * u]);
        series.push(s);
        for u in 0..3 {
            e[u][0] += x.imu_specific_force_mps2[3 * u] / n as f64;
            e[u][1] += (x.imu_specific_force_mps2[3 * u + 2] - g) / n as f64;
            e[u][2] += x.imu_angular_rate_radps[3 * u + 2] / n as f64;
        }
        // Receivers differ from unit to unit.
        if x.gnss_valid[0] {
            assert_ne!(x.gnss_position_m[0], x.gnss_position_m[3]);
            assert_ne!(x.gnss_position_m[3], x.gnss_position_m[6]);
        }
    }
    let sigma = 1e-3 / 0.1; // accel noise density over 10 ms
    for u in 0..3 {
        let m = e[u][0];
        let sd = (series.iter().map(|s| (s[u] - m).powi(2)).sum::<f64>() / n as f64).sqrt();
        assert!((sd / sigma - 1.0).abs() < 0.1, "unit {u}: sd {sd}");
        for w in u + 1..3 {
            let mw = e[w][0];
            let cov = series.iter().map(|s| (s[u] - m) * (s[w] - mw)).sum::<f64>() / n as f64;
            let corr = cov / (sd * sigma);
            assert!(corr.abs() < 0.15, "units {u} and {w}: correlation {corr}");
        }
    }
    // Turn-on biases over seeds: each unit spreads by the bias instability,
    // independently of the others.
    let v = VehicleConfig::baseline();
    let p = hs_sim::scenario::SensorParams {
        imu: hs_sim::scenario::ImuParams {
            accel_bias_random_walk_mps2_rts: 0.0,
            gyro_bias_random_walk_radps_rts: 0.0,
        },
        ..Default::default()
    };
    let (mut sxy, mut sxx, mut syy) = (0.0, 0.0, 0.0);
    for seed in 0..3000 {
        let a = hs_sim::sensors::Imu::new(&v, &p, seed, 0.01, 0)
            .accel_bias
            .x;
        let b = hs_sim::sensors::Imu::new(&v, &p, seed, 0.01, 1)
            .accel_bias
            .x;
        sxy += a * b;
        sxx += a * a;
        syy += b * b;
    }
    let sb = (syy / 3000.0).sqrt();
    assert!(
        (sb / v.sensors.imu.accel_bias_instability_mps2 - 1.0).abs() < 0.05,
        "{sb}"
    );
    assert!((sxy / (sxx * syy).sqrt()).abs() < 0.06);
}

/// The per-unit draws of a dispersed scenario: unit A keeps the stage-2
/// draw, B and C draw the same specs from their own streams.
#[test]
fn per_unit_dispersion_draws() {
    let s = Scenario::parse(include_str!("../scenarios/precision_landing.toml")).unwrap();
    let mut spread = [0.0; 3];
    let n = 4000;
    for seed in 0..n {
        let d = Draw::new(&s.dispersions, seed).unwrap();
        let u = d.units;
        assert_eq!(u.gnss_position_bias_m[0], d.gnss_position_bias_m);
        assert_eq!(u.altimeter_bias_m[0], d.altimeter_bias_m);
        assert_eq!(u.imu_misalignment_rad[0], [0.0; 3]);
        assert_ne!(u.gnss_position_bias_m[1], u.gnss_position_bias_m[2]);
        for k in 1..3 {
            spread[0] += u.gnss_position_bias_m[k][0].powi(2) / (2 * n) as f64;
            spread[1] += u.altimeter_bias_m[k].powi(2) / (2 * n) as f64;
            spread[2] += u.imu_misalignment_rad[k][1].powi(2) / (2 * n) as f64;
            // The calibration limits (2, 2, 3.5 m) hold by construction:
            // two receivers differ by at most twice the 0.9 / 1.5 m bounds.
            for i in 0..3 {
                let d = (u.gnss_position_bias_m[k][i] - u.gnss_position_bias_m[0][i]).abs();
                assert!(d <= [1.8, 1.8, 3.0][i] + 1e-12);
            }
            // Any two IMUs within the 2 mrad residual of docs/fdir.md 3.3.
            let m = Vec3::from_array(u.imu_misalignment_rad[k]);
            assert!(m.norm() <= 0.5e-3 * 3f64.sqrt() + 1e-12);
        }
    }
    let sd = spread.map(f64::sqrt);
    // Truncated at 3 sigma: 0.986 sigma.
    assert!((sd[0] / (0.3 * 0.986) - 1.0).abs() < 0.04, "{sd:?}");
    assert!((sd[1] / (0.02 * 0.986) - 1.0).abs() < 0.04, "{sd:?}");
    // Truncated at 5/3 sigma: 0.7586 sigma (sd of N(0,1) within ±1.667).
    assert!((sd[2] / (3.0e-4 * 0.7586) - 1.0).abs() < 0.05, "{sd:?}");
}

/// Each IMU reads in its own axes, at its own mount: with perfect sensors,
/// unit B's misalignment rotates the reading on the pad, and in a gimbal
/// step B and C read A plus the lever-arm terms of their mount offsets.
#[test]
fn imu_units_read_in_their_axes_at_their_mounts() {
    let v = VehicleConfig::baseline();
    let s = Scenario::parse(
        "[scenario]\nname = \"t\"\nduration_s = 10.0\n[sensors]\nnoise_scale = 0.0\n\
         [dispersions]\nenabled = true\nimu_misalignment_rad = { dist = \"uniform\", bound = 0.002 }\n",
    )
    .unwrap();
    let mut sim = Simulation::new(&v, &s, 5);
    let m = sim.dispersion().unwrap().units.imu_misalignment_rad;
    for _ in 0..100 {
        sim.step();
    }
    let f = sim.sensor_frame();
    let a = Vec3::from_array(v3(&f.imu_specific_force_mps2, 0));
    for (u, &mu) in m.iter().enumerate().skip(1) {
        let want = Quat::from_rotation_vector(Vec3::from_array(mu)).rotate_inv(a);
        let got = Vec3::from_array(v3(&f.imu_specific_force_mps2, u));
        assert!((got - want).norm() < 1e-12, "unit {u}: {got:?} vs {want:?}");
        assert!((got - a).norm() > 1e-3, "unit {u} not rotated");
    }

    // Lever arms: perfect sensors, no misalignment, a gimbal step.
    let s = Scenario::parse(
        "[scenario]\nname = \"t\"\nduration_s = 10.0\n[sensors]\nnoise_scale = 0.0\n",
    )
    .unwrap();
    let mut sim = Simulation::new(&v, &s, 5);
    let mounts = sim.plant().imu_mounts();
    assert_eq!(mounts.map(|r| r.to_array()), v.sensors.imu.mount_body_m);
    sim.command(ActuatorCommand {
        engine_on: true,
        throttle: 1.0,
        gimbal_angle_cmd_rad: [0.04, -0.03],
        ..Default::default()
    });
    for _ in 0..300 {
        sim.step();
    }
    let _ = sim.sensor_frame();
    let mut worst: f64 = 0.0;
    let mut largest: f64 = 0.0;
    for _ in 0..20 {
        let mut lever = [Vec3::ZERO; 3];
        let mut a = *sim.state();
        for _ in 0..10 {
            sim.step();
            let b = *sim.state();
            let w = (a.omega + b.omega) * 0.5;
            let w_dot = (b.omega - a.omega) / 1e-3;
            for u in 0..3 {
                let r = mounts[u];
                lever[u] += (w_dot.cross(r) + w.cross(w.cross(r))) / 10.0;
            }
            a = b;
        }
        let f = sim.sensor_frame();
        let sa = Vec3::from_array(v3(&f.imu_specific_force_mps2, 0));
        for u in 1..3 {
            let su = Vec3::from_array(v3(&f.imu_specific_force_mps2, u));
            let want = lever[u] - lever[0];
            largest = largest.max(want.norm());
            worst = worst.max(((su - sa) - want).norm());
        }
        // One body, one rate.
        assert_eq!(
            v3(&f.imu_angular_rate_radps, 0),
            v3(&f.imu_angular_rate_radps, 1)
        );
    }
    assert!(largest > 1e-3, "lever terms {largest} too small to test");
    assert!(worst < 1e-3 * largest, "off by {worst} (lever {largest})");
}

/// Each receiver measures at its own antenna (nav.md section 12.5): with
/// perfect sensors, through a gimbal step that rotates the vehicle, every
/// fix of every receiver is `p + R r_ant` and `v + R (ω × r_ant)` of the
/// truth at its measurement tick, for its own `antenna_body_m`.
#[test]
fn receivers_measure_at_their_antennas() {
    let v = VehicleConfig::baseline();
    let s = Scenario::parse(
        "[scenario]\nname = \"t\"\nduration_s = 10.0\n[sensors]\nnoise_scale = 0.0\n",
    )
    .unwrap();
    let mut sim = Simulation::new(&v, &s, 5);
    sim.command(ActuatorCommand {
        engine_on: true,
        throttle: 1.0,
        gimbal_angle_cmd_rad: [0.04, -0.03],
        ..Default::default()
    });
    let antennas = v.sensors.gnss.antenna_body_m.map(Vec3::from_array);
    // B and C are off the axis: their lever arms differ from A's.
    assert!((antennas[1] - antennas[0]).norm() > 0.3 && (antennas[2] - antennas[0]).norm() > 0.3);
    let mut truth = std::collections::HashMap::new();
    let (mut checked, mut lever) = ([0usize; 3], [0.0f64; 3]);
    let mut last = [0u32; 3];
    while sim.tick() < 3000 {
        truth.insert(sim.tick(), *sim.state());
        if sim.tick() % 10 == 0 {
            let f = sim.sensor_frame();
            for u in 0..3 {
                if !f.gnss_valid[u] || f.gnss_fix_count[u] == last[u] {
                    continue;
                }
                last[u] = f.gnss_fix_count[u];
                let tick = f.gnss_time_met_us[u] / 1000;
                let st = &truth[&tick];
                let r = antennas[u];
                let p = st.pos + st.q.rotate(r);
                let vel = st.vel + st.q.rotate(st.omega.cross(r));
                let got_p = Vec3::from_array(v3(&f.gnss_position_m, u));
                let got_v = Vec3::from_array(v3(&f.gnss_velocity_mps, u));
                assert!(
                    (got_p - p).norm() < 1e-9,
                    "receiver {u} at tick {tick}: {got_p:?} vs {p:?}"
                );
                assert!(
                    (got_v - vel).norm() < 1e-9,
                    "receiver {u} at tick {tick}: {got_v:?} vs {vel:?}"
                );
                // How far the antenna is from where the CoM's rotation-free
                // translation would put it: the test has teeth.
                lever[u] = lever[u]
                    .max((st.q.rotate(r) - r).norm() + st.q.rotate(st.omega.cross(r)).norm());
                checked[u] += 1;
            }
        }
        sim.step();
    }
    assert!(checked.iter().all(|&n| n >= 20), "{checked:?}");
    assert!(lever.iter().all(|&l| l > 1e-3), "{lever:?}");
}

/// The CoM-offset dispersion moves every IMU mount, unit A's by `−c` as
/// in stage 2.
#[test]
fn com_offset_moves_every_imu_mount() {
    let v = VehicleConfig::baseline();
    let s = Scenario::parse(include_str!("../scenarios/hover_dispersed.toml")).unwrap();
    let sim = Simulation::new(&v, &s, 4);
    let c = Vec3::from_array(sim.dispersion().unwrap().com_offset_m);
    let mounts = sim.plant().imu_mounts();
    assert_eq!(mounts[0], -c);
    for u in 1..3 {
        assert!((mounts[u] - (Vec3::from_array(v.sensors.imu.mount_body_m[u]) - c)).norm() < 1e-15);
    }
}

/// Per-receiver latencies from the vehicle file; the scenario's, when it
/// gives one, for every receiver.
#[test]
fn per_receiver_latency() {
    let mut v = VehicleConfig::baseline();
    v.sensors.gnss.latency_s = [0.05, 0.03, 0.06];
    let text = HOVER.replace("latency_s = 0.05", "");
    let s = Scenario::parse(&text).unwrap();
    assert_eq!(s.sensors.gnss.latency_s, None);
    let mut sim = Simulation::new(&v, &s, 1);
    let mut first = [None; 3];
    for k in 0..20 {
        let f = sim.sensor_frame();
        for u in 0..3 {
            if f.gnss_valid[u] && first[u].is_none() {
                first[u] = Some(k);
            }
        }
        sim.command(ActuatorCommand::default());
        for _ in 0..10 {
            sim.step();
        }
    }
    assert_eq!(first, [Some(5), Some(3), Some(6)]);
    // The bundled scenario's 0.05 s applies to all three.
    let s = Scenario::parse(HOVER).unwrap();
    let mut sim = Simulation::new(&v, &s, 1);
    for _ in 0..50 {
        sim.step();
    }
    let f = sim.sensor_frame();
    assert_eq!(f.gnss_valid, [true; 3]);
}

/// summary.json records each fault's onset; a scenario without faults has
/// no `faults` key.
#[test]
fn summary_records_the_onsets() {
    let v = VehicleConfig::baseline();
    let s = Scenario::parse(&format!(
        "{HOVER}\n[[faults]]\nid = \"S5\"\nsensor = \"gnss\"\nunit = \"C\"\nkind = \"bias\"\nquantity = \"position\"\nmagnitude = [15.0, 0.0, 8.0]\nafter = \"HOVER\"\nonset_s = 2.0\n\
         [[faults]]\nid = \"never\"\nsensor = \"imu\"\nunit = \"B\"\nkind = \"stuck\"\nafter = \"ABORT\"\nduration_s = 1.0\n"
    ))
    .unwrap();
    let mut c = BuiltinController::new(&v, &s.mission);
    let out = run(
        &v,
        &s,
        &mut c,
        RunOptions {
            seed: 1,
            pacing: hs_sim::lockstep::Pacing::Afap,
            truth_log: None,
            truth_udp: None,
            stop: None,
            sensor_log: None,
            render_log: None,
        },
    );
    let sum = summarize(
        &s,
        &out,
        1,
        "standalone-builtin",
        hs_sim::lockstep::Pacing::Afap,
        None,
        None,
    );
    let j = serde_json::to_value(&sum).unwrap();
    let f = &j["faults"];
    assert_eq!(f[0]["id"], "S5");
    assert_eq!(f[0]["unit"], "C");
    assert_eq!(f[0]["sensor"], "gnss");
    assert_eq!(f[0]["after"], "HOVER");
    assert!(f[0]["onset_met_s"].as_f64().unwrap() > 9.0);
    assert!(f[0]["end_met_s"].is_null());
    assert!(f[1]["onset_met_s"].is_null());
    let nominal = Scenario::parse(HOVER).unwrap();
    let mut c = BuiltinController::new(&v, &nominal.mission);
    let out = run(
        &v,
        &nominal,
        &mut c,
        RunOptions {
            seed: 1,
            pacing: hs_sim::lockstep::Pacing::Afap,
            truth_log: None,
            truth_udp: None,
            stop: None,
            sensor_log: None,
            render_log: None,
        },
    );
    let sum = summarize(
        &nominal,
        &out,
        1,
        "standalone-builtin",
        hs_sim::lockstep::Pacing::Afap,
        None,
        None,
    );
    assert!(serde_json::to_value(&sum).unwrap().get("faults").is_none());
}

/// Every case of sim/scenarios/faults/cases.toml loads on its scenario,
/// and the catalogue is complete: S1-S14 (S9c after S9), L1-L5 and C1, with the cases of
/// docs/fdir.md section 6.5 marked.
#[test]
fn fault_case_tables_load_on_their_scenarios() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("..");
    let dir = root.join("sim/scenarios/faults");
    let index: toml::Value =
        toml::from_str(&std::fs::read_to_string(dir.join("cases.toml")).unwrap()).unwrap();
    let cases = index["case"].as_array().unwrap();
    let mut ids: Vec<String> = Vec::new();
    let v = VehicleConfig::baseline();
    for c in cases {
        let id = c["id"].as_str().unwrap().to_owned();
        let table = std::fs::read_to_string(dir.join(c["faults"].as_str().unwrap())).unwrap();
        let base = std::fs::read_to_string(root.join(c["scenario"].as_str().unwrap())).unwrap();
        // Appended to the scenario, as the Monte Carlo runner does.
        let s =
            Scenario::parse(&format!("{base}\n{table}")).unwrap_or_else(|e| panic!("{id}: {e:#}"));
        s.check_vehicle(&v).unwrap();
        assert!(!s.faults.is_empty(), "{id}");
        assert!(s.faults.iter().all(|f| f.id.starts_with(&id)), "{id}");
        // On its own, as hs-sim --faults reads it.
        let t: hs_sim::faults::FaultTable = toml::from_str(&table).unwrap();
        assert_eq!(format!("{:?}", t.faults), format!("{:?}", s.faults));
        ids.push(id);
    }
    let mut want: Vec<String> = (1..=14).map(|i| format!("S{i}")).collect();
    want.insert(9, "S9c".into()); // S9 at 4 m (CROSS_COMPARE), S9c at 2.5 m (CALIBRATION)
    want.extend((1..=5).map(|i| format!("L{i}")));
    want.push("C1".into());
    assert_eq!(ids, want);
    let named: Vec<&str> = cases
        .iter()
        .filter(|c| c["named"].as_bool().unwrap())
        .map(|c| c["id"].as_str().unwrap())
        .collect();
    assert_eq!(named, ["S1", "S2", "S4", "S5", "S6", "S10", "S11"]);
}

/// A leg fault on a leg the layout does not have is refused.
#[test]
fn leg_fault_beyond_the_layout_is_refused() {
    let s = Scenario::parse(&format!(
        "{HOVER}\n[[faults]]\nsensor = \"leg\"\nunit = 5\nkind = \"open\"\n"
    ))
    .unwrap();
    let e = s.check_vehicle(&VehicleConfig::baseline()).unwrap_err();
    assert!(
        format!("{e:#}").contains("leg 5 is not a leg of the 4-leg layout"),
        "{e:#}"
    );
}

/// The named precision cases arm on the precision mission, at the phase
/// docs/fdir.md section 6 gives.
#[test]
fn precision_cases_arm_in_their_phase() {
    let p = include_str!("../scenarios/precision_landing.toml");
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("scenarios/faults");
    let modes = |f: &Flight| -> Vec<(f64, hs_msgs::FlightMode)> {
        // The commanded mode at each fault's onset.
        f.sim
            .faults()
            .records()
            .iter()
            .map(|r| {
                let t = r.onset_met_s.unwrap_or_else(|| {
                    let mut seen = f.modes.clone();
                    seen.dedup();
                    panic!("{} never armed; modes {seen:?}", r.id)
                });
                (t, mode_at(f, t))
            })
            .collect()
    };
    use hs_msgs::FlightMode::*;
    for (file, want) in [
        ("s05_receiver_offset.toml", vec![Hover]),
        ("s04_imu_lost_mid_divert.toml", vec![Divert]),
        ("s10_altimeter_8m_long.toml", vec![TerminalDescent]),
        ("s11_altimeter_under_read.toml", vec![TerminalDescent]),
        ("s13_second_receiver_ramp.toml", vec![Hover, Divert]),
        ("l2_leg_stuck_closed.toml", vec![Ascent]),
    ] {
        let table = std::fs::read_to_string(dir.join(file)).unwrap();
        let f = fly_on(p, &table, 1, 60.0);
        let got: Vec<_> = modes(&f).into_iter().map(|(_, m)| m).collect();
        assert_eq!(got, want, "{file}: {:?}", modes(&f));
    }
}

/// The mode the faults saw in the frame period of `t`.
fn mode_at(f: &Flight, t: f64) -> hs_msgs::FlightMode {
    f.modes[(t / FRAME_S + 1e-6).floor() as usize]
}
