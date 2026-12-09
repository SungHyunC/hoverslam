//! `interface/nav/reference_vector_mm.json` (docs/nav.md section 12.9): its
//! cases, and their replay through [`ManagedNavFilter`] compared with the
//! expected records: every management record exactly, the filter records
//! per section 8.3. Shared by the conformance test (`tests/reference_vector_mm.rs`)
//! and the mutation tests of the management module.

#![allow(dead_code)]

use std::path::PathBuf;

use hs_nav::compare::{Comparison, Tolerance};
use hs_nav::management::{Event, MgmtRecord};
use hs_nav::{Frame, ManagedNavFilter, MgmtParams, Params, UnitsFrame};
use hs_sensorlog::{NavRecord, COVARIANCE_ENTRIES, NAV_COUNTS, STATE_NUMBERS};
use serde_json::{json, Value};

/// One case of the vector.
pub struct Case {
    pub name: String,
    pub params: Params,
    pub mgmt: MgmtParams,
    pub frames: Vec<UnitsFrame>,
    /// One management record per frame (the reference's `to_json`).
    pub management: Vec<Value>,
    /// The filter records: every 25th frame and every frame with an event.
    pub nav: Vec<(usize, NavRecord)>,
    /// `(frame, name, value)` of every event.
    pub events: Vec<(usize, String, f64)>,
}

pub fn path() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../interface/nav/reference_vector_mm.json")
}

/// A float as the vector writes it: a number, or "nan", "inf", "-inf".
pub fn num(v: &Value) -> f64 {
    match v {
        Value::Number(n) => n.as_f64().expect("a float"),
        Value::String(s) => match s.as_str() {
            "nan" => f64::NAN,
            "inf" => f64::INFINITY,
            "-inf" => f64::NEG_INFINITY,
            other => panic!("not a float: {other}"),
        },
        other => panic!("not a float: {other}"),
    }
}

fn floats<const K: usize>(v: &Value) -> [f64; K] {
    let a = v.as_array().expect("an array");
    assert_eq!(a.len(), K);
    std::array::from_fn(|i| num(&a[i]))
}

fn ints<const K: usize, T: TryFrom<u64>>(v: &Value) -> [T; K]
where
    T::Error: std::fmt::Debug,
{
    let a = v.as_array().expect("an array");
    assert_eq!(a.len(), K);
    std::array::from_fn(|i| T::try_from(a[i].as_u64().expect("an integer")).unwrap())
}

fn bools<const K: usize>(v: &Value) -> [bool; K] {
    let a = v.as_array().expect("an array");
    assert_eq!(a.len(), K);
    std::array::from_fn(|i| a[i].as_bool().expect("a bool"))
}

/// A frame of the vector: every wire field (`leg_contact` is not read).
pub fn frame(v: &Value) -> UnitsFrame {
    let known = [
        "tick",
        "met_us",
        "imu_specific_force_mps2",
        "imu_angular_rate_radps",
        "imu_valid",
        "imu_count",
        "gnss_position_m",
        "gnss_velocity_mps",
        "gnss_valid",
        "gnss_fix_count",
        "gnss_time_met_us",
        "altimeter_range_m",
        "altimeter_valid",
        "altimeter_count",
        "altimeter_time_met_us",
        "leg_contact",
    ];
    for k in v.as_object().expect("a frame").keys() {
        assert!(known.contains(&k.as_str()), "unknown frame field {k}");
    }
    UnitsFrame {
        tick: v["tick"].as_u64().unwrap(),
        met_us: v["met_us"].as_u64().unwrap(),
        imu_specific_force_mps2: floats(&v["imu_specific_force_mps2"]),
        imu_angular_rate_radps: floats(&v["imu_angular_rate_radps"]),
        imu_valid: bools(&v["imu_valid"]),
        imu_count: ints(&v["imu_count"]),
        gnss_position_m: floats(&v["gnss_position_m"]),
        gnss_velocity_mps: floats(&v["gnss_velocity_mps"]),
        gnss_valid: bools(&v["gnss_valid"]),
        gnss_fix_count: ints(&v["gnss_fix_count"]),
        gnss_time_met_us: ints(&v["gnss_time_met_us"]),
        altimeter_range_m: floats(&v["altimeter_range_m"]),
        altimeter_valid: bools(&v["altimeter_valid"]),
        altimeter_count: ints(&v["altimeter_count"]),
        altimeter_time_met_us: ints(&v["altimeter_time_met_us"]),
    }
}

fn nav_record(v: &Value, f: &UnitsFrame) -> NavRecord {
    let mut r = NavRecord {
        tick: f.tick,
        met_us: f.met_us,
        nav_status: u8::try_from(v["nav_status"].as_u64().unwrap()).unwrap(),
        fused_met_us: v["fused_met_us"].as_u64().unwrap(),
        state: floats::<STATE_NUMBERS>(&v["state"]),
        counts: ints::<NAV_COUNTS, u32>(&v["counts"]),
        ..NavRecord::default()
    };
    let c = v["covariance"].as_array().unwrap();
    assert_eq!(c.len(), COVARIANCE_ENTRIES);
    for (k, e) in c.iter().enumerate() {
        r.covariance[k] = num(e);
    }
    r
}

/// Every case of the committed vector.
pub fn cases() -> Vec<Case> {
    let text = std::fs::read_to_string(path()).expect("reading reference_vector_mm.json");
    let v: Value = serde_json::from_str(&text).expect("the vector parses");
    v["cases"]
        .as_array()
        .unwrap()
        .iter()
        .map(|c| {
            let frames: Vec<UnitsFrame> =
                c["frames"].as_array().unwrap().iter().map(frame).collect();
            let e = &c["expected"];
            let nav = e["nav"]
                .as_array()
                .unwrap()
                .iter()
                .map(|r| {
                    let k = r["frame"].as_u64().unwrap() as usize;
                    (k, nav_record(r, &frames[k]))
                })
                .collect();
            let events = e["events"]
                .as_array()
                .unwrap()
                .iter()
                .map(|r| {
                    (
                        r["frame"].as_u64().unwrap() as usize,
                        r["event"].as_str().unwrap().to_string(),
                        num(&r["value"]),
                    )
                })
                .collect();
            Case {
                name: c["name"].as_str().unwrap().to_string(),
                params: serde_json::from_value(c["params"].clone()).expect("params"),
                mgmt: serde_json::from_value(c["management"].clone()).expect("management"),
                frames,
                management: e["management"].as_array().unwrap().clone(),
                nav,
                events,
            }
        })
        .collect()
}

fn float(x: f64) -> Value {
    if x.is_finite() {
        json!(x)
    } else if x.is_nan() {
        json!("nan")
    } else if x > 0.0 {
        json!("inf")
    } else {
        json!("-inf")
    }
}

fn floats_json(a: &[f64]) -> Value {
    Value::Array(a.iter().map(|&x| float(x)).collect())
}

/// The fused frame as the reference writes it (`tick` and `met_us` left out).
pub fn fused_json(f: &Frame) -> Value {
    json!({
        "imu_specific_force_mps2": floats_json(&f.imu_specific_force_mps2),
        "imu_angular_rate_radps": floats_json(&f.imu_angular_rate_radps),
        "imu_valid": f.imu_valid,
        "gnss_position_m": floats_json(&f.gnss_position_m),
        "gnss_velocity_mps": floats_json(&f.gnss_velocity_mps),
        "gnss_valid": f.gnss_valid,
        "gnss_fix_count": f.gnss_fix_count,
        "gnss_time_met_us": f.gnss_time_met_us,
        "altimeter_range_m": float(f.altimeter_range_m),
        "altimeter_valid": f.altimeter_valid,
        "altimeter_count": f.altimeter_count,
        "altimeter_time_met_us": f.altimeter_time_met_us,
    })
}

/// A management record as the reference's `MgmtRecord.to_json` writes it.
pub fn record_json(r: &MgmtRecord) -> Value {
    let events: Vec<Value> = r
        .events
        .as_slice()
        .iter()
        .map(|e: &Event| match *e {
            // The reference's types: an integer, a float, `float(flags)`.
            Event::SensorIsolated(v) => json!([e.name(), v]),
            Event::GnssCalibrated(v) => json!([e.name(), float(v)]),
            Event::NavMonitorChange(v) => json!([e.name(), float(f64::from(v))]),
        })
        .collect();
    json!({
        "set_status": r.set_status,
        "health": r.health,
        "isolation": r.isolation,
        "statistic": r.statistic.iter().map(|k| floats_json(k)).collect::<Vec<_>>(),
        "excluded": r.excluded,
        "gnss_calibrated": r.gnss_calibrated,
        "gnss_calibration_m": r.gnss_calibration_m.iter().map(|c| floats_json(c)).collect::<Vec<_>>(),
        "monitor_flags": r.monitor_flags,
        "events": events,
        "fused": fused_json(&r.fused),
    })
}

/// JSON values equal as docs/nav.md section 12.9 compares management
/// records: an integer only the same integer, a float only a float of the
/// same value and sign of zero (111 is not 111.0); key order not significant.
pub fn same(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Number(x), Value::Number(y)) => match (x.is_f64(), y.is_f64()) {
            (false, false) => x.as_i64() == y.as_i64() && x.as_u64() == y.as_u64(),
            (true, true) => {
                let (p, q) = (x.as_f64().unwrap(), y.as_f64().unwrap());
                p == q && p.is_sign_negative() == q.is_sign_negative()
            }
            _ => false,
        },
        (Value::Array(x), Value::Array(y)) => {
            x.len() == y.len() && x.iter().zip(y).all(|(p, q)| same(p, q))
        }
        (Value::Object(x), Value::Object(y)) => {
            x.len() == y.len() && x.iter().all(|(k, p)| y.get(k).is_some_and(|q| same(p, q)))
        }
        _ => a == b,
    }
}

/// The outcome of replaying one case.
pub struct Replay {
    /// The first management record that differs: frame and both records.
    pub first_management_difference: Option<(usize, Value, Value)>,
    /// Every `(frame, name, value)` event of the replay.
    pub events: Vec<(usize, String, f64)>,
    /// The filter records against the expected ones (section 8.3).
    pub comparison: Comparison,
    /// The expected filter records found in the replay.
    pub nav_frames: usize,
}

/// Replays a case through the managed filter.
pub fn replay(case: &Case) -> Replay {
    replay_with(case, false)
}

/// [`replay`], stopping at the first management record that differs.
pub fn replay_until_difference(case: &Case) -> Replay {
    replay_with(case, true)
}

fn replay_with(case: &Case, stop: bool) -> Replay {
    let mut nav = ManagedNavFilter::new(case.params.clone(), Some(case.mgmt.clone()))
        .expect("the vector's parameters are valid");
    assert!(nav.managed());
    let mut first = None;
    let mut events = Vec::new();
    let mut comparison = Comparison::new(Tolerance::default());
    let mut expected_nav = case.nav.iter().peekable();
    let mut nav_frames = 0;
    for (k, f) in case.frames.iter().enumerate() {
        let (rec, mr) = nav.step(f);
        let mr = mr.expect("management is on");
        for e in mr.events.as_slice() {
            events.push((k, e.name().to_string(), e.value()));
        }
        let got = record_json(mr);
        if first.is_none() && !same(&got, &case.management[k]) {
            first = Some((k, got, case.management[k].clone()));
            if stop {
                break;
            }
        }
        if let Some((_, want)) = expected_nav.next_if(|(j, _)| *j == k) {
            comparison.add(want, rec);
            nav_frames += 1;
        }
    }
    Replay {
        first_management_difference: first,
        events,
        comparison,
        nav_frames,
    }
}

impl Replay {
    /// Every management record identical, every event identical and every
    /// filter record within section 8.3.
    pub fn agrees(&self, case: &Case) -> bool {
        self.first_management_difference.is_none()
            && self.events_agree(case)
            && self.comparison.agree()
            && self.nav_frames == case.nav.len()
    }

    pub fn events_agree(&self, case: &Case) -> bool {
        self.events.len() == case.events.len()
            && self
                .events
                .iter()
                .zip(&case.events)
                .all(|(a, b)| a.0 == b.0 && a.1 == b.1 && a.2.to_bits() == b.2.to_bits())
    }
}
