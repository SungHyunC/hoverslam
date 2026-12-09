//! Stage-3 downlink (docs/fdir.md section 8): `SensorHealth` and
//! `VoterStatus` streams from the fake vehicle's stage-3 double, recorded,
//! processed and exported, and the same messages with enum values this
//! build does not define.

use std::time::Duration;

use hs_ground::fake::{hover_demo_script, FakeVehicle, Stage3Config};
use hs_ground::recording::{Record, RecordReader, RecordWriter};
use hs_ground::replay;
use hs_ground::telemetry::{Processor, Source, Update};
use hs_ground::view::{EventView, SensorHealthView, VoterView};
use hs_msgs::{Open, PacketMeta, SensorHealth, VoterStatus};

fn temp_path(name: &str) -> std::path::PathBuf {
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    std::env::temp_dir().join(format!("hs-ground-{}-{nanos}-{name}", std::process::id()))
}

const SENSOR_FAULT_S: f64 = 6.0;
const CHANNEL_FAULT_S: f64 = 9.0;

/// 40 s of the hover demo with the stage-3 double in triplex: receiver C
/// isolated at 6 s, channel B crashed at 9 s; recorded and read back.
fn recording() -> Vec<Record> {
    let path = temp_path("stage3.hsrec");
    let mut v = FakeVehicle::new(5, hover_demo_script()).with_stage3(Stage3Config {
        triplex: true,
        sensor_fault_at_s: Some(SENSOR_FAULT_S),
        channel_fault_at_s: Some(CHANNEL_FAULT_S),
    });
    let mut w = RecordWriter::create(&path).unwrap();
    for cycle in 0..4000u64 {
        let rx = Duration::from_micros(cycle * 10_000 + 700);
        for p in v.step() {
            w.write(rx, Source::Telemetry, &p).unwrap();
        }
    }
    w.into_inner().unwrap();
    let records = RecordReader::open(&path).unwrap().read_all().unwrap();
    std::fs::remove_file(&path).ok();
    records
}

fn health(u: &[Update]) -> Vec<&SensorHealthView> {
    u.iter()
        .filter_map(|u| match u {
            Update::SensorHealth(h) => Some(h),
            _ => None,
        })
        .collect()
}

fn voter(u: &[Update]) -> Vec<&VoterView> {
    u.iter()
        .filter_map(|u| match u {
            Update::Voter(v) => Some(v),
            _ => None,
        })
        .collect()
}

fn events(u: &[Update]) -> Vec<&EventView> {
    u.iter()
        .filter_map(|u| match u {
            Update::Event(e) => Some(e),
            _ => None,
        })
        .collect()
}

#[test]
fn sensor_health_stream() {
    let records = recording();
    let updates = replay::process_all(&records, &mut Processor::default());
    let h = health(&updates);
    // 10 Hz on the ICD schedule, (tick / 10) % 10 == 3.
    assert!((395..=400).contains(&h.len()), "{}", h.len());
    assert!(h.iter().all(|v| (v.header.tick / 10) % 10 == 3));
    assert!(h.iter().all(|v| v.management_enabled));

    // On the pad: four legs closed, every kind TRIPLEX, calibrated by MET 2.5 s.
    let pad = h.iter().find(|v| v.header.met_s > 0.5).unwrap();
    assert_eq!(pad.legs.len(), 4);
    assert!(pad.legs.iter().all(|l| l.contact && !l.disqualified));
    assert_eq!(pad.legs_closed, 4);
    let sets = |v: &SensorHealthView| -> Vec<String> {
        v.kinds.iter().map(|k| k.set_status.clone()).collect()
    };
    assert_eq!(sets(pad), ["TRIPLEX", "TRIPLEX", "TRIPLEX"]);
    let calibrated = h.iter().find(|v| v.gnss_calibrated).unwrap();
    assert!(calibrated.header.met_s < 2.6, "{}", calibrated.header.met_s);
    assert_eq!(calibrated.gnss_calibration_m[1], [-0.31, 0.17, -0.44]);

    // Receiver C: SUSPECT, then ISOLATED (CROSS_COMPARE); GNSS DUPLEX.
    let gnss_c = |v: &SensorHealthView| v.kinds[1].units[2].clone();
    let suspect = h.iter().find(|v| gnss_c(v).health == "SUSPECT").unwrap();
    assert!(suspect.header.met_s >= SENSOR_FAULT_S);
    // A unit's statistic is the largest pair it belongs to: with C off, A-C
    // and B-C fail, so A and B read above 1 too.
    let gnss = |v: &SensorHealthView| -> Vec<f32> {
        v.kinds[1].units.iter().map(|u| u.test_statistic).collect()
    };
    assert!(
        gnss(suspect).iter().all(|&s| s > 1.0),
        "{:?}",
        gnss(suspect)
    );
    assert!(h
        .iter()
        .filter(|v| gnss_c(v).health == "SUSPECT")
        .all(|v| gnss(v).iter().all(|&s| s > 1.0)));
    let iso = h.iter().find(|v| gnss_c(v).health == "ISOLATED").unwrap();
    assert!(
        iso.header.met_s - SENSOR_FAULT_S < 0.6,
        "{}",
        iso.header.met_s
    );
    assert_eq!(gnss_c(iso).isolation, "CROSS_COMPARE");
    assert_eq!(sets(iso), ["TRIPLEX", "DUPLEX", "TRIPLEX"]);
    let last = h.last().unwrap();
    assert_eq!(gnss_c(last).health, "ISOLATED", "latched");
    assert!(gnss_c(last).excluded > 300, "{}", gnss_c(last).excluded);
    // Isolated, C is no longer compared: A and B share the A-B statistic.
    let s = gnss(last);
    assert!(s[0] == s[1] && s[0] < 1.0 && s[2] == 0.0, "{s:?}");
    // Before the fault nothing is above its threshold.
    assert!(h
        .iter()
        .filter(|v| v.header.met_s < SENSOR_FAULT_S)
        .all(|v| v
            .kinds
            .iter()
            .all(|k| k.units.iter().all(|u| u.test_statistic < 1.0))));

    // In the air the legs read open.
    let air = h.iter().find(|v| v.header.met_s > 6.0).unwrap();
    assert!(air.legs.iter().all(|l| !l.contact));
    assert_eq!(air.legs_closed, 0);

    let ev = events(&updates);
    let texts: Vec<&str> = ev.iter().map(|e| e.text.as_str()).collect();
    assert!(
        texts.contains(&"SENSOR_ISOLATED (value 122.000): GNSS C, CROSS_COMPARE"),
        "{texts:?}"
    );
    assert!(texts
        .iter()
        .any(|t| t.starts_with("GNSS_CALIBRATED") && t.ends_with("largest offset 0.44 m")));
    let contact = ev
        .iter()
        .find(|e| e.code.as_deref() == Some("LEG_CONTACT"))
        .expect("LEG_CONTACT after the descent");
    assert_eq!(contact.detail.as_deref(), Some("4 legs closed"));
    // At the first debounced contact, before LANDED (docs/icd.md 7.1).
    let landed = ev
        .iter()
        .position(|e| e.text.ends_with("-> LANDED"))
        .expect("LANDED");
    let contact_at = ev
        .iter()
        .position(|e| e.code.as_deref() == Some("LEG_CONTACT"))
        .unwrap();
    assert!(contact_at < landed, "LEG_CONTACT after LANDED");
}

#[test]
fn voter_stream() {
    let records = recording();
    let updates = replay::process_all(&records, &mut Processor::default());
    let v = voter(&updates);
    // 10 Hz on (tick / 10) % 10 == 7, plus one at start and one at the change.
    let periodic = v.iter().filter(|s| (s.header.tick / 10) % 10 == 7).count();
    assert!((395..=400).contains(&periodic), "{periodic}");
    assert_eq!(v.len() - periodic, 2);
    let first = v[0];
    assert_eq!(first.last_vote, "UNANIMOUS");
    assert_eq!(first.pacing, "REALTIME");
    assert!(first
        .channels
        .iter()
        .all(|c| c.state == "LIVE" && c.fault == "NONE"));

    let change = v
        .iter()
        .find(|s| s.channels[1].state == "ISOLATED")
        .unwrap();
    assert_eq!(
        (change.header.tick / 10) % 10,
        0,
        "sent on the change, off schedule"
    );
    assert_eq!(change.channels[1].fault, "EXITED");
    assert_eq!(change.channels[1].isolated_tick, change.header.tick);
    assert_eq!(change.last_vote, "DUPLEX_AGREE");
    let last = v.last().unwrap();
    assert!(last.votes > 3900);
    assert!(last.channels[1].lag_frames > 2000);
    assert_eq!(last.channels[0].state, "LIVE");

    let ev = events(&updates);
    let iso = ev
        .iter()
        .find(|e| e.fault.as_deref() == Some("CHANNEL_ISOLATED"))
        .unwrap();
    assert_eq!(
        iso.text,
        "fault raised: CHANNEL_ISOLATED (value 2.000): isolated: B"
    );
    let state = updates
        .iter()
        .rev()
        .find_map(|u| match u {
            Update::State(s) => Some(s),
            _ => None,
        })
        .unwrap();
    assert!(state.faults.contains(&"CHANNEL_ISOLATED".to_owned()));
}

#[test]
fn stage3_processing_is_deterministic_and_exported() {
    let records = recording();
    let a = replay::process_all(&records, &mut Processor::default());
    let b = replay::process_all(&records, &mut Processor::default());
    let json = |u: &[Update]| -> Vec<String> {
        u.iter()
            .map(|x| serde_json::to_string(x).unwrap())
            .collect()
    };
    assert_eq!(json(&a), json(&b));
    let tags: std::collections::BTreeSet<String> = a
        .iter()
        .map(|u| {
            serde_json::to_value(u).unwrap()["type"]
                .as_str()
                .unwrap()
                .to_owned()
        })
        .collect();
    assert!(
        tags.contains("sensor_health") && tags.contains("voter"),
        "{tags:?}"
    );

    let dir = temp_path("stage3-csv");
    let s = hs_ground::csv::export(&records, &dir, &Default::default()).unwrap();
    assert_eq!(s.rejected, 0);
    assert_eq!(s.sensor_health as usize, health(&a).len());
    assert_eq!(s.voter as usize, voter(&a).len());
    let text = std::fs::read_to_string(dir.join("sensor_health.csv")).unwrap();
    let mut lines = text.lines();
    let header: Vec<&str> = lines.next().unwrap().split(',').collect();
    let last: Vec<&str> = lines.last().unwrap().split(',').collect();
    assert_eq!(header.len(), last.len());
    let col = |name: &str| last[header.iter().position(|h| *h == name).unwrap()];
    assert_eq!(col("gnss_set"), "DUPLEX");
    assert_eq!(col("gnss_c_health"), "ISOLATED");
    assert_eq!(col("gnss_c_isolation"), "CROSS_COMPARE");
    assert_eq!(col("imu_a_health"), "OK");
    let text = std::fs::read_to_string(dir.join("voter.csv")).unwrap();
    let mut lines = text.lines();
    let header: Vec<&str> = lines.next().unwrap().split(',').collect();
    let last: Vec<&str> = lines.last().unwrap().split(',').collect();
    assert_eq!(header.len(), last.len());
    let col = |name: &str| last[header.iter().position(|h| *h == name).unwrap()];
    assert_eq!((col("b_state"), col("b_fault")), ("ISOLATED", "EXITED"));
    assert_eq!(col("last_vote"), "DUPLEX_AGREE");
    std::fs::remove_dir_all(&dir).ok();
}

/// A newer fsw or voter: enum values this build does not define are kept,
/// counted as decode warnings (never rejections) and shown as `UNKNOWN(n)`
/// in the views and the CSV export.
#[test]
fn unknown_enum_values_in_stage3_messages() {
    let mut h = SensorHealth::default();
    h.set_status[2] = Open::Unknown(6);
    h.gnss_health[0] = Open::Unknown(99);
    h.imu_isolation[1] = Open::Unknown(7);
    let mut v = VoterStatus::default();
    v.channel_state[0] = Open::Unknown(4);
    v.channel_fault[2] = Open::Unknown(7);
    v.last_vote = Open::Unknown(5);
    v.pacing = Open::Unknown(2);
    v.telemetry_channel = Open::Unknown(3);
    let meta = |seq: u16| PacketMeta {
        seq_count: seq,
        tick: 30 + u64::from(seq) * 100,
        met_us: 30_000,
    };
    let hb = h.encode(&meta(0)).to_vec();
    let vb = v.encode(&meta(1)).to_vec();

    let mut p = Processor::default();
    let mut out = Vec::new();
    assert!(p
        .ingest(Source::Telemetry, Duration::ZERO, &hb, &mut out)
        .is_some());
    assert!(p
        .ingest(Source::Telemetry, Duration::from_millis(1), &vb, &mut out)
        .is_some());
    let st = p.stats(Duration::from_millis(2));
    assert_eq!(st.rejected.total(), 0);
    assert_eq!(st.warnings.unknown_enum_packets, 2);
    assert_eq!(st.warnings.unknown_enum_values, 8);
    let hv = health(&out)[0];
    assert_eq!(hv.kinds[2].set_status, "UNKNOWN(6)");
    assert_eq!(hv.kinds[1].units[0].health, "UNKNOWN(99)");
    assert_eq!(hv.kinds[0].units[1].isolation, "UNKNOWN(7)");
    assert_eq!(hv.unknown_enum_values, 3);
    let vv = voter(&out)[0];
    assert_eq!(vv.channels[0].state, "UNKNOWN(4)");
    assert_eq!(vv.channels[2].fault, "UNKNOWN(7)");
    assert_eq!(
        (
            vv.last_vote.as_str(),
            vv.pacing.as_str(),
            vv.telemetry_channel.as_str()
        ),
        ("UNKNOWN(5)", "UNKNOWN(2)", "UNKNOWN(3)")
    );
    assert_eq!(vv.unknown_enum_values, 5);

    let records = vec![
        Record {
            rx: Duration::ZERO,
            source: Source::Telemetry,
            bytes: hb,
        },
        Record {
            rx: Duration::from_millis(1),
            source: Source::Telemetry,
            bytes: vb,
        },
    ];
    let dir = temp_path("stage3-unknown-csv");
    let s = hs_ground::csv::export(&records, &dir, &Default::default()).unwrap();
    assert_eq!((s.sensor_health, s.voter, s.rejected), (1, 1, 0));
    assert_eq!(s.unknown_enum_values, 8);
    let health_csv = std::fs::read_to_string(dir.join("sensor_health.csv")).unwrap();
    assert!(health_csv.contains("UNKNOWN(99)") && health_csv.contains("UNKNOWN(6)"));
    let voter_csv = std::fs::read_to_string(dir.join("voter.csv")).unwrap();
    assert!(voter_csv.contains("UNKNOWN(5)") && voter_csv.contains("UNKNOWN(3)"));
    std::fs::remove_dir_all(&dir).ok();
}

/// The cross-language golden `SensorHealth` and `VoterStatus` (msggen's
/// vectors) are accepted on the downlink port and produce their views.
#[test]
fn golden_stage3_packets_produce_views() {
    let path = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../interface/golden/vectors.toml"
    );
    let doc: toml::Table = std::fs::read_to_string(path).unwrap().parse().unwrap();
    for (name, tag) in [("SensorHealth", "sensor_health"), ("VoterStatus", "voter")] {
        let hex = doc[name]["bytes"].as_str().unwrap();
        let bytes: Vec<u8> = (0..hex.len())
            .step_by(2)
            .map(|i| u8::from_str_radix(&hex[i..i + 2], 16).unwrap())
            .collect();
        let mut p = Processor::default();
        let mut out = Vec::new();
        assert!(
            p.ingest(Source::Telemetry, Duration::ZERO, &bytes, &mut out)
                .is_some(),
            "{name} rejected"
        );
        let view = out
            .iter()
            .find(|u| !matches!(u, Update::Link { .. }))
            .unwrap();
        let json = serde_json::to_value(view).unwrap();
        assert_eq!(json["type"], tag, "{name}");
        assert_eq!(
            json["seq"],
            doc[name]["seq_count"].as_integer().unwrap(),
            "{name}"
        );
        assert_eq!(
            json["tick"],
            doc[name]["tick"].as_integer().unwrap(),
            "{name}"
        );
    }
}

/// The one data row of a CSV file, keyed by its header names.
fn csv_row(path: &std::path::Path) -> std::collections::HashMap<String, String> {
    let text = std::fs::read_to_string(path).unwrap();
    let mut lines = text.lines();
    let header: Vec<&str> = lines.next().unwrap().split(',').collect();
    let row: Vec<&str> = lines.next().unwrap().split(',').collect();
    assert!(lines.next().is_none(), "one row expected");
    assert_eq!(header.len(), row.len(), "header and row widths");
    let map: std::collections::HashMap<_, _> = header
        .iter()
        .zip(&row)
        .map(|(h, r)| ((*h).to_owned(), (*r).to_owned()))
        .collect();
    assert_eq!(map.len(), header.len(), "duplicate column names");
    map
}

/// Every column of `sensor_health.csv` and `voter.csv` holds the field its
/// header names: each field gets its own value and is read back by name, so
/// a swap in the row or in the header fails.
#[test]
fn stage3_csv_columns_match_their_headers() {
    let mut n = 0u32;
    let mut next = || {
        n += 1;
        n
    };
    let mut h = SensorHealth {
        management_enabled: true,
        gnss_calibrated: true,
        leg_contact: [true, false, true, true, false, false, true, false],
        leg_disqualified: [false, true, true, false, true, false, false, true],
        ..Default::default()
    };
    let mut e = 0u8;
    let mut enum_value = || {
        e += 1;
        100 + e
    };
    for s in &mut h.set_status {
        *s = Open::Unknown(enum_value());
    }
    for k in [
        &mut h.imu_health,
        &mut h.gnss_health,
        &mut h.altimeter_health,
    ] {
        for x in k.iter_mut() {
            *x = Open::Unknown(enum_value());
        }
    }
    for k in [
        &mut h.imu_isolation,
        &mut h.gnss_isolation,
        &mut h.altimeter_isolation,
    ] {
        for x in k.iter_mut() {
            *x = Open::Unknown(enum_value());
        }
    }
    for k in [
        &mut h.imu_test_statistic,
        &mut h.gnss_test_statistic,
        &mut h.altimeter_test_statistic,
    ] {
        for x in k.iter_mut() {
            *x = next() as f32 + 0.5;
        }
    }
    for k in [
        &mut h.imu_excluded,
        &mut h.gnss_excluded,
        &mut h.altimeter_excluded,
    ] {
        for x in k.iter_mut() {
            *x = next();
        }
    }
    for x in &mut h.gnss_calibration_m {
        *x = next() as f32 + 0.25;
    }
    h.legs_closed = next() as u8;
    h.monitor_flags = next();
    for x in &mut h.gnss_bias_est_m {
        *x = next() as f32 + 0.125;
    }
    for x in &mut h.gnss_bias_sigma_m {
        *x = next() as f32 + 0.375;
    }
    h.altimeter_bias_est_m = next() as f32 + 0.625;
    h.altimeter_bias_sigma_m = next() as f32 + 0.875;
    h.gimbal_trim_rad = [next() as f32 + 0.5, next() as f32 + 0.5];

    let mut v = VoterStatus::default();
    for c in 0..3 {
        v.channel_state[c] = Open::Unknown(enum_value());
        v.channel_fault[c] = Open::Unknown(enum_value());
        v.isolated_tick[c] = u64::from(next()) + 1_000_000;
        v.miscompares[c] = next();
        v.omissions[c] = next();
        v.retransmissions[c] = next();
        v.rejoins[c] = next();
        v.lag_frames[c] = next();
        v.answer_time_max_us[c] = next();
        v.last_stamp_acked[c] = next();
        v.loop_overruns[c] = next();
        v.planner_wait_max_us[c] = next();
    }
    v.telemetry_channel = Open::Unknown(enum_value());
    v.last_vote = Open::Unknown(enum_value());
    v.votes = next();
    v.no_majority_votes = next();
    v.pacing = Open::Unknown(enum_value());
    v.loop_overrun_mask = next() as u8;
    v.host_overruns = next();

    let meta = |seq: u16| PacketMeta {
        seq_count: seq,
        tick: 30 + u64::from(seq) * 100,
        met_us: 30_000,
    };
    let records = vec![
        Record {
            rx: Duration::ZERO,
            source: Source::Telemetry,
            bytes: h.encode(&meta(0)).to_vec(),
        },
        Record {
            rx: Duration::from_millis(1),
            source: Source::Telemetry,
            bytes: v.encode(&meta(1)).to_vec(),
        },
    ];
    let dir = temp_path("stage3-columns");
    let s = hs_ground::csv::export(&records, &dir, &Default::default()).unwrap();
    assert_eq!((s.sensor_health, s.voter, s.rejected), (1, 1, 0));

    let r = csv_row(&dir.join("sensor_health.csv"));
    let at = |name: &str| r.get(name).unwrap_or_else(|| panic!("no column {name}"));
    assert_eq!(at("management_enabled"), "1");
    let kinds = ["imu", "gnss", "alt"];
    let units = ["a", "b", "c"];
    let health_k = [h.imu_health, h.gnss_health, h.altimeter_health];
    let iso = [h.imu_isolation, h.gnss_isolation, h.altimeter_isolation];
    let stat = [
        h.imu_test_statistic,
        h.gnss_test_statistic,
        h.altimeter_test_statistic,
    ];
    let excl = [h.imu_excluded, h.gnss_excluded, h.altimeter_excluded];
    for (k, kind) in kinds.iter().enumerate() {
        assert_eq!(at(&format!("{kind}_set")), &h.set_status[k].to_string());
        for (u, unit) in units.iter().enumerate() {
            let col = |f: &str| format!("{kind}_{unit}_{f}");
            assert_eq!(at(&col("health")), &health_k[k][u].to_string());
            assert_eq!(at(&col("isolation")), &iso[k][u].to_string());
            assert_eq!(at(&col("stat")), &stat[k][u].to_string());
            assert_eq!(at(&col("excluded")), &excl[k][u].to_string());
        }
    }
    assert_eq!(at("gnss_calibrated"), "1");
    for (u, unit) in units.iter().enumerate() {
        for (a, axis) in ["e", "n", "u"].iter().enumerate() {
            assert_eq!(
                at(&format!("gnss_cal_{unit}_{axis}_m")),
                &h.gnss_calibration_m[3 * u + a].to_string()
            );
        }
    }
    for l in 0..8 {
        assert_eq!(
            at(&format!("leg{l}_contact")),
            &u8::from(h.leg_contact[l]).to_string()
        );
        assert_eq!(
            at(&format!("leg{l}_disqualified")),
            &u8::from(h.leg_disqualified[l]).to_string()
        );
    }
    assert_eq!(at("legs_closed"), &h.legs_closed.to_string());
    assert_eq!(at("monitor_flags"), &h.monitor_flags.to_string());
    for (i, axis) in ["e", "n", "u"].iter().enumerate() {
        assert_eq!(
            at(&format!("gnss_bias_{axis}_m")),
            &h.gnss_bias_est_m[i].to_string()
        );
        assert_eq!(
            at(&format!("gnss_bias_sigma_{axis}_m")),
            &h.gnss_bias_sigma_m[i].to_string()
        );
    }
    assert_eq!(at("alt_bias_m"), &h.altimeter_bias_est_m.to_string());
    assert_eq!(
        at("alt_bias_sigma_m"),
        &h.altimeter_bias_sigma_m.to_string()
    );
    assert_eq!(at("gimbal_trim_x_rad"), &h.gimbal_trim_rad[0].to_string());
    assert_eq!(at("gimbal_trim_y_rad"), &h.gimbal_trim_rad[1].to_string());

    let r = csv_row(&dir.join("voter.csv"));
    let at = |name: &str| r.get(name).unwrap_or_else(|| panic!("no column {name}"));
    for (c, ch) in ["a", "b", "c"].iter().enumerate() {
        let col = |f: &str| format!("{ch}_{f}");
        assert_eq!(at(&col("state")), &v.channel_state[c].to_string());
        assert_eq!(at(&col("fault")), &v.channel_fault[c].to_string());
        assert_eq!(at(&col("isolated_tick")), &v.isolated_tick[c].to_string());
        assert_eq!(at(&col("miscompares")), &v.miscompares[c].to_string());
        assert_eq!(at(&col("omissions")), &v.omissions[c].to_string());
        assert_eq!(
            at(&col("retransmissions")),
            &v.retransmissions[c].to_string()
        );
        assert_eq!(at(&col("rejoins")), &v.rejoins[c].to_string());
        assert_eq!(at(&col("lag_frames")), &v.lag_frames[c].to_string());
        assert_eq!(
            at(&col("answer_time_max_us")),
            &v.answer_time_max_us[c].to_string()
        );
        assert_eq!(
            at(&col("last_stamp_acked")),
            &v.last_stamp_acked[c].to_string()
        );
        assert_eq!(at(&col("loop_overruns")), &v.loop_overruns[c].to_string());
        assert_eq!(
            at(&col("planner_wait_max_us")),
            &v.planner_wait_max_us[c].to_string()
        );
    }
    assert_eq!(at("telemetry_channel"), &v.telemetry_channel.to_string());
    assert_eq!(at("last_vote"), &v.last_vote.to_string());
    assert_eq!(at("votes"), &v.votes.to_string());
    assert_eq!(at("no_majority_votes"), &v.no_majority_votes.to_string());
    assert_eq!(at("pacing"), &v.pacing.to_string());
    assert_eq!(at("loop_overrun_mask"), &v.loop_overrun_mask.to_string());
    assert_eq!(at("host_overruns"), &v.host_overruns.to_string());
    std::fs::remove_dir_all(&dir).ok();
}
