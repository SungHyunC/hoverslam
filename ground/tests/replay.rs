//! Recording and replay: a recording processed twice, or replayed through the
//! station core at any speed, yields identical updates.

use std::sync::Arc;
use std::time::Duration;

use hs_ground::fake::{hover_demo_script, FakeVehicle, Rng};
use hs_ground::recording::{RecordReader, RecordWriter};
use hs_ground::replay::{self, Speed};
use hs_ground::station::{self, CoreConfig, StationMode};
use hs_ground::telemetry::{Processor, Source, Update};
use hs_msgs::Message;

fn temp_path(name: &str) -> std::path::PathBuf {
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    std::env::temp_dir().join(format!("hs-ground-{}-{nanos}-{name}", std::process::id()))
}

/// 30 s of the hover demo with 2 % loss, some reordering, one corrupt packet
/// and a 1.5 s outage, written to a recording file.
fn make_recording(path: &std::path::Path) -> u64 {
    let mut v = FakeVehicle::new(3, hover_demo_script());
    let mut rng = Rng::new(99);
    let mut w = RecordWriter::create(path).unwrap();
    let mut held: Option<(Duration, Vec<u8>)> = None;
    for cycle in 0..3000u64 {
        let rx = Duration::from_micros(cycle * 10_000 + 1_500);
        for mut p in v.step() {
            let corrupt = cycle == 700 && p.len() == hs_msgs::TelemetryState::PACKET_SIZE;
            if corrupt {
                p[30] ^= 0x40;
            } else if (1500..1650).contains(&cycle) || rng.unit() < 0.02 {
                continue;
            }
            if !corrupt && held.is_none() && rng.unit() < 0.01 {
                held = Some((rx, p));
                continue;
            }
            w.write(rx, Source::Telemetry, &p).unwrap();
            if let Some((_, h)) = held.take() {
                w.write(rx, Source::Telemetry, &h).unwrap();
            }
        }
    }
    let n = w.records();
    w.into_inner().unwrap();
    n
}

fn json(updates: &[Update]) -> Vec<String> {
    updates
        .iter()
        .map(|u| serde_json::to_string(u).unwrap())
        .collect()
}

#[test]
fn processing_is_deterministic() {
    let path = temp_path("det.hsrec");
    let n = make_recording(&path);
    let records = RecordReader::open(&path).unwrap().read_all().unwrap();
    assert_eq!(records.len() as u64, n);

    let a = replay::process_all(&records, &mut Processor::default());
    let b = replay::process_all(&records, &mut Processor::default());
    assert_eq!(json(&a), json(&b));

    // The impairments are visible and accounted for.
    let Some(Update::Stats(stats)) = a.last() else {
        panic!("final stats missing")
    };
    let state = stats
        .apids
        .iter()
        .find(|s| s.name == "TelemetryState")
        .unwrap();
    assert!(state.seq.lost > 50, "{:?}", state.seq);
    assert!(state.seq.reordered > 0, "{:?}", state.seq);
    assert_eq!(stats.rejected.bad_crc, 1);
    assert_eq!(stats.telemetry.los_count, 1);
    assert_eq!(stats.telemetry.aos_count, 2);
    let modes: Vec<_> = a
        .iter()
        .filter_map(|u| match u {
            Update::Event(e) if e.kind == "MODE_CHANGE" => e.mode_to.clone(),
            _ => None,
        })
        .collect();
    assert!(modes.iter().any(|m| m == "HOVER"), "{modes:?}");
    std::fs::remove_file(&path).ok();
}

/// Replays through the real station core and collects the per-packet JSON.
async fn replay_through_core(
    records: Vec<hs_ground::recording::Record>,
    speed: Speed,
) -> Vec<String> {
    let (handle, core) = station::spawn_core(CoreConfig::new(StationMode::Replay));
    let mut rx = handle.output.subscribe();
    let collector = tokio::spawn(async move {
        let mut got: Vec<Arc<str>> = Vec::new();
        while let Ok(m) = rx.recv().await {
            got.push(m);
        }
        got
    });
    replay::run(records, speed, handle.clone()).await.unwrap();
    drop(handle);
    core.await.unwrap();
    collector
        .await
        .unwrap()
        .iter()
        .filter(|m| !m.contains(r#""type":"stats""#))
        .map(|m| m.to_string())
        .collect()
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn replay_speed_does_not_change_updates() {
    let path = temp_path("speed.hsrec");
    make_recording(&path);
    let records = RecordReader::open(&path).unwrap().read_all().unwrap();
    // Reference: offline processing, without stats.
    let reference: Vec<String> = json(&replay::process_all(&records, &mut Processor::default()))
        .into_iter()
        .filter(|m| !m.contains(r#""type":"stats""#))
        .collect();

    let first_5s: Vec<_> = records
        .iter()
        .filter(|r| r.rx < Duration::from_secs(5))
        .cloned()
        .collect();
    let fast = replay_through_core(records.clone(), Speed::Unpaced).await;
    assert_eq!(fast, reference);

    // Paced at 20x: 5 s of data in about 0.25 s, same updates.
    let t0 = std::time::Instant::now();
    let paced = replay_through_core(first_5s.clone(), Speed::Factor(20.0)).await;
    let took = t0.elapsed();
    let reference_5s = {
        let mut p = Processor::default();
        json(&replay::process_all(&first_5s, &mut p))
            .into_iter()
            .filter(|m| !m.contains(r#""type":"stats""#))
            .collect::<Vec<_>>()
    };
    assert_eq!(paced, reference_5s);
    assert!(took >= Duration::from_millis(200), "too fast: {took:?}");
    assert!(took < Duration::from_secs(3), "too slow: {took:?}");
    std::fs::remove_file(&path).ok();
}

#[test]
fn csv_export_has_every_packet() {
    let path = temp_path("csv.hsrec");
    make_recording(&path);
    let records = RecordReader::open(&path).unwrap().read_all().unwrap();
    let dir = temp_path("csv");
    let s = hs_ground::csv::export(
        &records,
        &dir,
        &hs_ground::vehicle::VehicleConfig::builtin(),
    )
    .unwrap();
    assert_eq!(s.rejected, 1);
    assert_eq!(s.states + s.events + s.rejected, records.len() as u64);
    let state = std::fs::read_to_string(dir.join("state.csv")).unwrap();
    let mut lines = state.lines();
    let header_cols = lines.next().unwrap().split(',').count();
    assert_eq!(header_cols, 67);
    for l in lines {
        assert_eq!(l.split(',').count(), header_cols, "{l}");
    }
    let events = std::fs::read_to_string(dir.join("events.csv")).unwrap();
    assert!(events.contains("MODE_CHANGE"));
    std::fs::remove_dir_all(&dir).ok();
    std::fs::remove_file(&path).ok();
}

#[test]
fn csv_export_names_unknown_codes_and_leaves_unused_columns_empty() {
    use hs_msgs::{EventKind, FlightMode, Open, PacketMeta, TelemetryEvent};
    let path = temp_path("unknown.hsrec");
    let mut w = RecordWriter::create(&path).unwrap();
    let info = TelemetryEvent {
        event_id: 1,
        kind: EventKind::Info.into(),
        code: Open::Unknown(250),
        value: 0.5,
        ..Default::default()
    };
    let mode = TelemetryEvent {
        event_id: 2,
        kind: EventKind::ModeChange.into(),
        mode_from: FlightMode::Idle.into(),
        mode_to: FlightMode::Armed.into(),
        ..Default::default()
    };
    for (i, e) in [info, mode].iter().enumerate() {
        let meta = PacketMeta {
            seq_count: i as u16,
            ..Default::default()
        };
        w.write(
            Duration::from_millis(i as u64),
            Source::Telemetry,
            &e.encode(&meta),
        )
        .unwrap();
    }
    w.into_inner().unwrap();
    let reader = RecordReader::open(&path).unwrap();
    assert_eq!(reader.schema_notice(&path), None);
    let records = reader.read_all().unwrap();
    let dir = temp_path("unknown-csv");
    let s = hs_ground::csv::export(
        &records,
        &dir,
        &hs_ground::vehicle::VehicleConfig::builtin(),
    )
    .unwrap();
    assert_eq!((s.events, s.rejected, s.unknown_enum_values), (2, 0, 1));
    let csv = std::fs::read_to_string(dir.join("events.csv")).unwrap();
    let rows: Vec<Vec<&str>> = csv.lines().map(|l| l.split(',').collect()).collect();
    let col = |name: &str| rows[0].iter().position(|c| *c == name).unwrap();
    let (code, mode_to, opcode) = (col("code"), col("mode_to"), col("cmd_opcode"));
    assert_eq!(rows[1][code], "UNKNOWN(250)");
    assert_eq!((rows[1][mode_to], rows[1][opcode]), ("", ""));
    assert_eq!(*rows[1].last().unwrap(), "UNKNOWN(250) (value 0.500)");
    assert_eq!((rows[2][code], rows[2][mode_to]), ("", "ARMED"));
    std::fs::remove_dir_all(&dir).ok();
    std::fs::remove_file(&path).ok();
}

#[test]
fn schema_mismatch_notice_says_what_and_how() {
    let file = std::path::Path::new("runs/old.hsrec");
    assert_eq!(
        hs_ground::recording::schema_notice(file, hs_msgs::SCHEMA_HASH),
        None
    );
    let n = hs_ground::recording::schema_notice(file, 0xC571_2E91_394D_3E46).unwrap();
    assert!(n.contains("runs/old.hsrec"), "{n}");
    assert!(n.contains("0xC5712E91394D3E46"), "{n}");
    assert!(
        n.contains(&format!("0x{:016X}", hs_msgs::SCHEMA_HASH)),
        "{n}"
    );
    assert!(n.contains("git log -S 0xC5712E91394D3E46"), "{n}");
}
