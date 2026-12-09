//! Tests of hs-nav-replay and hs-nav-compare (docs/nav.md section 10.3) on a
//! sensor log made from the reference vector's frames, which exercise every
//! path of the filter.

use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::sync::OnceLock;

use hs_msgs::{Message, PacketMeta, SensorFrame, HEADER_SIZE};
use hs_nav::compare::Quantity;
use hs_nav::{count, Frame, NavFilter};
use hs_nav_replay::{
    compare_files, replay, replay_file, CompareError, CompareOptions, CompareOutcome, Config,
};
use hs_sensorlog::{
    config_hash, fnv1a64, implementation, NavOutputHeader, NavOutputReader, NavRecord,
    SensorLogHeader, SensorLogWriter, COVARIANCE_ENTRIES, FILE_HEADER_SIZE, NAV_RECORD_SIZE,
    STATE_NUMBERS,
};

const REPLAY: &str = env!("CARGO_BIN_EXE_hs-nav-replay");
const COMPARE: &str = env!("CARGO_BIN_EXE_hs-nav-compare");

fn root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn config_file(name: &str) -> PathBuf {
    root().join("config").join(name)
}

/// An empty directory for one test's files.
fn scratch(test: &str) -> PathBuf {
    let d = PathBuf::from(env!("CARGO_TARGET_TMPDIR"))
        .join("nav-replay-tests")
        .join(test);
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

fn write(dir: &Path, name: &str, bytes: &[u8]) -> PathBuf {
    let path = dir.join(name);
    std::fs::write(&path, bytes).unwrap();
    path
}

struct Fixture {
    frames: Vec<Frame>,
    config: Config,
    /// Sensor log of `frames`.
    log: Vec<u8>,
    /// `replay` of `log`.
    nav: Vec<u8>,
}

fn log_header(config: &Config) -> SensorLogHeader {
    SensorLogHeader {
        protocol_version: hs_msgs::PROTOCOL_VERSION,
        schema_hash: hs_msgs::SCHEMA_HASH,
        vehicle_hash: config.vehicle_hash,
        site_hash: config.site_hash,
        seed: 0,
        physics_rate_hz: 1000,
        fsw_rate_divider: 10,
        scenario_hash: 0,
    }
}

fn sensor_log(frames: &[Frame], header: &SensorLogHeader) -> Vec<u8> {
    let mut w = SensorLogWriter::new(Vec::new(), header).unwrap();
    let mut buf = vec![0u8; SensorFrame::PACKET_SIZE];
    for (i, f) in frames.iter().enumerate() {
        let meta = PacketMeta {
            seq_count: u16::try_from(i % 0x4000).unwrap(),
            tick: f.tick,
            met_us: f.met_us,
        };
        let packet = f.to_packet();
        let n = packet.encode_into(&meta, &mut buf).unwrap();
        w.write_packet(&buf[..n]).unwrap();
    }
    w.finish().unwrap()
}

/// Byte offset of SensorFrame record `k` (its length prefix) in a log.
fn log_record(k: usize) -> usize {
    FILE_HEADER_SIZE + k * (2 + SensorFrame::PACKET_SIZE)
}

fn fixture() -> &'static Fixture {
    static FIXTURE: OnceLock<Fixture> = OnceLock::new();
    FIXTURE.get_or_init(|| {
        let text = std::fs::read_to_string(root().join("interface/nav/reference_vector.json"))
            .expect("reading the reference vector");
        let mut v: serde_json::Value = serde_json::from_str(&text).unwrap();
        let frames: Vec<Frame> = serde_json::from_value(v["frames"].take()).unwrap();
        let config = Config::load(
            &config_file("vehicle.toml"),
            &config_file("site.toml"),
            &config_file("nav.toml"),
        )
        .expect("the repository configuration loads");
        let log = sensor_log(&frames, &log_header(&config));
        let mut nav = Vec::new();
        replay(&log, &config, &mut nav).expect("the replay succeeds");
        Fixture {
            frames,
            config,
            log,
            nav,
        }
    })
}

/// The fixture's nav output as another implementation would write it.
fn as_python(nav: &[u8]) -> Vec<u8> {
    let mut b = nav.to_vec();
    b[10..12].copy_from_slice(&implementation::PYTHON_REFERENCE.to_be_bytes());
    b
}

/// Byte offset of nav output record `k`.
fn nav_record(k: usize) -> usize {
    FILE_HEADER_SIZE + k * NAV_RECORD_SIZE
}

fn get_f64(b: &[u8], at: usize) -> f64 {
    f64::from_be_bytes(b[at..at + 8].try_into().unwrap())
}

/// Replaces the f64 at `at` by `f` of it.
fn update_f64(b: &mut [u8], at: usize, f: impl FnOnce(f64) -> f64) {
    let v = f(get_f64(b, at));
    b[at..at + 8].copy_from_slice(&v.to_be_bytes());
}

/// Offsets in a record (docs/nav.md section 10.2): the state follows tick,
/// met_us, nav_status and fused_met_us (25 bytes), then the covariance and
/// the counts.
const STATE_OFFSET: usize = 25;
const COVARIANCE_OFFSET: usize = STATE_OFFSET + 8 * STATE_NUMBERS;
const COUNTS_OFFSET: usize = COVARIANCE_OFFSET + 8 * COVARIANCE_ENTRIES;

fn state_at(k: usize, s: usize) -> usize {
    nav_record(k) + STATE_OFFSET + 8 * s
}

fn cov_at(k: usize, i: usize, j: usize) -> usize {
    nav_record(k) + COVARIANCE_OFFSET + 8 * NavRecord::cov_index(i, j)
}

fn count_at(k: usize, c: usize) -> usize {
    nav_record(k) + COUNTS_OFFSET + 4 * c
}

fn compare_bytes(test: &str, reference: &[u8], candidate: &[u8]) -> CompareOutcome {
    let d = scratch(test);
    let b = write(&d, "reference.hsnav", reference);
    let a = write(&d, "candidate.hsnav", candidate);
    match compare_files(&b, &a, CompareOptions::default()) {
        Ok(o) => o,
        Err(e) => panic!("{e}"),
    }
}

// ---------------------------------------------------------------------------
// hs-nav-replay
// ---------------------------------------------------------------------------

#[test]
fn replay_writes_the_header_and_one_record_per_frame() {
    let fx = fixture();
    let mut r = NavOutputReader::new(&fx.nav[..]).unwrap();
    let read = |name| config_hash(&std::fs::read(config_file(name)).unwrap());
    assert_eq!(
        r.header(),
        NavOutputHeader {
            implementation: implementation::RUST,
            sensor_log_hash: fnv1a64(&fx.log),
            vehicle_hash: read("vehicle.toml"),
            site_hash: read("site.toml"),
            nav_hash: read("nav.toml"),
            schema_hash: hs_msgs::SCHEMA_HASH,
        }
    );
    let mut nav = NavFilter::new(fx.config.params.clone()).unwrap();
    let mut n = 0;
    while let Some(record) = r.next_record().unwrap() {
        let expected = nav.step(&fx.frames[n]);
        assert!(record.encode() == expected.encode(), "record {n}");
        n += 1;
    }
    assert_eq!(n, fx.frames.len());
    assert_eq!(fx.nav.len(), nav_record(n));
}

#[test]
fn replay_counts_frames_and_ignored_frames() {
    let fx = fixture();
    let stats = replay(&fx.log, &fx.config, std::io::sink()).unwrap();
    assert_eq!(stats.frames, fx.frames.len() as u64);
    // The vector repeats one MET (docs/nav.md section 11.1).
    assert_eq!(stats.ignored, 1);
    assert_eq!(stats.step_times.len(), fx.frames.len());
    assert!(stats.warnings.is_empty(), "{:?}", stats.warnings);
    let mut nav = NavFilter::new(fx.config.params.clone()).unwrap();
    for f in &fx.frames {
        nav.step(f);
    }
    assert_eq!(&stats.last, nav.record());
}

#[test]
fn replay_warns_about_a_log_of_another_configuration() {
    let fx = fixture();
    let mut header = log_header(&fx.config);
    header.vehicle_hash ^= 1;
    header.schema_hash ^= 1;
    let log = sensor_log(&fx.frames[..40], &header);
    let stats = replay(&log, &fx.config, std::io::sink()).unwrap();
    assert_eq!(stats.frames, 40);
    assert_eq!(stats.warnings.len(), 2, "{:?}", stats.warnings);
    assert!(stats.warnings[0].contains("vehicle.toml"));
    assert!(stats.warnings[1].contains("schema"));
}

#[test]
fn replay_refuses_an_invalid_packet_and_names_the_record() {
    let fx = fixture();
    // One flipped bit: the CRC no longer matches.
    let mut log = fx.log.clone();
    log[log_record(7) + 2 + HEADER_SIZE + 3] ^= 0x10;
    let e = format!(
        "{:#}",
        replay(&log, &fx.config, std::io::sink()).unwrap_err()
    );
    assert!(e.contains("record 7 at byte"), "{e}");
    // A bool byte that is neither 0 nor 1, with a valid CRC.
    let mut log = fx.log.clone();
    let start = log_record(9) + 2;
    let packet = &mut log[start..start + SensorFrame::PACKET_SIZE];
    packet[HEADER_SIZE + 144] = 2; // imu_valid[0]
    let body = packet.len() - 2;
    let crc = hs_msgs::crc16_ccitt_false(&packet[..body]);
    packet[body..].copy_from_slice(&crc.to_be_bytes());
    let e = format!(
        "{:#}",
        replay(&log, &fx.config, std::io::sink()).unwrap_err()
    );
    assert!(e.contains("record 9 at byte") && e.contains("bool"), "{e}");
    // A packet of another message.
    let mut log = fx.log.clone();
    log[log_record(3) + 2 + 1] ^= 0x01; // APID 0x020 -> 0x021
    let e = format!(
        "{:#}",
        replay(&log, &fx.config, std::io::sink()).unwrap_err()
    );
    assert!(e.contains("record 3 at byte"), "{e}");
}

#[test]
fn replay_ends_at_a_truncated_record_and_refuses_an_empty_one() {
    let fx = fixture();
    let n = fx.frames.len();
    let stats = replay(&fx.log[..fx.log.len() - 5], &fx.config, std::io::sink()).unwrap();
    assert_eq!(
        stats.frames,
        n as u64 - 1,
        "a truncated last record ends the log"
    );
    let stats = replay(
        &fx.log[..log_record(n - 1) + 1],
        &fx.config,
        std::io::sink(),
    )
    .unwrap();
    assert_eq!(
        stats.frames,
        n as u64 - 1,
        "half a length prefix ends the log"
    );
    let mut log = fx.log[..log_record(3)].to_vec();
    log.extend_from_slice(&[0, 0]);
    let e = format!(
        "{:#}",
        replay(&log, &fx.config, std::io::sink()).unwrap_err()
    );
    assert!(e.contains("length 0"), "{e}");
    let e = format!(
        "{:#}",
        replay(&fx.log[..20], &fx.config, std::io::sink()).unwrap_err()
    );
    assert!(e.contains("header"), "{e}");
}

#[test]
fn replay_file_leaves_no_output_when_it_fails() {
    let fx = fixture();
    let d = scratch("replay_file_leaves_no_output_when_it_fails");
    let mut log = fx.log.clone();
    log[log_record(100) + 2 + HEADER_SIZE] ^= 0xFF;
    let log = write(&d, "bad.hssens", &log);
    let out = d.join("bad.hsnav");
    let stats = d.join("stats.json");
    assert!(replay_file(&log, &fx.config, &out, Some(&stats)).is_err());
    assert!(!out.exists());
    assert!(!d.join("bad.hsnav.partial").exists());
    assert!(!stats.exists());
    // Stats that cannot be written fail the replay before the output appears.
    let good = write(&d, "good.hssens", &fx.log);
    let nowhere = d.join("missing-directory").join("stats.json");
    assert!(replay_file(&good, &fx.config, &out, Some(&nowhere)).is_err());
    assert!(!out.exists());
    assert!(!d.join("bad.hsnav.partial").exists());
    // On success both exist.
    replay_file(&good, &fx.config, &out, Some(&stats)).unwrap();
    assert_eq!(std::fs::read(&out).unwrap(), fx.nav);
    let report: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(&stats).unwrap()).unwrap();
    assert_eq!(report["frames"], fx.frames.len());
}

// ---------------------------------------------------------------------------
// hs-nav-compare
// ---------------------------------------------------------------------------

#[test]
fn identical_outputs_agree() {
    let fx = fixture();
    let o = compare_bytes("identical_outputs_agree", &as_python(&fx.nav), &fx.nav);
    assert!(o.agree());
    assert_eq!(o.first_difference(), None);
    assert_eq!(
        (o.reference_records, o.candidate_records),
        (fx.frames.len(), fx.frames.len())
    );
    assert_eq!(o.comparison.frames, fx.frames.len());
    let (state, q) = o.comparison.worst_state();
    assert_eq!((state.normalized, q.normalized), (0.0, 0.0));
    assert_eq!(o.comparison.covariance.normalized, 0.0);
    assert_eq!(o.reference.implementation, implementation::PYTHON_REFERENCE);
    assert_eq!(o.candidate.implementation, implementation::RUST);
}

#[test]
fn a_state_difference_is_reported_at_its_frame_and_quantity() {
    let fx = fixture();
    let mut a = fx.nav.clone();
    for k in [400, 200] {
        let at = state_at(k, 4); // v_y
        update_f64(&mut a, at, |x| x + 1e-6);
    }
    let o = compare_bytes("a_state_difference", &as_python(&fx.nav), &a);
    assert!(!o.agree());
    let d = o.comparison.first.expect("a difference");
    assert_eq!((d.frame, d.quantity), (200, Quantity::State(4)));
    assert_eq!(
        (d.tick, d.met_us),
        (fx.frames[200].tick, fx.frames[200].met_us)
    );
    assert_eq!(o.comparison.differing_frames, 2);
    let text = o.first_difference().unwrap();
    assert!(
        text.starts_with("frame 200 ") && text.contains("state[v_y]"),
        "{text}"
    );
    let (state, q) = o.comparison.worst_state();
    assert_eq!(state.element.0, 4);
    assert!(state.normalized > 1e-9);
    assert_eq!(q.normalized, 0.0);
}

#[test]
fn a_difference_within_the_tolerance_agrees_and_is_measured() {
    let fx = fixture();
    let mut a = fx.nav.clone();
    let at = state_at(300, 0); // p_x, scaled by |p_x| + sigma_x
    let scale = get_f64(&a, at).abs() + get_f64(&a, cov_at(300, 0, 0)).sqrt();
    update_f64(&mut a, at, |x| x + 1e-12 * scale);
    let at = cov_at(310, 2, 2);
    update_f64(&mut a, at, |x| x * (1.0 + 1e-12));
    let o = compare_bytes("within_the_tolerance", &as_python(&fx.nav), &a);
    assert!(o.agree(), "{:?}", o.first_difference());
    let (state, _) = o.comparison.worst_state();
    assert!(state.normalized > 0.0 && state.normalized < 1e-9);
    assert_eq!((state.frame, state.element.0), (300, 0));
    let c = o.comparison.covariance;
    assert!(c.normalized > 0.0 && c.normalized < 1e-9);
    assert_eq!((c.frame, c.element), (310, (2, 2)));
}

#[test]
fn counter_status_and_covariance_differences_are_reported() {
    let fx = fixture();
    let k = 450;
    let mut a = fx.nav.clone();
    let at = count_at(k, count::ALTIMETER_REJECTED);
    a[at + 3] ^= 1;
    let o = compare_bytes("counter_difference", &as_python(&fx.nav), &a);
    let d = o.comparison.first.unwrap();
    assert_eq!(
        (d.frame, d.quantity),
        (k, Quantity::Count(count::ALTIMETER_REJECTED))
    );
    assert!(o
        .first_difference()
        .unwrap()
        .contains("counts[altimeter_rejected]"));

    let mut a = fx.nav.clone();
    a[nav_record(k) + 16] ^= 1;
    let o = compare_bytes("status_difference", &as_python(&fx.nav), &a);
    assert_eq!(o.comparison.first.unwrap().quantity, Quantity::NavStatus);

    // An off-diagonal entry, by more than the tolerance of its scale.
    let mut a = fx.nav.clone();
    let scale = (get_f64(&a, cov_at(k, 3, 3)) * get_f64(&a, cov_at(k, 7, 7))).sqrt();
    let at = cov_at(k, 3, 7);
    update_f64(&mut a, at, |x| x + 1e-6 * scale);
    let o = compare_bytes("covariance_difference", &as_python(&fx.nav), &a);
    let d = o.comparison.first.unwrap();
    assert_eq!((d.frame, d.quantity), (k, Quantity::Covariance(3, 7)));
    assert!(o.first_difference().unwrap().contains("P[3][7]"));
    assert_eq!(o.comparison.covariance.element, (3, 7));
}

#[test]
fn a_missing_record_is_a_difference() {
    let fx = fixture();
    let a = &fx.nav[..fx.nav.len() - NAV_RECORD_SIZE];
    let o = compare_bytes("a_missing_record", &as_python(&fx.nav), a);
    assert!(!o.agree());
    assert!(o.comparison.agree(), "the common records agree");
    assert_eq!(o.comparison.frames, fx.frames.len() - 1);
    let text = o.first_difference().unwrap();
    assert!(text.contains("record count"), "{text}");
    // A partial record is an error, not a shorter file.
    let d = scratch("a_partial_record");
    let b = write(&d, "reference.hsnav", &as_python(&fx.nav));
    let a = write(&d, "candidate.hsnav", &fx.nav[..fx.nav.len() - 9]);
    assert!(matches!(
        compare_files(&b, &a, CompareOptions::default()),
        Err(CompareError::Failed(_))
    ));
}

#[test]
fn outputs_of_different_inputs_are_refused() {
    let fx = fixture();
    let d = scratch("outputs_of_different_inputs_are_refused");
    let b = write(&d, "reference.hsnav", &as_python(&fx.nav));
    for (offset, what) in [
        (16, "input sensor log"),
        (24, "vehicle.toml"),
        (32, "site.toml"),
        (40, "nav.toml"),
    ] {
        let mut a = fx.nav.clone();
        a[offset + 7] ^= 1;
        let a = write(&d, "candidate.hsnav", &a);
        match compare_files(&b, &a, CompareOptions::default()) {
            Err(CompareError::Refused(s)) => assert!(s.contains(what), "{s}"),
            Err(e) => panic!("{what}: {e}"),
            Ok(_) => panic!("{what}: compared"),
        }
    }
    // Another packet schema is a warning only: the records still compare.
    let mut a = fx.nav.clone();
    a[55] ^= 1;
    let a = write(&d, "candidate.hsnav", &a);
    let o = compare_files(&b, &a, CompareOptions::default()).unwrap();
    assert!(o.agree());
    assert_eq!(o.warnings.len(), 1);
}

#[test]
fn outputs_of_the_same_implementation_are_refused_unless_asked() {
    let fx = fixture();
    let d = scratch("outputs_of_the_same_implementation_are_refused_unless_asked");
    let rust = write(&d, "rust.hsnav", &fx.nav);
    let python = write(&d, "python.hsnav", &as_python(&fx.nav));
    // A file against itself, and two files of the same implementation.
    for (b, a) in [(&rust, &rust), (&python, &python)] {
        match compare_files(b, a, CompareOptions::default()) {
            Err(e @ CompareError::SameImplementation(_)) => {
                assert!(e.to_string().contains("cross-checks nothing"), "{e}")
            }
            Err(e) => panic!("{e}"),
            Ok(_) => panic!("compared {} with itself", b.display()),
        }
    }
    let regression = CompareOptions {
        same_implementation: true,
        ..CompareOptions::default()
    };
    let o = compare_files(&rust, &rust, regression).unwrap();
    assert!(o.agree());
    assert_eq!(o.comparison.frames, fx.frames.len());
    // Only the codes matter: any two different ones compare.
    let mut cpp = fx.nav.clone();
    cpp[10..12].copy_from_slice(&implementation::FSW_CPP.to_be_bytes());
    let cpp = write(&d, "cpp.hsnav", &cpp);
    assert!(compare_files(&rust, &cpp, CompareOptions::default())
        .unwrap()
        .agree());
}

// ---------------------------------------------------------------------------
// Command lines
// ---------------------------------------------------------------------------

fn run(exe: &str, args: &[&Path]) -> Output {
    Command::new(exe).args(args).output().unwrap()
}

fn text(b: &[u8]) -> String {
    String::from_utf8_lossy(b).into_owned()
}

#[test]
fn compare_cli_exit_codes_and_report() {
    let fx = fixture();
    let d = scratch("compare_cli_exit_codes_and_report");
    let b = write(&d, "python.hsnav", &as_python(&fx.nav));
    let same = write(&d, "same.hsnav", &fx.nav);
    let o = run(COMPARE, &[&b, &same]);
    assert_eq!(o.status.code(), Some(0), "{}", text(&o.stderr));
    assert!(text(&o.stdout).starts_with("AGREE"));

    let mut a = fx.nav.clone();
    let at = state_at(400, 4);
    update_f64(&mut a, at, |x| x + 1e-6);
    let differ = write(&d, "differ.hsnav", &a);
    let json = d.join("report.json");
    let o = run(COMPARE, &[Path::new("--json"), &json, &b, &differ]);
    assert_eq!(o.status.code(), Some(1), "{}", text(&o.stderr));
    let out = text(&o.stdout);
    assert!(out.starts_with("DIFFER"), "{out}");
    assert!(
        out.contains("first difference: frame 400 ") && out.contains("state[v_y]"),
        "{out}"
    );
    let report: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(&json).unwrap()).unwrap();
    assert_eq!(report["agree"], false);
    assert_eq!(report["first_difference"]["frame"], 400);
    assert_eq!(report["first_difference"]["quantity"], "state[v_y]");
    assert_eq!(report["max_normalized_by_quantity"]["v_y"]["frame"], 400);

    let mut a = fx.nav.clone();
    a[47] ^= 1; // nav.toml hash
    let refused = write(&d, "refused.hsnav", &a);
    let o = run(COMPARE, &[&b, &refused]);
    assert_eq!(o.status.code(), Some(2));
    assert!(text(&o.stderr).contains("refused"), "{}", text(&o.stderr));

    let o = run(COMPARE, &[&b, &d.join("missing.hsnav")]);
    assert_eq!(o.status.code(), Some(2));

    // One implementation against itself: refused unless asked.
    let o = run(COMPARE, &[&same, &same]);
    assert_eq!(o.status.code(), Some(2));
    let err = text(&o.stderr);
    assert!(
        err.contains("implementation 2 (Rust)") && err.contains("--same-implementation"),
        "{err}"
    );
    let o = run(COMPARE, &[Path::new("--same-implementation"), &same, &same]);
    assert_eq!(o.status.code(), Some(0), "{}", text(&o.stderr));
    assert!(text(&o.stdout).starts_with("AGREE"));
}

#[test]
fn replay_cli_writes_what_the_library_writes() {
    let fx = fixture();
    let d = scratch("replay_cli_writes_what_the_library_writes");
    let log = write(&d, "sensors.hssens", &fx.log);
    let out = d.join("rust.hsnav");
    let stats = d.join("stats.json");
    let (v, s, n) = (
        config_file("vehicle.toml"),
        config_file("site.toml"),
        config_file("nav.toml"),
    );
    let flag = |f: &'static str| Path::new(f);
    let o = run(
        REPLAY,
        &[
            flag("--vehicle"),
            &v,
            flag("--site"),
            &s,
            flag("--nav"),
            &n,
            flag("--stats"),
            &stats,
            &log,
            &out,
        ],
    );
    assert_eq!(o.status.code(), Some(0), "{}", text(&o.stderr));
    assert_eq!(std::fs::read(&out).unwrap(), fx.nav);
    let report: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(&stats).unwrap()).unwrap();
    assert_eq!(report["frames"], fx.frames.len());

    // A corrupt log: exit 1 and no output.
    let mut bad = fx.log.clone();
    bad[log_record(5) + 2 + HEADER_SIZE] ^= 0x01;
    let bad = write(&d, "bad.hssens", &bad);
    let bad_out = d.join("bad.hsnav");
    let o = run(
        REPLAY,
        &[
            flag("--vehicle"),
            &v,
            flag("--site"),
            &s,
            flag("--nav"),
            &n,
            &bad,
            &bad_out,
        ],
    );
    assert_eq!(o.status.code(), Some(1));
    assert!(text(&o.stderr).contains("record 5"), "{}", text(&o.stderr));
    assert!(!bad_out.exists());

    // A missing log or an invalid configuration: exit 2.
    let o = run(
        REPLAY,
        &[
            flag("--vehicle"),
            &v,
            flag("--site"),
            &s,
            flag("--nav"),
            &n,
            &d.join("none"),
            &bad_out,
        ],
    );
    assert_eq!(o.status.code(), Some(2));
    let empty = write(&d, "nav.toml", b"");
    let o = run(
        REPLAY,
        &[
            flag("--vehicle"),
            &v,
            flag("--site"),
            &s,
            flag("--nav"),
            &empty,
            &log,
            &bad_out,
        ],
    );
    assert_eq!(o.status.code(), Some(2));
    assert!(!bad_out.exists());
}

/// The committed logs of the section 10.1 rules (tools/nav/conformance_logs.py):
/// refused with exit code 1 and no output, or read up to the truncated tail.
#[test]
fn replay_cli_refuses_or_reads_the_conformance_logs() {
    let d = scratch("replay_cli_refuses_or_reads_the_conformance_logs");
    let dir = root().join("tools/nav/testdata/conformance");
    let (v, s, n) = (
        config_file("vehicle.toml"),
        config_file("site.toml"),
        config_file("nav.toml"),
    );
    let flag = |f: &'static str| Path::new(f);
    let mut checked = 0;
    for (expect, code) in [("refuse", 1), ("read", 0)] {
        let mut logs: Vec<PathBuf> = std::fs::read_dir(dir.join(expect))
            .unwrap()
            .map(|e| e.unwrap().path())
            .filter(|p| p.extension().is_some_and(|x| x == "hssens"))
            .collect();
        logs.sort();
        for log in logs {
            let out = d.join("out.hsnav");
            let _ = std::fs::remove_file(&out);
            let args = [
                flag("--vehicle"),
                &v,
                flag("--site"),
                &s,
                flag("--nav"),
                &n,
                flag("-q"),
                &log,
                &out,
            ];
            let o = run(REPLAY, &args);
            let what = log.display();
            assert_eq!(o.status.code(), Some(code), "{what}: {}", text(&o.stderr));
            assert_eq!(out.exists(), code == 0, "{what}");
            if code == 0 {
                let len = std::fs::metadata(&out).unwrap().len() as usize;
                // Eight frames, the last one cut short.
                assert_eq!(len, nav_record(7), "{what}");
            } else {
                assert!(
                    text(&o.stderr).contains("at byte 2379"),
                    "{what}: {}",
                    text(&o.stderr)
                );
            }
            checked += 1;
        }
    }
    assert_eq!(checked, 6);
}

// ---------------------------------------------------------------------------
// Management on (docs/nav.md section 12)
// ---------------------------------------------------------------------------

#[path = "../../../crates/hs-nav/tests/common/mm_vector.rs"]
mod mm_vector;

/// The sensor log of a management vector case: every unit's fields.
fn units_log(frames: &[hs_nav::UnitsFrame], header: &SensorLogHeader) -> Vec<u8> {
    let mut w = SensorLogWriter::new(Vec::new(), header).unwrap();
    let mut buf = vec![0u8; SensorFrame::PACKET_SIZE];
    for (i, f) in frames.iter().enumerate() {
        let meta = PacketMeta {
            seq_count: u16::try_from(i % 0x4000).unwrap(),
            tick: f.tick,
            met_us: f.met_us,
        };
        let packet = SensorFrame {
            imu_specific_force_mps2: f.imu_specific_force_mps2,
            imu_angular_rate_radps: f.imu_angular_rate_radps,
            imu_valid: f.imu_valid,
            imu_count: f.imu_count,
            gnss_position_m: f.gnss_position_m,
            gnss_velocity_mps: f.gnss_velocity_mps,
            gnss_valid: f.gnss_valid,
            gnss_fix_count: f.gnss_fix_count,
            gnss_time_met_us: f.gnss_time_met_us,
            altimeter_range_m: f.altimeter_range_m,
            altimeter_valid: f.altimeter_valid,
            altimeter_count: f.altimeter_count,
            altimeter_time_met_us: f.altimeter_time_met_us,
            ..SensorFrame::default()
        };
        let n = packet.encode_into(&meta, &mut buf).unwrap();
        w.write_packet(&buf[..n]).unwrap();
    }
    w.finish().unwrap()
}

#[test]
fn replay_cli_with_management_on_writes_the_vectors_records() {
    // The vector's main case: the repository's configuration with management on.
    let case = mm_vector::cases()
        .into_iter()
        .find(|c| c.name == "main")
        .expect("the main case");
    let d = scratch("replay_cli_with_management_on_writes_the_vectors_records");
    let nav_text = std::fs::read_to_string(config_file("nav.toml")).unwrap();
    assert_eq!(nav_text.matches("enabled = false").count(), 1);
    let nav = write(
        &d,
        "nav.toml",
        nav_text
            .replace("enabled = false", "enabled = true")
            .as_bytes(),
    );
    let (v, s) = (config_file("vehicle.toml"), config_file("site.toml"));
    let config = Config::load(&v, &s, &nav).expect("management on loads");
    assert!(config.mgmt.enabled);
    let log = write(
        &d,
        "sensors.hssens",
        &units_log(&case.frames, &log_header(&config)),
    );
    let (out, stats, management) = (
        d.join("rust.hsnav"),
        d.join("stats.json"),
        d.join("management.jsonl"),
    );
    let flag = |f: &'static str| Path::new(f);
    let o = run(
        REPLAY,
        &[
            flag("--vehicle"),
            &v,
            flag("--site"),
            &s,
            flag("--nav"),
            &nav,
            flag("--stats"),
            &stats,
            flag("--management"),
            &management,
            &log,
            &out,
        ],
    );
    assert!(o.status.success(), "{}", text(&o.stderr));
    // Every management record exactly the reference's.
    let lines = std::fs::read_to_string(&management).unwrap();
    let records: Vec<serde_json::Value> = lines
        .lines()
        .map(|l| serde_json::from_str(l).unwrap())
        .collect();
    assert_eq!(records.len(), case.management.len());
    for (k, (got, want)) in records.iter().zip(&case.management).enumerate() {
        assert!(
            mm_vector::same(got, want),
            "record {k}: {got} against {want}"
        );
    }
    // MgmtRecord.to_json's key order, and Python's separators.
    let first = lines.lines().next().unwrap();
    let keys = [
        "{\"set_status\": [",
        ", \"health\": [[",
        ", \"isolation\": [[",
        ", \"statistic\": [[",
        ", \"excluded\": [[",
        ", \"gnss_calibrated\": ",
        ", \"gnss_calibration_m\": [[",
        ", \"monitor_flags\": ",
        ", \"events\": [",
        ", \"fused\": {\"imu_specific_force_mps2\": [",
        ", \"imu_angular_rate_radps\": [",
        ", \"imu_valid\": ",
        ", \"gnss_position_m\": [",
        ", \"gnss_velocity_mps\": [",
        ", \"gnss_valid\": ",
        ", \"gnss_fix_count\": ",
        ", \"gnss_time_met_us\": ",
        ", \"altimeter_range_m\": ",
        ", \"altimeter_valid\": ",
        ", \"altimeter_count\": ",
        ", \"altimeter_time_met_us\": ",
    ];
    let mut at = 0;
    for k in keys {
        let found = first[at..]
            .find(k)
            .unwrap_or_else(|| panic!("{k} after byte {at}: {first}"));
        at += found + k.len();
    }
    assert!(first.ends_with("}}"), "{first}");
    // The events in the stats and on stderr.
    let report: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(&stats).unwrap()).unwrap();
    let events: Vec<(u64, String)> = report["management"]["events"]
        .as_array()
        .unwrap()
        .iter()
        .map(|e| {
            (
                e["frame"].as_u64().unwrap(),
                e["event"].as_str().unwrap().to_string(),
            )
        })
        .collect();
    let want: Vec<(u64, String)> = case
        .events
        .iter()
        .map(|(k, n, _)| (*k as u64, n.clone()))
        .collect();
    assert_eq!(events, want);
    assert!(text(&o.stderr).contains("management event at met 5120000 us: SENSOR_ISOLATED 111"));
    assert_eq!(
        report["management"]["final"],
        *case.management.last().unwrap()
    );
    // The filter records at the frames the vector keeps.
    let bytes = std::fs::read(&out).unwrap();
    let mut r = NavOutputReader::new(&bytes[..]).unwrap();
    let mut all = Vec::new();
    while let Some(record) = r.next_record().unwrap() {
        all.push(record);
    }
    assert_eq!(all.len(), case.frames.len());
    for (k, want) in &case.nav {
        assert!(all[*k] == *want, "filter record {k}");
    }
    // Management off: the same log, an empty management file, no management in the stats.
    let o = run(
        REPLAY,
        &[
            flag("--vehicle"),
            &v,
            flag("--site"),
            &s,
            flag("--nav"),
            &config_file("nav.toml"),
            flag("--stats"),
            &stats,
            flag("--management"),
            &management,
            flag("-q"),
            &log,
            &out,
        ],
    );
    assert!(o.status.success(), "{}", text(&o.stderr));
    assert_eq!(std::fs::read_to_string(&management).unwrap(), "");
    let report: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(&stats).unwrap()).unwrap();
    assert!(report["management"].is_null());
}

#[test]
fn floats_are_spelled_as_python_repr_spells_them() {
    // Each value's `repr` in CPython (shortest round-trip digits, fixed
    // notation for decimal exponents -4 < e <= 16).
    let cases = [
        (f64::from_bits(0x0000000000000000), "0.0"),
        (f64::from_bits(0x8000000000000000), "-0.0"),
        (f64::from_bits(0x3ff0000000000000), "1.0"),
        (f64::from_bits(0xbff8000000000000), "-1.5"),
        (f64::from_bits(0x3fb999999999999a), "0.1"),
        (f64::from_bits(0x3f1a36e2eb1c432d), "0.0001"),
        (f64::from_bits(0x3ee81237160956c1), "1.1478020213544369e-05"),
        (f64::from_bits(0x3f1a36e2eb1c432c), "9.999999999999999e-05"),
        (f64::from_bits(0x3ee4f8b588e368f1), "1e-05"),
        (f64::from_bits(0x40fe240c9fbe76c9), "123456.789"),
        (f64::from_bits(0x430c6bf526340000), "1000000000000000.0"),
        (f64::from_bits(0x4341c37937e08000), "1e+16"),
        (f64::from_bits(0x434aa535d3d0c000), "1.5e+16"),
        (f64::from_bits(0x4341c37937e07fff), "9999999999999998.0"),
        (f64::from_bits(0x01bac9a7b3b7302f), "2.5e-300"),
        (f64::from_bits(0x0000000000000001), "5e-324"),
        (
            f64::from_bits(0x7fefffffffffffff),
            "1.7976931348623157e+308",
        ),
        (f64::from_bits(0xc49b87506a3e7b0d), "-3.25e+22"),
        (f64::from_bits(0x3fd3333333333334), "0.30000000000000004"),
        (f64::from_bits(0x43118b54f22aeb03), "1234567890123456.8"),
        (f64::from_bits(0x4345ee2a2eb5a5c4), "1.2345678901234568e+16"),
        (f64::from_bits(0x4059000000000000), "100.0"),
        (f64::from_bits(0x3f50624dd2f1a9fc), "0.001"),
        (f64::NAN, "\"nan\""),
        (f64::INFINITY, "\"inf\""),
        (f64::NEG_INFINITY, "\"-inf\""),
    ];
    for (x, want) in cases {
        assert_eq!(hs_nav_replay::py_float(x), want, "{x:e}");
    }
}
