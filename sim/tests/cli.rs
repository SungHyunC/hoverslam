//! The `hs-sim` binary: outputs and exit codes (docs/icd.md, section 6.6).

use std::path::PathBuf;
use std::process::Command;

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .to_path_buf()
}

fn out_dir(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("hs-sim-cli-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    d
}

fn hs_sim() -> Command {
    let mut c = Command::new(env!("CARGO_BIN_EXE_hs-sim"));
    c.current_dir(repo_root())
        .arg("--no-truth-udp")
        .arg("--quiet");
    c
}

#[test]
fn standalone_hover_writes_csv_and_summary() {
    let dir = out_dir("hover");
    let status = hs_sim()
        .args([
            "--scenario",
            "sim/scenarios/hover.toml",
            "--seed",
            "3",
            "--standalone",
        ])
        .arg("--out-dir")
        .arg(&dir)
        .status()
        .unwrap();
    assert_eq!(status.code(), Some(0));
    let summary: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(dir.join("summary.json")).unwrap()).unwrap();
    assert_eq!(summary["seed"], 3);
    assert_eq!(summary["mode"], "standalone-builtin");
    assert_eq!(summary["pacing"], "afap");
    assert_eq!(summary["end"]["kind"], "landed");
    assert_eq!(summary["pass"]["pass"], true);
    let csv = std::fs::read_to_string(dir.join("truth.csv")).unwrap();
    assert!(csv.starts_with("tick,met_s,"));
    let _ = std::fs::remove_dir_all(&dir);
}

/// Every bundled scenario passes the binary's checks against the site and
/// nav files (on-pad yaw, GNSS latency); the precision landing is scored
/// against TP-1.
#[test]
fn bundled_scenarios_run_and_precision_landing_is_scored() {
    for name in ["hover", "hover_dispersed", "precision_landing"] {
        let dir = out_dir(&format!("bundled-{name}"));
        let status = hs_sim()
            .args(["--seed", "2", "--standalone"])
            .arg("--scenario")
            .arg(format!("sim/scenarios/{name}.toml"))
            .arg("--out-dir")
            .arg(&dir)
            .status()
            .unwrap();
        assert_eq!(status.code(), Some(0), "{name}");
        let summary: serde_json::Value =
            serde_json::from_str(&std::fs::read_to_string(dir.join("summary.json")).unwrap())
                .unwrap();
        assert_eq!(summary["pass"]["pass"], true, "{name}");
        let landing = &summary["landing"];
        let (pad, scored) = if name == "precision_landing" {
            ("TP-1", true)
        } else {
            ("LP-1", false)
        };
        assert_eq!(landing["target_pad_name"], pad, "{name}");
        assert_eq!(landing["scored"], scored, "{name}");
        assert!(landing["miss_distance_m"].as_f64().unwrap() < 3.0, "{name}");
        let _ = std::fs::remove_dir_all(&dir);
    }
}

#[test]
fn missing_fsw_exits_with_handshake_timeout() {
    let dir = out_dir("nofsw");
    let status = hs_sim()
        .args([
            "--port-base",
            "53100",
            "--handshake-timeout-s",
            "0.3",
            "--pacing",
            "afap",
        ])
        .arg("--out-dir")
        .arg(&dir)
        .status()
        .unwrap();
    assert_eq!(status.code(), Some(3));
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn bad_scenario_is_a_usage_error() {
    let dir = out_dir("bad");
    let bad = dir.with_extension("toml");
    std::fs::write(&bad, "[scenario]\nname = \"x\"\nduration_s = -1.0\n").unwrap();
    let status = hs_sim()
        .arg("--scenario")
        .arg(&bad)
        .arg("--standalone")
        .status()
        .unwrap();
    assert_eq!(status.code(), Some(2));
    let status = hs_sim()
        .args(["--scenario", "does/not/exist.toml"])
        .status()
        .unwrap();
    assert_eq!(status.code(), Some(2));
    let _ = std::fs::remove_file(&bad);
}

#[test]
fn crash_exits_with_vehicle_lost() {
    let dir = out_dir("crash");
    let scenario = dir.with_extension("toml");
    std::fs::write(
        &scenario,
        "[scenario]\nname = \"drop\"\nduration_s = 5.0\n\
         [initial]\non_pad = false\nposition_m = [0.0, 0.0, 6.0]\n",
    )
    .unwrap();
    let status = hs_sim()
        .arg("--scenario")
        .arg(&scenario)
        .arg("--standalone")
        .arg("--out-dir")
        .arg(&dir)
        .status()
        .unwrap();
    assert_eq!(status.code(), Some(6));
    let summary = std::fs::read_to_string(dir.join("summary.json")).unwrap();
    assert!(summary.contains("hard_touchdown"), "{summary}");
    let _ = std::fs::remove_file(&scenario);
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn record_sensors_writes_every_frame_with_the_config_hashes() {
    use hs_msgs::{Message, SensorFrame};
    use hs_sensorlog::{config_hash, SensorLogReader};

    let dir = out_dir("record");
    let log_path = dir.join("run.hssens");
    std::fs::create_dir_all(&dir).unwrap();
    let status = hs_sim()
        .args([
            "--scenario",
            "sim/scenarios/hover.toml",
            "--seed",
            "5",
            "--standalone",
            "--duration-s",
            "2",
        ])
        .arg("--out-dir")
        .arg(&dir)
        .arg("--record-sensors")
        .arg(&log_path)
        .status()
        .unwrap();
    assert_eq!(status.code(), Some(0));

    let file = std::fs::File::open(&log_path).unwrap();
    let mut log = SensorLogReader::new(std::io::BufReader::new(file)).unwrap();
    let h = log.header();
    let root = repo_root();
    assert_eq!(h.protocol_version, hs_msgs::PROTOCOL_VERSION);
    assert_eq!(h.schema_hash, hs_msgs::SCHEMA_HASH);
    assert_eq!(
        h.vehicle_hash,
        config_hash(&std::fs::read(root.join("config/vehicle.toml")).unwrap())
    );
    assert_eq!(
        h.site_hash,
        config_hash(&std::fs::read(root.join("config/site.toml")).unwrap())
    );
    assert_eq!(
        h.scenario_hash,
        config_hash(&std::fs::read(root.join("sim/scenarios/hover.toml")).unwrap())
    );
    assert_eq!(
        (h.seed, h.physics_rate_hz, h.fsw_rate_divider),
        (5, 1000, 10)
    );

    let mut n = 0u64;
    let mut last_alt_count = 0;
    while let Some(bytes) = log.next_packet().unwrap() {
        let (f, meta) = SensorFrame::decode(&bytes).expect("a valid SensorFrame");
        assert_eq!(meta.tick, 10 * n);
        assert_eq!(meta.met_us, 10_000 * n);
        assert_eq!(meta.seq_count, n as u16);
        // 100 Hz altimeter: a new sample, taken at the frame tick, in every frame.
        assert_eq!(f.altimeter_count[0], last_alt_count + 1);
        assert_eq!(f.altimeter_time_met_us[0], meta.met_us);
        last_alt_count = f.altimeter_count[0];
        // 10 Hz GNSS from t = 0 with 50 ms latency: the first fix arrives at
        // 50 ms and every fix is 50 ms old when it arrives.
        if meta.met_us < 50_000 {
            assert!(!f.gnss_valid[0]);
            assert_eq!(f.gnss_time_met_us, [0; 3]);
        } else {
            assert_eq!(f.gnss_valid, [true; 3]);
            let age = meta.met_us - f.gnss_time_met_us[0];
            assert!((50_000..150_000).contains(&age), "fix age {age} us");
            assert_eq!(f.gnss_time_met_us[0] % 100_000, 0);
        }
        n += 1;
    }
    assert_eq!(n, 200, "frames at ticks 0..1990");
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn bad_site_file_is_a_usage_error() {
    let dir = out_dir("badsite");
    let bad = dir.with_extension("toml");
    let site = std::fs::read_to_string(repo_root().join("config/site.toml")).unwrap();
    std::fs::write(&bad, site.replace("id = 2", "id = 1")).unwrap();
    let status = hs_sim()
        .arg("--site")
        .arg(&bad)
        .arg("--standalone")
        .status()
        .unwrap();
    assert_eq!(status.code(), Some(2));
    let _ = std::fs::remove_file(&bad);
}

#[test]
fn port_base_beyond_the_icd_range_is_a_usage_error() {
    let dir = out_dir("portbase");
    for p in ["65356", "65500", "0"] {
        let status = hs_sim()
            .args(["--port-base", p, "--handshake-timeout-s", "0.2"])
            .arg("--out-dir")
            .arg(&dir)
            .status()
            .unwrap();
        assert_eq!(status.code(), Some(2), "--port-base {p}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// Ctrl-C (SIGINT) during the handshake stops at once with exit 0, not
/// after the handshake timeout with exit 3.
#[cfg(unix)]
#[test]
fn sigint_during_handshake_exits_promptly() {
    use std::time::{Duration, Instant};
    let dir = out_dir("sigint");
    let mut child = hs_sim()
        .args([
            "--port-base",
            "53200",
            "--handshake-timeout-s",
            "20",
            "--pacing",
            "afap",
        ])
        .arg("--out-dir")
        .arg(&dir)
        .spawn()
        .unwrap();
    std::thread::sleep(Duration::from_millis(500));
    let t0 = Instant::now();
    let kill = Command::new("kill")
        .args(["-INT", &child.id().to_string()])
        .status()
        .unwrap();
    assert!(kill.success());
    let status = child.wait().unwrap();
    assert_eq!(status.code(), Some(0));
    assert!(t0.elapsed() < Duration::from_secs(3), "{:?}", t0.elapsed());
    let _ = std::fs::remove_dir_all(&dir);
}

/// `--faults` appends a fault table to the scenario: the run records the
/// fault in summary.json; a table the scenario cannot take is refused.
#[test]
fn faults_option_appends_a_table() {
    let dir = out_dir("faults");
    let status = hs_sim()
        .args([
            "--scenario",
            "sim/scenarios/precision_landing.toml",
            "--faults",
            "sim/scenarios/faults/s08_receiver_no_fix.toml",
            "--seed",
            "2",
            "--standalone",
        ])
        .arg("--out-dir")
        .arg(&dir)
        .status()
        .unwrap();
    assert_eq!(status.code(), Some(0));
    let summary: serde_json::Value =
        serde_json::from_str(&std::fs::read_to_string(dir.join("summary.json")).unwrap()).unwrap();
    let f = &summary["faults"][0];
    assert_eq!(f["id"], "S8");
    assert_eq!(f["sensor"], "gnss");
    assert!(f["onset_met_s"].as_f64().unwrap() > 0.0, "{f}");

    let bad = dir.join("bad.toml");
    std::fs::write(
        &bad,
        "[[faults]]\nsensor = \"leg\"\nunit = 7\nkind = \"open\"\n",
    )
    .unwrap();
    let out = hs_sim()
        .args([
            "--scenario",
            "sim/scenarios/hover.toml",
            "--standalone",
            "--faults",
        ])
        .arg(&bad)
        .arg("--out-dir")
        .arg(dir.join("bad"))
        .output()
        .unwrap();
    assert_ne!(out.status.code(), Some(0));
    assert!(
        String::from_utf8_lossy(&out.stderr).contains("leg 7"),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let _ = std::fs::remove_dir_all(&dir);
}

/// `--render-export` is read-only: the same scenario and seed give a
/// byte-identical truth.csv and the same summary (but its wall-clock fields)
/// with and without it, and render.csv has one row per truth row.
#[test]
fn render_export_changes_nothing() {
    let summary_without_wall = |dir: &PathBuf| {
        let mut v: serde_json::Value =
            serde_json::from_str(&std::fs::read_to_string(dir.join("summary.json")).unwrap())
                .unwrap();
        let o = v.as_object_mut().unwrap();
        o.remove("wall_time_s");
        o.remove("speed_factor");
        v
    };
    let plain = out_dir("render-off");
    let with = out_dir("render-on");
    let export = with.join("render");
    for (dir, extra) in [(&plain, None), (&with, Some(&export))] {
        let mut c = hs_sim();
        c.args([
            "--scenario",
            "sim/scenarios/precision_crosswind.toml",
            "--seed",
            "1",
            "--standalone",
        ])
        .arg("--out-dir")
        .arg(dir);
        if let Some(e) = extra {
            c.arg("--render-export").arg(e);
        }
        assert_eq!(c.status().unwrap().code(), Some(0));
    }
    let truth_off = std::fs::read(plain.join("truth.csv")).unwrap();
    let truth_on = std::fs::read(with.join("truth.csv")).unwrap();
    assert!(
        truth_off == truth_on,
        "truth.csv differs with --render-export"
    );
    assert_eq!(summary_without_wall(&plain), summary_without_wall(&with));

    let render = std::fs::read_to_string(export.join("render.csv")).unwrap();
    let truth = String::from_utf8(truth_on).unwrap();
    assert_eq!(render.lines().count(), truth.lines().count());
    // Same ticks, row for row.
    for (r, t) in render.lines().zip(truth.lines()).skip(1) {
        assert_eq!(r.split(',').next(), t.split(',').next());
    }
    let geometry: serde_json::Value = serde_json::from_str(
        &std::fs::read_to_string(export.join("render_geometry.json")).unwrap(),
    )
    .unwrap();
    assert_eq!(geometry["leg_contact_body_m"].as_array().unwrap().len(), 4);
    assert_eq!(geometry["log_hz"], 100);
    let _ = std::fs::remove_dir_all(&plain);
    let _ = std::fs::remove_dir_all(&with);
}
