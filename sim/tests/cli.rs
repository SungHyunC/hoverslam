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
