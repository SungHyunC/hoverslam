//! The committed reference file must match what this tool computes from the committed cases
//! and vehicle parameters (catches a cases or formulation change without a regeneration).

use guidance_ref::{limits, read_cases, read_vehicle, solve_fixed_tf, ReferenceFile};
use std::path::PathBuf;

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..")
}

#[test]
fn another_vehicle_schema_is_refused() {
    let text = std::fs::read_to_string(repo_root().join("config/vehicle.toml")).expect("vehicle");
    let old = text.replace("schema_version = 4", "schema_version = 2");
    assert_ne!(old, text);
    let path =
        std::env::temp_dir().join(format!("guidance-ref-schema-{}.toml", std::process::id()));
    std::fs::write(&path, old).expect("writing");
    let err = read_vehicle(&path).unwrap_err().to_string();
    std::fs::remove_file(&path).ok();
    assert!(
        err.contains("unsupported vehicle schema_version 2"),
        "{err}"
    );
}

fn committed() -> ReferenceFile {
    let path = repo_root().join("fsw/tests/data/guidance_reference.toml");
    let text = std::fs::read_to_string(&path).expect("reading the committed reference");
    toml::from_str(&text).expect("parsing the committed reference")
}

#[test]
fn committed_reference_matches_the_cases_and_the_vehicle() {
    let root = repo_root();
    let vehicle = read_vehicle(&root.join("config/vehicle.toml")).expect("vehicle");
    let cases = read_cases(&root.join("fsw/tests/data/guidance_cases.toml")).expect("cases");
    let reference = committed();
    let lim = limits(&vehicle, &cases.problem);

    assert_eq!(reference.intervals, cases.problem.intervals);
    assert_eq!(reference.fine_intervals, cases.problem.fine_intervals);
    let close = |a: f64, b: f64| (a - b).abs() <= 1e-9 * a.abs().max(1.0);
    assert!(close(reference.limits.thrust_min_n, lim.thrust_min_n));
    assert!(close(reference.limits.thrust_max_n, lim.thrust_max_n));
    assert!(close(
        reference.limits.min_final_mass_kg,
        lim.min_final_mass_kg
    ));
    assert!(close(reference.limits.max_tilt_rad, lim.max_tilt_rad));
    assert!(close(reference.limits.glide_slope_rad, lim.glide_slope_rad));
    assert!(close(
        reference.limits.max_lateral_jerk_mps3,
        lim.max_lateral_jerk_mps3
    ));

    let names: Vec<_> = cases.case.iter().map(|c| c.name.as_str()).collect();
    let ref_names: Vec<_> = reference.case.iter().map(|c| c.name.as_str()).collect();
    assert_eq!(names, ref_names);
    for (case, r) in cases.case.iter().zip(&reference.case) {
        assert_eq!(case.expect == "feasible", r.feasible, "case {}", case.name);
    }
}

#[test]
fn committed_optimum_is_reproduced_at_its_time_of_flight() {
    let root = repo_root();
    let vehicle = read_vehicle(&root.join("config/vehicle.toml")).expect("vehicle");
    let cases = read_cases(&root.join("fsw/tests/data/guidance_cases.toml")).expect("cases");
    let reference = committed();
    let lim = limits(&vehicle, &cases.problem);
    for name in ["short_hop", "divert_50m_from_hover"] {
        let case = cases.case.iter().find(|c| c.name == name).expect("case");
        let r = reference
            .case
            .iter()
            .find(|c| c.name == name)
            .expect("reference case");
        let opt = r.optimum.as_ref().expect("feasible case has an optimum");
        let solved = solve_fixed_tf(&lim, case, cases.problem.intervals, opt.tf_s).expect("solves");
        // The committed values are rounded to 1e-6 kg.
        assert!(
            (solved.propellant_kg - opt.propellant_kg).abs() < 1e-4,
            "{name}: {} vs {}",
            solved.propellant_kg,
            opt.propellant_kg
        );
    }
}
