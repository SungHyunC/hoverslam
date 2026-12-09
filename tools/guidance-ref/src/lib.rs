//! Offline reference for the onboard powered-descent guidance (fsw/src/guidance).
//!
//! Solves the same discretized fuel-optimal problem as fsw (lossless convexification, zero-order
//! hold on N intervals, docs/fsw/guidance.md) with the Clarabel interior-point solver, but
//! formulated independently: the states are explicit variables tied by equality constraints,
//! and every constraint is hard (no elastic slacks). The time of flight is found by a dense
//! grid scan followed by a golden-section refinement, which also shows whether the cost is
//! unimodal in the time of flight (the onboard search assumes it).
//!
//! The fsw tests compare the onboard solutions with the file this tool writes.

use anyhow::{bail, Context, Result};
use clarabel::algebra::CscMatrix;
use clarabel::solver::{
    DefaultSettingsBuilder, DefaultSolver, IPSolver, SolverStatus, SupportedConeT,
};
use serde::{Deserialize, Serialize};
use std::path::Path;

/// Vehicle and mission limits (SI). Mirrors `PdgLimits` in fsw.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Limits {
    pub g0_mps2: f64,
    pub isp_s: f64,
    pub thrust_min_n: f64,
    pub thrust_max_n: f64,
    pub min_final_mass_kg: f64,
    pub max_tilt_rad: f64,
    pub glide_slope_rad: f64,
    /// Rate limit of the horizontal thrust acceleration, m/s^3.
    pub max_lateral_jerk_mps3: f64,
}

/// One planning problem: initial state and target (world ENU, CoM position).
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Case {
    pub name: String,
    pub description: String,
    pub position_m: [f64; 3],
    pub velocity_mps: [f64; 3],
    pub mass_kg: f64,
    pub target_position_m: [f64; 3],
    pub target_velocity_mps: [f64; 3],
    /// Thrust acceleration at the start (x and y used by the rate limit); zero if absent.
    #[serde(default)]
    pub thrust_accel_mps2: [f64; 3],
    /// "feasible" or "infeasible".
    pub expect: String,
}

/// `[problem]` of the cases file: what is not in vehicle.toml.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ProblemSpec {
    pub intervals: usize,
    pub fine_intervals: usize,
    pub max_tilt_deg: f64,
    pub glide_slope_deg: f64,
    pub max_lateral_jerk_mps3: f64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CasesFile {
    pub problem: ProblemSpec,
    pub case: Vec<Case>,
}

/// The vehicle.toml keys the problem needs (the file is validated strictly by sim and fsw).
#[derive(Debug, Clone, Copy)]
pub struct VehicleLimits {
    pub dry_kg: f64,
    pub reserve_kg: f64,
    pub max_thrust_n: f64,
    pub throttle_min: f64,
    pub throttle_max: f64,
    pub isp_s: f64,
    pub g0_mps2: f64,
}

/// The `[vehicle] schema_version` [`read_vehicle`] understands (hs-sim's and fsw's).
pub const VEHICLE_SCHEMA_VERSION: i64 = 4;

pub fn read_vehicle(path: &Path) -> Result<VehicleLimits> {
    let text =
        std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
    let v: toml::Value =
        toml::from_str(&text).with_context(|| format!("parsing {}", path.display()))?;
    // Only a few keys are read, but a file of another schema is refused, not guessed at.
    let schema = v
        .get("vehicle")
        .and_then(|t| t.get("schema_version"))
        .and_then(toml::Value::as_integer);
    if schema != Some(VEHICLE_SCHEMA_VERSION) {
        bail!(
            "{}: unsupported vehicle schema_version {} (this build reads {VEHICLE_SCHEMA_VERSION})",
            path.display(),
            schema.map_or_else(|| "(missing)".to_owned(), |s| s.to_string())
        );
    }
    let get = |table: &str, key: &str| -> Result<f64> {
        v.get(table)
            .and_then(|t| t.get(key))
            .and_then(toml::Value::as_float)
            .with_context(|| format!("{}: missing float {table}.{key}", path.display()))
    };
    Ok(VehicleLimits {
        dry_kg: get("mass", "dry_kg")?,
        reserve_kg: get("mass", "propellant_reserve_kg")?,
        max_thrust_n: get("engine", "max_thrust_n")?,
        throttle_min: get("engine", "throttle_min")?,
        throttle_max: get("engine", "throttle_max")?,
        isp_s: get("engine", "isp_s")?,
        g0_mps2: get("environment", "g0_mps2")?,
    })
}

pub fn read_cases(path: &Path) -> Result<CasesFile> {
    let text =
        std::fs::read_to_string(path).with_context(|| format!("reading {}", path.display()))?;
    let cases: CasesFile =
        toml::from_str(&text).with_context(|| format!("parsing {}", path.display()))?;
    for c in &cases.case {
        if c.expect != "feasible" && c.expect != "infeasible" {
            bail!(
                "case {}: expect must be \"feasible\" or \"infeasible\"",
                c.name
            );
        }
    }
    Ok(cases)
}

pub fn limits(vehicle: &VehicleLimits, spec: &ProblemSpec) -> Limits {
    Limits {
        g0_mps2: vehicle.g0_mps2,
        isp_s: vehicle.isp_s,
        thrust_min_n: vehicle.throttle_min * vehicle.max_thrust_n,
        thrust_max_n: vehicle.throttle_max * vehicle.max_thrust_n,
        min_final_mass_kg: vehicle.dry_kg + vehicle.reserve_kg,
        max_tilt_rad: spec.max_tilt_deg.to_radians(),
        glide_slope_rad: spec.glide_slope_deg.to_radians(),
        max_lateral_jerk_mps3: spec.max_lateral_jerk_mps3,
    }
}

/// A solved trajectory: nodes 0..=N and intervals 0..N.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct Trajectory {
    pub tf_s: f64,
    /// Objective: integral of the thrust acceleration bound sigma, m/s.
    pub cost_mps: f64,
    pub propellant_kg: f64,
    pub position_m: Vec<[f64; 3]>,
    pub velocity_mps: Vec<[f64; 3]>,
    pub mass_kg: Vec<f64>,
    pub thrust_accel_mps2: Vec<[f64; 3]>,
}

/// Sparse row builder in Clarabel's form A x + s = b, s in K (cones in push order).
struct Rows {
    i: Vec<usize>,
    j: Vec<usize>,
    v: Vec<f64>,
    b: Vec<f64>,
    cones: Vec<SupportedConeT<f64>>,
}

impl Rows {
    fn new() -> Self {
        Rows {
            i: vec![],
            j: vec![],
            v: vec![],
            b: vec![],
            cones: vec![],
        }
    }
    /// Appends one row `sum(coef * x) + s = rhs` and returns its index.
    fn row(&mut self, terms: &[(usize, f64)], rhs: f64) -> usize {
        let r = self.b.len();
        for &(col, val) in terms {
            if val != 0.0 {
                self.i.push(r);
                self.j.push(col);
                self.v.push(val);
            }
        }
        self.b.push(rhs);
        r
    }
    fn cone(&mut self, c: SupportedConeT<f64>) {
        // Merge consecutive equal-kind orthant/zero cones for compactness.
        match (self.cones.last_mut(), &c) {
            (Some(SupportedConeT::ZeroConeT(n)), SupportedConeT::ZeroConeT(k))
            | (Some(SupportedConeT::NonnegativeConeT(n)), SupportedConeT::NonnegativeConeT(k)) => {
                *n += *k
            }
            _ => self.cones.push(c),
        }
    }
}

/// Solves the problem for one time of flight; None if Clarabel does not report it solved.
// Index loops over the axes read like the matrix rows they build.
#[allow(clippy::needless_range_loop)]
pub fn solve_fixed_tf(
    lim: &Limits,
    case: &Case,
    intervals: usize,
    tf_s: f64,
) -> Option<Trajectory> {
    let n_int = intervals;
    let alpha = 1.0 / (lim.isp_s * lim.g0_mps2);
    let (rho1, rho2) = (lim.thrust_min_n, lim.thrust_max_n);
    let m0 = case.mass_kg;
    if tf_s.is_nan() || tf_s <= 0.0 || m0 - alpha * rho2 * tf_s < 1.0 {
        return None;
    }
    let dt = tf_s / n_int as f64;
    let g = [0.0, 0.0, -lim.g0_mps2];
    // Variables: per node k (0..=N) r(3) v(3) z(1); per interval u(3) sigma(1).
    let r = |k: usize, a: usize| 7 * k + a;
    let v = |k: usize, a: usize| 7 * k + 3 + a;
    let z = |k: usize| 7 * k + 6;
    let base = 7 * (n_int + 1);
    let u = |k: usize, a: usize| base + 4 * k + a;
    let sig = |k: usize| base + 4 * k + 3;
    let nvar = base + 4 * n_int;
    let z0 = |k: usize| (m0 - alpha * rho2 * k as f64 * dt).ln();

    let mut rows = Rows::new();
    // --- equalities ---
    let mut eq = 0;
    for a in 0..3 {
        rows.row(&[(r(0, a), 1.0)], case.position_m[a]);
        rows.row(&[(v(0, a), 1.0)], case.velocity_mps[a]);
        eq += 2;
    }
    rows.row(&[(z(0), 1.0)], m0.ln());
    eq += 1;
    for k in 0..n_int {
        for a in 0..3 {
            rows.row(
                &[
                    (r(k + 1, a), 1.0),
                    (r(k, a), -1.0),
                    (v(k, a), -dt),
                    (u(k, a), -0.5 * dt * dt),
                ],
                0.5 * g[a] * dt * dt,
            );
            rows.row(
                &[(v(k + 1, a), 1.0), (v(k, a), -1.0), (u(k, a), -dt)],
                g[a] * dt,
            );
            eq += 2;
        }
        rows.row(&[(z(k + 1), 1.0), (z(k), -1.0), (sig(k), alpha * dt)], 0.0);
        eq += 1;
    }
    for a in 0..3 {
        rows.row(&[(r(n_int, a), 1.0)], case.target_position_m[a]);
        rows.row(&[(v(n_int, a), 1.0)], case.target_velocity_mps[a]);
        eq += 2;
    }
    // Upright at the end: the last interval's thrust is vertical.
    rows.row(&[(u(n_int - 1, 0), 1.0)], 0.0);
    rows.row(&[(u(n_int - 1, 1), 1.0)], 0.0);
    eq += 2;
    rows.cone(SupportedConeT::ZeroConeT(eq));

    // --- inequalities a x <= b ---
    let mut ineq = 0;
    for k in 0..n_int {
        // sigma_k <= mu2 (1 - (z_k - z0_k))
        let mu2 = rho2 * (-z0(k)).exp();
        rows.row(&[(sig(k), 1.0), (z(k), mu2)], mu2 * (1.0 + z0(k)));
        // cos(theta) sigma_k <= u_z
        rows.row(&[(sig(k), lim.max_tilt_rad.cos()), (u(k, 2), -1.0)], 0.0);
        ineq += 2;
    }
    rows.row(&[(z(n_int), -1.0)], -lim.min_final_mass_kg.ln());
    ineq += 1;
    rows.cone(SupportedConeT::NonnegativeConeT(ineq));

    // --- second-order cones: s = b - A x = (t, y) ---
    for k in 0..n_int {
        rows.row(&[(sig(k), -1.0)], 0.0);
        for a in 0..3 {
            rows.row(&[(u(k, a), -1.0)], 0.0);
        }
        rows.cone(SupportedConeT::SecondOrderConeT(4));
    }
    for k in 0..n_int {
        // sigma >= mu1 (1 - d + d^2/2), d = z_{k+1} - z0_{k+1}, as ((q+1)/2, d, (q-1)/2)
        // with q = 2 (sigma - mu1 (1 - d)) / mu1.
        let zk = z0(k + 1);
        let mu1 = rho1 * (-zk).exp();
        rows.row(&[(sig(k), -1.0 / mu1), (z(k + 1), -1.0)], -0.5 - zk);
        rows.row(&[(z(k + 1), -1.0)], -zk);
        rows.row(&[(sig(k), -1.0 / mu1), (z(k + 1), -1.0)], -1.5 - zk);
        rows.cone(SupportedConeT::SecondOrderConeT(3));
    }
    let tan_gs = lim.glide_slope_rad.tan();
    for k in 1..n_int {
        rows.row(&[(r(k, 2), -1.0)], -case.target_position_m[2]);
        rows.row(&[(r(k, 0), -tan_gs)], -tan_gs * case.target_position_m[0]);
        rows.row(&[(r(k, 1), -tan_gs)], -tan_gs * case.target_position_m[1]);
        rows.cone(SupportedConeT::SecondOrderConeT(3));
    }
    for k in 0..n_int {
        // ||u_xy,k - u_xy,k-1|| <= j dt, with u_xy,-1 the initial thrust acceleration.
        rows.row(&[], lim.max_lateral_jerk_mps3 * dt);
        for a in 0..2 {
            if k == 0 {
                rows.row(&[(u(0, a), -1.0)], -case.thrust_accel_mps2[a]);
            } else {
                rows.row(&[(u(k, a), -1.0), (u(k - 1, a), 1.0)], 0.0);
            }
        }
        rows.cone(SupportedConeT::SecondOrderConeT(3));
    }

    let m = rows.b.len();
    let a_mat = CscMatrix::new_from_triplets(m, nvar, rows.i, rows.j, rows.v);
    let p_mat = CscMatrix::<f64>::zeros((nvar, nvar));
    let mut q = vec![0.0; nvar];
    for k in 0..n_int {
        q[sig(k)] = dt;
    }
    let settings = DefaultSettingsBuilder::default()
        .verbose(false)
        .max_iter(200)
        .build()
        .ok()?;
    let mut solver = DefaultSolver::new(&p_mat, &q, &a_mat, &rows.b, &rows.cones, settings).ok()?;
    solver.solve();
    if solver.solution.status != SolverStatus::Solved {
        return None;
    }
    let x = &solver.solution.x;
    // Propagate the controls with the exact discrete dynamics (as fsw extracts its solution).
    let mut traj = Trajectory {
        tf_s,
        cost_mps: solver.solution.obj_val,
        propellant_kg: 0.0,
        position_m: vec![case.position_m],
        velocity_mps: vec![case.velocity_mps],
        mass_kg: vec![m0],
        thrust_accel_mps2: vec![],
    };
    for k in 0..n_int {
        let uk = [x[u(k, 0)], x[u(k, 1)], x[u(k, 2)]];
        let (rk, vk, mk) = (traj.position_m[k], traj.velocity_mps[k], traj.mass_kg[k]);
        let mut rn = [0.0; 3];
        let mut vn = [0.0; 3];
        for a in 0..3 {
            let acc = uk[a] + g[a];
            rn[a] = rk[a] + vk[a] * dt + 0.5 * acc * dt * dt;
            vn[a] = vk[a] + acc * dt;
        }
        let un = (uk[0] * uk[0] + uk[1] * uk[1] + uk[2] * uk[2]).sqrt();
        traj.position_m.push(rn);
        traj.velocity_mps.push(vn);
        traj.mass_kg.push(mk * (-alpha * un * dt).exp());
        traj.thrust_accel_mps2.push(uk);
    }
    traj.propellant_kg = m0 - traj.mass_kg[n_int];
    Some(traj)
}

/// Optimal time of flight: grid scan, then golden-section refinement around the best point.
#[derive(Debug, Clone)]
pub struct Search {
    pub best: Option<Trajectory>,
    /// (tf, cost) for every grid point that solved.
    pub curve: Vec<(f64, f64)>,
    /// Number of local minima of the cost along the grid (1 = unimodal).
    pub local_minima: usize,
}

pub fn search_tf(
    lim: &Limits,
    case: &Case,
    intervals: usize,
    tf_lo: f64,
    tf_hi: f64,
    step: f64,
) -> Search {
    let alpha = 1.0 / (lim.isp_s * lim.g0_mps2);
    let hi = tf_hi.min(0.98 * (case.mass_kg - 1.0) / (alpha * lim.thrust_max_n));
    let mut curve = vec![];
    let mut best: Option<Trajectory> = None;
    let count = ((hi - tf_lo) / step).floor().max(0.0) as usize;
    for i in 0..=count {
        let tf = tf_lo + i as f64 * step;
        if let Some(t) = solve_fixed_tf(lim, case, intervals, tf) {
            curve.push((tf, t.cost_mps));
            if best.as_ref().is_none_or(|b| t.cost_mps < b.cost_mps) {
                best = Some(t);
            }
        }
    }
    let local_minima = (0..curve.len())
        .filter(|&i| {
            let c = curve[i].1;
            let left = i == 0 || curve[i - 1].1 > c;
            let right = i + 1 == curve.len() || curve[i + 1].1 > c;
            left && right
        })
        .count();
    if let Some(b) = best.clone() {
        // Golden-section refinement on [tf* - step, tf* + step].
        let phi = 0.5 * (5f64.sqrt() - 1.0);
        let f = |t: f64| solve_fixed_tf(lim, case, intervals, t);
        let cost = |o: &Option<Trajectory>| o.as_ref().map_or(f64::INFINITY, |t| t.cost_mps);
        let (mut a, mut bb) = ((b.tf_s - step).max(1e-3), b.tf_s + step);
        let mut c = bb - phi * (bb - a);
        let mut d = a + phi * (bb - a);
        let mut fc = f(c);
        let mut fd = f(d);
        for _ in 0..40 {
            if cost(&fc) <= cost(&fd) {
                bb = d;
                d = c;
                fd = fc;
                c = bb - phi * (bb - a);
                fc = f(c);
            } else {
                a = c;
                c = d;
                fc = fd;
                d = a + phi * (bb - a);
                fd = f(d);
            }
        }
        for cand in [fc, fd].into_iter().flatten() {
            if cand.cost_mps < best.as_ref().map_or(f64::INFINITY, |t| t.cost_mps) {
                best = Some(cand);
            }
        }
    }
    Search {
        best,
        curve,
        local_minima,
    }
}

/// One case of the reference file.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CaseResult {
    pub name: String,
    pub feasible: bool,
    /// Present if feasible: the N-interval optimum (what fsw must match).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub optimum: Option<Trajectory>,
    /// Fine discretization optimum (continuous-time estimate): tf and propellant.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub fine_tf_s: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub fine_propellant_kg: Option<f64>,
    /// Local minima of the cost on the time-of-flight grid (1: unimodal).
    pub local_minima: usize,
    /// Propellant versus time of flight on the grid (feasible points only).
    pub curve_tf_s: Vec<f64>,
    pub curve_propellant_kg: Vec<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ReferenceFile {
    pub intervals: usize,
    pub fine_intervals: usize,
    pub limits: Limits,
    pub case: Vec<CaseResult>,
}

/// Grid of the time-of-flight scan.
pub const TF_MIN_S: f64 = 1.0;
pub const TF_MAX_S: f64 = 60.0;
pub const TF_STEP_S: f64 = 0.1;
/// Spacing of the stored propellant-versus-time-of-flight curve.
pub const CURVE_STEP_S: f64 = 0.5;

/// Rounds to a multiple of 1/scale (keeps the generated file small and readable).
pub fn round_to(x: f64, scale: f64) -> f64 {
    (x * scale).round() / scale
}

/// Trajectory rounded for the file: 1e-9 relative is far below every test tolerance.
fn rounded(mut t: Trajectory) -> Trajectory {
    let r3 = |v: &mut Vec<[f64; 3]>| {
        for p in v.iter_mut() {
            for c in p.iter_mut() {
                *c = round_to(*c, 1e6);
            }
        }
    };
    t.tf_s = round_to(t.tf_s, 1e9);
    t.cost_mps = round_to(t.cost_mps, 1e9);
    t.propellant_kg = round_to(t.propellant_kg, 1e9);
    r3(&mut t.position_m);
    r3(&mut t.velocity_mps);
    r3(&mut t.thrust_accel_mps2);
    for m in t.mass_kg.iter_mut() {
        *m = round_to(*m, 1e6);
    }
    t
}

pub fn solve_case(
    lim: &Limits,
    case: &Case,
    intervals: usize,
    fine_intervals: usize,
) -> CaseResult {
    let s = search_tf(lim, case, intervals, TF_MIN_S, TF_MAX_S, TF_STEP_S);
    let alpha = 1.0 / (lim.isp_s * lim.g0_mps2);
    let to_kg = |cost: f64| case.mass_kg * (1.0 - (-alpha * cost).exp());
    // The curve is kept at 0.5 s spacing (every fifth grid point) for the docs.
    let every = (CURVE_STEP_S / TF_STEP_S).round() as usize;
    let curve: Vec<(f64, f64)> = s
        .curve
        .iter()
        .filter(|p| ((p.0 - TF_MIN_S) / TF_STEP_S).round() as usize % every == 0)
        .copied()
        .collect();
    let mut result = CaseResult {
        name: case.name.clone(),
        feasible: s.best.is_some(),
        optimum: s.best.clone().map(rounded),
        fine_tf_s: None,
        fine_propellant_kg: None,
        local_minima: s.local_minima,
        curve_tf_s: curve.iter().map(|p| round_to(p.0, 1e3)).collect(),
        curve_propellant_kg: curve.iter().map(|p| round_to(to_kg(p.1), 1e3)).collect(),
    };
    if let Some(b) = &s.best {
        let fine = search_tf(lim, case, fine_intervals, 0.8 * b.tf_s, 1.3 * b.tf_s, 0.05);
        if let Some(f) = fine.best {
            result.fine_tf_s = Some(round_to(f.tf_s, 1e6));
            result.fine_propellant_kg = Some(round_to(f.propellant_kg, 1e6));
        }
    }
    result
}
