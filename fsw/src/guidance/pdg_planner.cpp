#include "hoverslam/guidance/pdg_planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "hoverslam/guidance/pdg.hpp"
#include "hoverslam/guidance/socp.hpp"
#include "hoverslam/linalg.hpp"

namespace hoverslam::guidance {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
/// Golden ratio conjugate, (sqrt(5) - 1) / 2.
constexpr double kPhi = 0.6180339887498949;
/// A solve that hit the iteration limit or a numerical error is still used if it is this
/// close to optimal. The dual residual only measures optimality (every plan's constraints are
/// checked on the trajectory itself, classify()), and next to the optimum it can stall just
/// above 1e-6 while the primal residual and the gap are at 1e-11 and below.
constexpr double kAcceptResidual = 1e-6;
constexpr double kAcceptDualResidual = 1e-5;
constexpr double kAcceptRelGap = 1e-4;
// A step the solver keeps (it grew no residual more than kBlowUp-fold, from at least
// feas_tol) must not by itself take a converging solve past the dual acceptance.
static_assert(PdgSolver::kBlowUp * SocpSettings{}.feas_tol < kAcceptDualResidual,
              "a kept step could push the dual residual past the acceptance");
/// Time-of-flight bracket around the minimum-time estimate t_est:
/// [kBracketLow t_est, kBracketHigh t_est + kBracketHighOffsetS].
constexpr double kBracketLow = 0.7;
constexpr double kBracketHigh = 1.5;
constexpr double kBracketHighOffsetS = 2.0;
/// Floor on the vertical accelerations of the estimate (a nearly hovering minimum thrust
/// would otherwise push the bracket to the time-of-flight cap).
constexpr double kMinBracketAccel = 1.0;

/// Minimum time to bring a double integrator from position p and velocity v to rest at the
/// origin with |a| <= a_max (bang-bang with one switch).
double min_time_double_integrator(double p, double v, double a_max) noexcept {
  // Above the switching curve p = -v|v| / (2 a) decelerate first (a = -a_max), else accelerate.
  const double s = p + (v * std::abs(v) / (2.0 * a_max));
  if (s > 0.0) {
    return (v + (2.0 * std::sqrt((0.5 * v * v) + (a_max * p)))) / a_max;
  }
  return (-v + (2.0 * std::sqrt(std::max((0.5 * v * v) - (a_max * p), 0.0)))) / a_max;
}

}  // namespace

PdgPlanner::PdgPlanner(const PdgLimits& limits, const PdgWeights& weights,
                       const PdgSearchSettings& settings) noexcept
    : limits_(limits), weights_(weights), settings_(settings) {
  settings_.golden_evaluations = std::max(settings_.golden_evaluations, 2);
  settings_.max_iterations_per_solve = std::max(settings_.max_iterations_per_solve, 1);
  socp_.max_iterations = settings_.max_iterations_per_solve;
}

std::array<double, 2> PdgPlanner::bracket(const PdgInput& input) const noexcept {
  const double g0 = limits_.g0_mps2;
  const double m0 = std::max(input.mass_kg, 1.0);
  const Vec3 d = input.position_m - input.target_position_m;
  const Vec3 dv = input.velocity_mps - input.target_velocity_mps;
  // Minimum-time estimate: each channel as a double integrator with a symmetric
  // acceleration bound. Horizontal: the lateral acceleration of a hover at the tilt limit,
  // along and across the line to the target. Vertical: the smaller of the net climb and
  // sink accelerations the thrust bounds allow. The fuel optimum of a hovering vehicle is
  // close to its minimum time (every second aloft costs about g of delta-v), so the bracket
  // is placed around this estimate.
  const double a_h = std::max(g0 * std::tan(limits_.max_tilt_rad), 0.1);
  const double a_up = std::max((limits_.thrust_max_n / m0) - g0, kMinBracketAccel);
  const double a_dn = std::max(g0 - (limits_.thrust_min_n / m0), kMinBracketAccel);
  const double dh = hypot2(d.x, d.y);
  const Vec3 along = dh > 1e-6 ? Vec3{d.x / dh, d.y / dh, 0.0} : Vec3{1.0, 0.0, 0.0};
  const Vec3 across{-along.y, along.x, 0.0};
  const double t_along = min_time_double_integrator(dh, dot(dv, along), a_h);
  const double t_across = min_time_double_integrator(0.0, dot(dv, across), a_h);
  const double t_v = min_time_double_integrator(d.z, dv.z, std::min(a_up, a_dn));
  const double t_est = std::max({t_along, t_across, t_v, 1.0});
  // Burning the whole mass at full thrust bounds the time of flight from above.
  const double alpha = 1.0 / (limits_.isp_s * g0);
  const double tf_mass = 0.98 * (m0 - 1.0) / (alpha * limits_.thrust_max_n);
  const double hi_cap = std::min(settings_.tf_max_s, tf_mass);
  const double lo = std::min(std::max(settings_.tf_min_s, kBracketLow * t_est), hi_cap);
  const double hi =
      std::min(std::max((kBracketHigh * t_est) + kBracketHighOffsetS, lo + 1.0), hi_cap);
  return {lo, std::max(hi, lo)};
}

void PdgPlanner::start_request(const PdgInput& input, double t0_s, bool tf_ok) noexcept {
  input_ = input;
  t0_s_ = t0_s;
  input_ok_ = valid_pdg_input(limits_, input) && std::isfinite(t0_s) && tf_ok;
  evals_ = 0;
  golden_evals_ = 0;
  iterations_ = 0;
  units_ = 0;
  best_cost_ = kInf;
  best_tf_ = 0.0;
  fallback_cost_ = kInf;
  search_min_cost_ = kInf;
  search_min_tf_ = 0.0;
  stage_ = Stage::kGolden;
  anchor_tf_ = 0.0;
  window_ = false;
  probes_ = 0;
  probe_index_ = 0;
  below_cone_ = false;
  hi_cap_ = settings_.tf_max_s;
  phase_ = Phase::kStartSolve;
  if (!input_ok_) {
    phase_ = Phase::kFinish;  // nothing to solve
    return;
  }
  // A first plan (cone from the first node) must start inside the cone: climbing into it
  // takes a long, high and expensive trajectory, so it is refused as a matter of policy.
  below_cone_ = input.glide_slope_from_s <= 0.0 &&
                glide_slope_deficit_m(limits_, input.position_m, input.target_position_m) >
                    settings_.glide_slope_tol_m;
  if (below_cone_ || input.mass_kg <= limits_.min_final_mass_kg) {
    // Below the cone, or already at the floor: nothing to solve (complete() reports both).
    phase_ = Phase::kFinish;
    return;
  }
  const double alpha = 1.0 / (limits_.isp_s * limits_.g0_mps2);
  hi_cap_ =
      std::min(settings_.tf_max_s, 0.98 * (input.mass_kg - 1.0) / (alpha * limits_.thrust_max_n));
}

void PdgPlanner::request(const PdgInput& input, double t0_s, double fixed_tf_s) noexcept {
  if (fixed_tf_s > 0.0 || !std::isfinite(fixed_tf_s)) {
    request_window(input, t0_s, fixed_tf_s, fixed_tf_s, 1);
    return;
  }
  start_request(input, t0_s, true);
  const std::array<double, 2> br = bracket(input);
  a_ = element(br, 0);
  b_ = element(br, 1);
  max_evals_ = settings_.golden_evaluations;
  probes_ = std::max(settings_.upward_probes, 0);
  fixed_ = false;
  c_ = b_ - (kPhi * (b_ - a_));
  d_ = a_ + (kPhi * (b_ - a_));
  tf_eval_ = c_;
  eval_is_c_ = true;
}

void PdgPlanner::request_window(const PdgInput& input, double t0_s, double tf_lo_s, double tf_hi_s,
                                int evaluations, double anchor_tf_s) noexcept {
  const bool tf_ok = std::isfinite(tf_lo_s) && std::isfinite(tf_hi_s) && tf_lo_s > 0.0 &&
                     tf_hi_s >= tf_lo_s && std::isfinite(anchor_tf_s) && anchor_tf_s >= 0.0;
  start_request(input, t0_s, tf_ok);
  window_ = true;
  const int total = std::clamp(evaluations, 1, settings_.golden_evaluations);
  const bool anchored = anchor_tf_s > 0.0 && total >= 2;
  max_evals_ = anchored ? total - 1 : total;
  fixed_ = max_evals_ == 1 || !(tf_hi_s > tf_lo_s);
  a_ = tf_lo_s;
  b_ = tf_hi_s;
  c_ = b_ - (kPhi * (b_ - a_));
  d_ = a_ + (kPhi * (b_ - a_));
  tf_eval_ = fixed_ ? tf_lo_s : c_;
  eval_is_c_ = true;
  if (anchored) {
    stage_ = Stage::kAnchor;
    anchor_tf_ = anchor_tf_s;
    tf_eval_ = anchor_tf_s;
  }
}

bool PdgPlanner::step(int max_units) noexcept {
  last_units_ = 0;
  last_start_units_ = 0;
  while (phase_ != Phase::kIdle) {
    if (phase_ == Phase::kFinish) {
      complete();
      return true;
    }
    if (last_units_ >= max_units) {
      return false;
    }
    ++last_units_;
    ++units_;
    if (phase_ == Phase::kStartSolve) {
      ++last_start_units_;
      begin_solve(tf_eval_);
    } else {
      const bool worked = solver_.status() == SocpStatus::kRunning;
      solver_.iterate();
      if (worked) {
        ++iterations_;
      }
      if (solver_.status() != SocpStatus::kRunning) {
        finish_solve();
      }
    }
    if (phase_ == Phase::kFinish) {
      complete();
      return true;
    }
  }
  return false;
}

void PdgPlanner::begin_solve(double tf_s) noexcept {
  if (!build_pdg_problem(limits_, weights_, input_, tf_s, solver_) ||
      solver_.start(socp_) != SocpStatus::kRunning) {
    finish_solve();
    return;
  }
  phase_ = Phase::kIterating;
}

std::uint8_t PdgPlanner::classify(const PdgTrajectory& t, PdgViolations& v) const noexcept {
  bool finite = std::isfinite(t.tf_s) && std::isfinite(t.propellant_kg);
  for (std::size_t k = 0; k <= kPdgIntervals; ++k) {
    finite = finite && is_finite(element(t.position_m, k)) &&
             is_finite(element(t.velocity_mps, k)) && std::isfinite(element(t.mass_kg, k));
  }
  for (const Vec3& u : t.thrust_accel_mps2) {
    finite = finite && is_finite(u);
  }
  if (!finite) {
    v = PdgViolations{};
    return kPdgSolverFailure;
  }
  std::uint8_t reasons = kPdgOk;
  if (t.terminal_position_slack_m > settings_.terminal_position_tol_m ||
      t.terminal_velocity_slack_mps > settings_.terminal_velocity_tol_mps) {
    reasons |= kPdgUnreachable;
  }
  if (t.glide_slope_slack_m > settings_.glide_slope_tol_m) {
    reasons |= kPdgGlideSlope;
  }
  if (t.ceiling_slack_m > settings_.glide_slope_tol_m) {
    reasons |= kPdgCeiling;
  }
  if (t.final_mass_slack > std::log1p(settings_.final_mass_tol_kg / limits_.min_final_mass_kg)) {
    reasons |= kPdgPropellant;
  }
  v = check_pdg_trajectory(limits_, input_, t);
  // Lossless convexification makes ||u|| = sigma at the optimum, which keeps the thrust
  // inside its true bounds. Near infeasibility (active state constraints, elastic slacks, the
  // rate limit) the relaxation can leave ||u|| < sigma and the thrust below its minimum: such
  // a lossy solve is not a valid plan.
  const double thrust_tol = settings_.thrust_tol_fraction * limits_.thrust_max_n;
  const bool ok = v.thrust_low_n <= thrust_tol && v.thrust_high_n <= thrust_tol &&
                  v.tilt_rad <= settings_.tilt_tol_rad &&
                  v.lateral_jerk_mps3 <= (1e-3 * limits_.max_lateral_jerk_mps3) + 1e-6 &&
                  v.glide_slope_m <= 2.0 * settings_.glide_slope_tol_m &&
                  v.ceiling_m <= 2.0 * settings_.glide_slope_tol_m &&
                  v.terminal_position_m <= 2.0 * settings_.terminal_position_tol_m &&
                  v.terminal_velocity_mps <= 2.0 * settings_.terminal_velocity_tol_mps &&
                  v.final_mass_kg <= settings_.final_mass_tol_kg;
  if (!ok) {
    reasons |= kPdgConstraintCheck;
  }
  return reasons;
}

void PdgPlanner::finish_solve() noexcept {
  const SocpStatus st = solver_.status();
  double cost = kInf;
  if (st == SocpStatus::kOptimal) {
    cost = solver_.primal_cost();
  } else if (st == SocpStatus::kMaxIterations || st == SocpStatus::kNumericalError) {
    // The iterate is kept as long as it is close to optimal.
    const double pc = solver_.primal_cost();
    const double rel_gap = solver_.gap() / std::max(std::abs(pc), 1e-9);
    if (solver_.primal_residual() < kAcceptResidual &&
        solver_.dual_residual() < kAcceptDualResidual && rel_gap < kAcceptRelGap) {
      cost = pc;
    }
  }
  if (std::isfinite(cost)) {
    extract_pdg_trajectory(limits_, input_, tf_eval_, solver_.x(), cost, scratch_);
    PdgViolations v;
    const std::uint8_t reasons = classify(scratch_, v);
    if (reasons == kPdgSolverFailure) {
      cost = kInf;
    } else if (reasons == kPdgOk) {
      if (cost < best_cost_) {
        best_cost_ = cost;
        best_tf_ = tf_eval_;
        best_converged_ = st == SocpStatus::kOptimal;
        best_ = scratch_;
      }
    } else if (cost < fallback_cost_) {
      // Kept apart, only to say why the problem is infeasible if no solve is valid.
      fallback_cost_ = cost;
      fallback_ = scratch_;
    }
    if (cost < search_min_cost_) {
      search_min_cost_ = cost;
      search_min_tf_ = tf_eval_;
    }
  }
  ++evals_;

  switch (stage_) {
    case Stage::kAnchor:
      // The anchor is a candidate only; the search starts now.
      stage_ = Stage::kGolden;
      tf_eval_ = fixed_ ? a_ : c_;
      eval_is_c_ = true;
      phase_ = Phase::kStartSolve;
      return;
    case Stage::kGolden:
      after_golden(cost);
      return;
    case Stage::kProbe:
      if (std::isfinite(best_cost_) || !next_probe()) {
        phase_ = Phase::kFinish;
      }
      return;
  }
}

void PdgPlanner::after_golden(double cost) noexcept {
  // The search follows the penalised cost of every converged solve, valid or not: an
  // infinite cost for lossy solves would make the search walk away from the valid ones.
  ++golden_evals_;
  if (!fixed_ && golden_evals_ < max_evals_) {
    if (golden_evals_ == 1) {
      fc_ = cost;
      tf_eval_ = d_;
      eval_is_c_ = false;
      phase_ = Phase::kStartSolve;
      return;
    }
    if (eval_is_c_) {
      fc_ = cost;
    } else {
      fd_ = cost;
    }
    next_evaluation();
    return;
  }
  if (std::isfinite(best_cost_) || !next_probe()) {
    phase_ = Phase::kFinish;
  }
}

bool PdgPlanner::next_probe() noexcept {
  // Upward from the cheapest converged solve: the valid plans lie above the lossy band.
  constexpr std::array<double, 5> kProbeOffsetsS{0.25, 0.5, 1.0, 2.0, 4.0};
  if (!std::isfinite(search_min_cost_)) {
    return false;
  }
  const int count = std::min(probes_, static_cast<int>(kProbeOffsetsS.size()));
  while (probe_index_ < count) {
    const double tf =
        search_min_tf_ + element(kProbeOffsetsS, static_cast<std::size_t>(probe_index_++));
    if (tf <= hi_cap_) {
      stage_ = Stage::kProbe;
      tf_eval_ = tf;
      phase_ = Phase::kStartSolve;
      return true;
    }
  }
  return false;
}

void PdgPlanner::next_evaluation() noexcept {
  // Keep the bracket around the lower of the two interior points (ties keep the shorter
  // time of flight, which is the cheaper direction for a hovering vehicle). In a window search
  // (a re-plan) a failed solve at the shorter point (no cost) keeps the shorter side too: the
  // failure is no evidence that arriving later is cheaper, and moving the bracket on it made
  // a re-plan arrive up to 0.8 s later than it needed to (docs/fsw/guidance.md, "Re-plan").
  if (fc_ <= fd_ || (window_ && !std::isfinite(fc_))) {
    b_ = d_;
    d_ = c_;
    fd_ = fc_;
    c_ = b_ - (kPhi * (b_ - a_));
    tf_eval_ = c_;
    eval_is_c_ = true;
  } else {
    a_ = c_;
    c_ = d_;
    fc_ = fd_;
    d_ = a_ + (kPhi * (b_ - a_));
    tf_eval_ = d_;
    eval_is_c_ = false;
  }
  phase_ = Phase::kStartSolve;
}

void PdgPlanner::complete() noexcept {
  PdgPlan& p = plan_;
  p = PdgPlan{};
  p.input = input_;
  p.t0_s = t0_s_;
  p.solves = evals_;
  p.iterations = iterations_;
  p.units = units_;
  p.id = next_id_++;
  phase_ = Phase::kIdle;
  if (!input_ok_) {
    p.reasons = kPdgInvalidInput;
    return;
  }
  // Every refusal that applies: a start below the cone at or under the floor gets both bits.
  const bool at_floor = input_.mass_kg <= limits_.min_final_mass_kg;
  if (at_floor || below_cone_) {
    p.reasons = static_cast<std::uint8_t>((at_floor ? kPdgPropellant : 0U) |
                                          (below_cone_ ? kPdgGlideSlope : 0U));
    return;
  }
  const bool valid = std::isfinite(best_cost_);
  if (!valid && !std::isfinite(fallback_cost_)) {
    p.reasons = kPdgSolverFailure;
    return;
  }
  // Without a valid solve, the least-cost invalid one still tells, through its slacks and
  // violations, which constraint the target breaks; the plan is never usable.
  p.trajectory = valid ? best_ : fallback_;
  p.reasons = classify(p.trajectory, p.violations);
  if (!valid && p.reasons == kPdgOk) {
    p.reasons = kPdgConstraintCheck;  // cannot happen; keeps an invalid plan unusable
  }
  if (p.reasons == kPdgSolverFailure) {
    p.trajectory = PdgTrajectory{};
  }
  p.feasible = p.reasons == kPdgOk;
  p.converged = p.feasible && best_converged_;
}

}  // namespace hoverslam::guidance
