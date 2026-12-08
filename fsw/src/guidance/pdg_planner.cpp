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
/// A solve that hit the iteration limit is still used if it is this close to optimal.
constexpr double kAcceptResidual = 1e-6;
constexpr double kAcceptRelGap = 1e-4;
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
  const double dh = std::hypot(d.x, d.y);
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
  iterations_ = 0;
  units_ = 0;
  best_cost_ = kInf;
  best_tf_ = 0.0;
  lossy_seen_ = false;
  lossy_cost_ = kInf;
  phase_ = Phase::kStartSolve;
  if (!input_ok_ || input.mass_kg <= limits_.min_final_mass_kg) {
    // Invalid, or already at the reserve: nothing to solve.
    phase_ = Phase::kFinish;
  }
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
  fixed_ = false;
  c_ = b_ - (kPhi * (b_ - a_));
  d_ = a_ + (kPhi * (b_ - a_));
  tf_eval_ = c_;
  eval_is_c_ = true;
}

void PdgPlanner::request_window(const PdgInput& input, double t0_s, double tf_lo_s, double tf_hi_s,
                                int evaluations) noexcept {
  const bool tf_ok =
      std::isfinite(tf_lo_s) && std::isfinite(tf_hi_s) && tf_lo_s > 0.0 && tf_hi_s >= tf_lo_s;
  start_request(input, t0_s, tf_ok);
  max_evals_ = std::clamp(evaluations, 1, settings_.golden_evaluations);
  fixed_ = max_evals_ == 1 || !(tf_hi_s > tf_lo_s);
  a_ = tf_lo_s;
  b_ = tf_hi_s;
  c_ = b_ - (kPhi * (b_ - a_));
  d_ = a_ + (kPhi * (b_ - a_));
  tf_eval_ = fixed_ ? tf_lo_s : c_;
  eval_is_c_ = true;
}

bool PdgPlanner::step(int max_units) noexcept {
  last_units_ = 0;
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

void PdgPlanner::finish_solve() noexcept {
  const SocpStatus st = solver_.status();
  double cost = kInf;
  if (st == SocpStatus::kOptimal) {
    cost = solver_.primal_cost();
  } else if (st == SocpStatus::kMaxIterations || st == SocpStatus::kNumericalError) {
    // The iterate is kept as long as it is close to optimal.
    const double pc = solver_.primal_cost();
    const double rel_gap = solver_.gap() / std::max(std::abs(pc), 1e-9);
    if (solver_.primal_residual() < kAcceptResidual && solver_.dual_residual() < kAcceptResidual &&
        rel_gap < kAcceptRelGap) {
      cost = pc;
    }
  }
  if (std::isfinite(cost)) {
    extract_pdg_trajectory(limits_, input_, tf_eval_, solver_.x(), cost, scratch_);
    // Lossless convexification makes ||u|| = sigma at the optimum, which keeps the thrust
    // inside its true bounds. Near infeasibility (active state constraints, elastic slacks)
    // the relaxation can leave ||u|| < sigma and the thrust below its minimum: such a solve
    // is not a valid plan and is not used.
    const PdgViolations v = check_pdg_trajectory(limits_, input_, scratch_);
    const double tol = settings_.thrust_tol_fraction * limits_.thrust_max_n;
    if (v.thrust_low_n > tol || v.thrust_high_n > tol) {
      // Kept apart, only to say why the problem is infeasible if no solve is lossless.
      if (cost < lossy_cost_) {
        lossy_cost_ = cost;
        lossy_ = scratch_;
      }
      lossy_seen_ = true;
      cost = kInf;
    }
  } else {
    cost = kInf;
  }
  if (cost < best_cost_) {
    best_cost_ = cost;
    best_tf_ = tf_eval_;
    best_converged_ = st == SocpStatus::kOptimal;
    best_ = scratch_;
  }

  ++evals_;
  if (fixed_ || evals_ >= max_evals_) {
    phase_ = Phase::kFinish;
    return;
  }
  if (evals_ == 1) {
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
}

void PdgPlanner::next_evaluation() noexcept {
  // Keep the bracket around the lower of the two interior points (ties keep the shorter
  // time of flight, which is the cheaper direction for a hovering vehicle).
  if (fc_ <= fd_) {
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
  if (input_.mass_kg <= limits_.min_final_mass_kg) {
    p.reasons = kPdgPropellant;
    return;
  }
  if (!std::isfinite(best_cost_) && !lossy_seen_) {
    p.reasons = kPdgSolverFailure;
    return;
  }
  // Without a lossless solve, the least-cost lossy one still tells, through its slacks, which
  // constraint the target breaks; the plan is never usable.
  const bool lossless = std::isfinite(best_cost_);
  p.trajectory = lossless ? best_ : lossy_;
  const PdgTrajectory& t = p.trajectory;
  std::uint8_t reasons = lossless ? kPdgOk : kPdgConstraintCheck;
  if (t.terminal_position_slack_m > settings_.terminal_position_tol_m ||
      t.terminal_velocity_slack_mps > settings_.terminal_velocity_tol_mps) {
    reasons |= kPdgUnreachable;
  }
  if (t.glide_slope_slack_m > settings_.glide_slope_tol_m) {
    reasons |= kPdgGlideSlope;
  }
  if (t.final_mass_slack > std::log1p(settings_.final_mass_tol_kg / limits_.min_final_mass_kg)) {
    reasons |= kPdgPropellant;
  }
  bool finite = std::isfinite(t.tf_s) && std::isfinite(t.propellant_kg);
  for (std::size_t k = 0; k <= kPdgIntervals; ++k) {
    finite = finite && is_finite(element(t.position_m, k)) &&
             is_finite(element(t.velocity_mps, k)) && std::isfinite(element(t.mass_kg, k));
  }
  for (const Vec3& u : t.thrust_accel_mps2) {
    finite = finite && is_finite(u);
  }
  if (!finite) {
    p.trajectory = PdgTrajectory{};
    p.reasons = kPdgSolverFailure;
    return;
  }
  p.violations = check_pdg_trajectory(limits_, input_, t);
  const PdgViolations& v = p.violations;
  if (reasons == 0) {
    const double thrust_tol = settings_.thrust_tol_fraction * limits_.thrust_max_n;
    const bool ok = v.thrust_low_n <= thrust_tol && v.thrust_high_n <= thrust_tol &&
                    v.tilt_rad <= settings_.tilt_tol_rad &&
                    v.lateral_jerk_mps3 <= (1e-3 * limits_.max_lateral_jerk_mps3) + 1e-6 &&
                    v.glide_slope_m <= 2.0 * settings_.glide_slope_tol_m &&
                    v.terminal_position_m <= 2.0 * settings_.terminal_position_tol_m &&
                    v.terminal_velocity_mps <= 2.0 * settings_.terminal_velocity_tol_mps &&
                    v.final_mass_kg <= settings_.final_mass_tol_kg;
    if (!ok) {
      reasons |= kPdgConstraintCheck;
    }
  }
  p.reasons = reasons;
  p.feasible = reasons == 0;
  p.converged = lossless && best_converged_;
}

}  // namespace hoverslam::guidance
