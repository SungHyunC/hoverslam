#pragma once

// Incremental powered-descent planner: chooses the time of flight with a bounded
// golden-section search over fuel-optimal solves (pdg.hpp), and spreads the work over as
// many control cycles as needed.
//
// The search follows the penalised cost of every converged solve, valid or not, but only a
// valid solve (lossless, slacks and true-constraint check within tolerance) can become the
// plan. Next to the short end of the valid time-of-flight range the relaxation is lossy over
// a band of tf; if no searched solve is valid, the planner probes upward from the cheapest
// one (+0.25, +0.5, +1, +2, +4 s) and takes the first valid probe. A first plan must start
// inside the glide-slope cone: a start below it is refused (kPdgGlideSlope) without a solve.
//
// Work is counted in units: building a problem and computing the solver's initial point is
// one unit, one interior-point iteration is one unit. step(max_units) never does more than
// max_units units, so the time a planner adds to a cycle is bounded by max_units times the
// worst-case unit time (measured in docs/fsw/guidance.md). A plan needs at most
// evaluations x (1 + max_iterations) units, which bounds the planning latency too.
//
// No heap allocation, no exceptions; deterministic (the result depends only on the inputs,
// never on wall time).

#include <array>
#include <cstdint>

#include "hoverslam/guidance/pdg.hpp"
#include "hoverslam/guidance/socp.hpp"

namespace hoverslam::guidance {

struct PdgSearchSettings {
  int golden_evaluations = 10;        ///< Solves per time-of-flight search (>= 2).
  int upward_probes = 5;              ///< Probes above the search when no solve is valid.
  int max_iterations_per_solve = 40;  ///< Interior-point iteration limit per solve.
  double tf_min_s = 2.0;              ///< Bounds of the time-of-flight search.
  double tf_max_s = 60.0;
  // Feasibility tolerances on the slacks and on the true-constraint check.
  double terminal_position_tol_m = 0.05;
  double terminal_velocity_tol_mps = 0.05;
  double glide_slope_tol_m = 0.05;
  double final_mass_tol_kg = 0.1;
  double thrust_tol_fraction = 1e-4;  ///< Of thrust_max (2 N for this engine).
  double tilt_tol_rad = 0.005;

  /// Units a plan can take at most.
  [[nodiscard]] constexpr int max_units() const noexcept {
    return (golden_evaluations + upward_probes) * (1 + max_iterations_per_solve);
  }
};

/// A solve that hit the iteration limit or stopped on a numerical error is still used if it is
/// this close to optimal: primal residual, dual residual and relative gap all strictly below
/// these. The dual residual only measures optimality (every plan's constraints are checked on
/// the trajectory itself), and next to the optimum it can stall just above 1e-6 while the
/// primal residual and the gap are at 1e-11 and below (docs/fsw/guidance.md, Solver).
inline constexpr double kAcceptResidual = 1e-6;
inline constexpr double kAcceptDualResidual = 1e-5;
inline constexpr double kAcceptRelGap = 1e-4;

/// The cost a finished solve gives the time-of-flight search: its primal cost when the solver
/// converged (kOptimal), or when it stopped at the iteration limit or on a numerical error
/// with an iterate within the acceptance above (relative gap = gap / max(|primal cost|,
/// 1e-9)); +infinity (no usable iterate) otherwise.
[[nodiscard]] double usable_solve_cost(SocpStatus status, double primal_cost,
                                       double primal_residual, double dual_residual,
                                       double gap) noexcept;

/// The golden-section bracket decision, given the costs fc and fd at the shorter and the
/// longer interior point: true keeps the shorter side ([a, d]), false the longer ([c, b]).
/// The lower cost wins and a tie keeps the shorter side. In a window search (`window`, a
/// re-plan) a failed solve at the shorter point (fc = +infinity) keeps the shorter side too:
/// the failure is no evidence that arriving later is cheaper.
[[nodiscard]] bool keep_shorter_side(double fc, double fd, bool window) noexcept;

/// A completed planning request.
struct PdgPlan {
  bool feasible = false;
  std::uint8_t reasons = kPdgInvalidInput;  ///< PdgReason bits; 0 when feasible.
  double t0_s = 0.0;                        ///< Plan start time (caller's time base).
  PdgInput input;
  PdgTrajectory trajectory;
  PdgViolations violations;
  /// The plan's solve met the solver tolerances (false: accepted near-converged after the
  /// iteration limit or a numerical stop; GuidanceStatus SUBOPTIMAL).
  bool converged = false;
  int solves = 0;        ///< Problems solved (time-of-flight evaluations).
  int iterations = 0;    ///< Interior-point iterations, all solves.
  int units = 0;         ///< Work units used.
  // No plan id: a count of completed solves would depend on when an abandoned request was
  // cancelled. The plan id fsw reports is LAND_AT's count of adopted plans.
};

class PdgPlanner {
 public:
  PdgPlanner(const PdgLimits& limits, const PdgWeights& weights,
             const PdgSearchSettings& settings) noexcept;

  /// Starts a plan from `input`, abandoning any plan in progress. `t0_s` is stored with the
  /// result. `fixed_tf_s` > 0 solves once with that time of flight; otherwise the time of
  /// flight is searched. Invalid inputs complete immediately (at the next step) as
  /// infeasible with kPdgInvalidInput.
  void request(const PdgInput& input, double t0_s, double fixed_tf_s = 0.0) noexcept;
  /// Starts a plan whose time of flight is searched in [tf_lo_s, tf_hi_s] with
  /// `evaluations` solves (at least 1; 1 solves at tf_lo_s). Used by re-plans, which may
  /// arrive later than the plan they replace when the vehicle lags it. With `anchor_tf_s` > 0
  /// the first solve is at that time of flight (a re-plan's time left), and the search uses
  /// the remaining solves. No upward probes: a rejected re-plan keeps the active plan. When
  /// the solve at the shorter interior point fails (no usable iterate), the search keeps the
  /// shorter side: a failure is no evidence that the later arrival is cheaper.
  void request_window(const PdgInput& input, double t0_s, double tf_lo_s, double tf_hi_s,
                      int evaluations, double anchor_tf_s = 0.0) noexcept;
  /// Units a window request with `evaluations` solves can take at most.
  [[nodiscard]] int max_units_for(int evaluations) const noexcept {
    return evaluations * (1 + settings_.max_iterations_per_solve);
  }

  /// Abandons the plan in progress (the last completed plan stays available).
  void cancel() noexcept { phase_ = Phase::kIdle; }

  /// Does at most `max_units` units of work; returns true when a plan completed during
  /// this call (then plan() holds it).
  bool step(int max_units) noexcept;

  [[nodiscard]] bool busy() const noexcept { return phase_ != Phase::kIdle; }
  [[nodiscard]] const PdgPlan& plan() const noexcept { return plan_; }
  [[nodiscard]] const PdgLimits& limits() const noexcept { return limits_; }
  [[nodiscard]] const PdgSearchSettings& settings() const noexcept { return settings_; }
  /// Work units done in the last step() call.
  [[nodiscard]] int last_step_units() const noexcept { return last_units_; }
  /// Of those, the units that started a solve (problem build and the solver's initial
  /// point); the others were interior-point iterations. The two kinds differ in cost, and
  /// the timing test bounds each.
  [[nodiscard]] int last_step_start_units() const noexcept { return last_start_units_; }

  /// Time-of-flight search bracket for `input` (exposed for tests and the docs).
  [[nodiscard]] std::array<double, 2> bracket(const PdgInput& input) const noexcept;

 private:
  enum class Phase : std::uint8_t { kIdle, kStartSolve, kIterating, kFinish };
  enum class Stage : std::uint8_t { kAnchor, kGolden, kProbe };

  void start_request(const PdgInput& input, double t0_s, bool tf_ok) noexcept;
  void begin_solve(double tf_s) noexcept;
  void finish_solve() noexcept;
  void after_golden(double cost) noexcept;
  void next_evaluation() noexcept;
  /// Schedules the next upward probe; false when there is none left.
  bool next_probe() noexcept;
  void complete() noexcept;
  /// PdgReason bits of a solved trajectory (0: a valid plan); `v` gets its violations.
  [[nodiscard]] std::uint8_t classify(const PdgTrajectory& t, PdgViolations& v) const noexcept;

  // Members are ordered by size (doubles, then the large structs, then ints and bytes) to
  // keep padding small.
  double t0_s_ = 0.0;
  // Golden-section state.
  double a_ = 0.0;
  double b_ = 0.0;
  double c_ = 0.0;
  double d_ = 0.0;
  double fc_ = 0.0;
  double fd_ = 0.0;
  double anchor_tf_ = 0.0;
  double hi_cap_ = 0.0;           ///< Longest time of flight the mass allows.
  double search_min_cost_ = 0.0;  ///< Least penalised cost of any converged solve.
  double search_min_tf_ = 0.0;
  double tf_eval_ = 0.0;  ///< Time of flight being solved.
  // Best solve so far.
  double best_cost_ = 0.0;
  double best_tf_ = 0.0;
  double fallback_cost_ = 0.0;

  PdgLimits limits_;
  PdgWeights weights_;
  PdgSearchSettings settings_;
  SocpSettings socp_;
  PdgInput input_;
  PdgTrajectory best_;      ///< Trajectory of the best solve.
  PdgTrajectory scratch_;   ///< Trajectory of the solve just finished.
  PdgTrajectory fallback_;  ///< Least-cost invalid solve (only to say why nothing is valid).
  PdgPlan plan_;
  PdgSolver solver_;

  int evals_ = 0;         ///< Solves done for the request in progress.
  int golden_evals_ = 0;  ///< Of which in the golden-section search.
  int max_evals_ = 0;     ///< Golden-section solves of the request in progress.
  int probes_ = 0;        ///< Upward probes allowed for this request.
  int probe_index_ = 0;
  int iterations_ = 0;
  int units_ = 0;
  int last_units_ = 0;
  int last_start_units_ = 0;

  Phase phase_ = Phase::kIdle;
  Stage stage_ = Stage::kGolden;
  bool fixed_ = false;
  bool input_ok_ = false;
  bool below_cone_ = false;
  bool eval_is_c_ = true;
  bool best_converged_ = false;
  bool window_ = false;  ///< The request is a window search (a re-plan).
};

}  // namespace hoverslam::guidance
