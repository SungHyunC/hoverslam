#pragma once

// Divert manager: runs the planner in the background of the control loop and supplies the
// reference the tracker follows.
//
//   begin()   the vehicle holds its position while the first plan (with a time-of-flight
//             search) is computed. The plan starts at a fixed time after begin(), the
//             planner's worst-case latency, so the start time does not depend on how fast a
//             particular solve converges.
//   tracking  the reference is the active plan sampled at the current time.
//   re-plan   every replan_period_s while enough time is left, a re-plan starts from the
//             state predicted lookahead_s ahead (the estimate plus the plan's own motion over
//             the lookahead) and takes over at that time. It searches [T - replan_tf_back_s,
//             T - replan_tf_back_s + replan_tf_window_s], T the time the active plan has left
//             (with replan_solve_at_time_left, solving at T first); the best valid solve wins,
//             and a failed solve never moves the search to later arrivals. The glide
//             cone applies from replan_glide_recovery_s into the re-plan, so a start that
//             tracking error has put slightly below the cone is not refused. An infeasible
//             re-plan is reported and the active plan is kept.
//   arrived   past the end of the plan: the reference holds the plan's terminal point.
//
// Each update() does at most units_per_cycle units of planner work (first_plan_units_per_cycle
// while the first plan is computed).

#include <cstdint>

#include "hoverslam/guidance/pdg.hpp"
#include "hoverslam/guidance/pdg_planner.hpp"
#include "hoverslam/linalg.hpp"

namespace hoverslam::guidance {

struct DivertConfig {
  PdgLimits limits;
  PdgWeights weights;
  PdgSearchSettings search;
  int units_per_cycle = 4;  ///< Planner work per control cycle (re-plans).
  /// Planner work per cycle for the first plan, while the vehicle holds its hover and
  /// nothing else is being flown (0: same as units_per_cycle).
  int first_plan_units_per_cycle = 0;
  double cycle_s = 0.01;                 ///< Control period (sizes the planning latency).
  double replan_period_s = 2.0;          ///< Time between re-plans.
  double replan_min_time_to_go_s = 3.0;  ///< No re-plan with less time than this left.
  /// A re-plan solves at T, the time left on the active plan, then searches
  /// [T - replan_tf_back_s, T - replan_tf_back_s + replan_tf_window_s] with the rest of its
  /// replan_evaluations solves: a vehicle that lags its plan may need longer to arrive than
  /// the plan has left, one that leads it less.
  double replan_tf_back_s = 0.0;
  double replan_tf_window_s = 2.0;
  int replan_evaluations = 4;
  /// A re-plan that starts below the glide cone (tracking error) gets the cone only from this
  /// time after its start; one that starts inside it gets the cone from the first node.
  double replan_glide_recovery_s = 1.0;
  /// A re-plan solves first at T, the time the active plan has left.
  bool replan_solve_at_time_left = false;
  /// The horizontal thrust feedforward is sampled this far ahead along the plan, to make up
  /// for the time the attitude loop takes to turn the vehicle to a new thrust direction.
  double thrust_lead_s = 0.7;
};

enum class DivertPhase : std::uint8_t { kIdle, kPlanning, kTracking, kArrived, kFailed };

struct DivertStatus {
  DivertPhase phase = DivertPhase::kIdle;
  PdgSample reference;           ///< What the tracker follows this cycle.
  double time_to_go_s = 0.0;     ///< Until the end of the active plan (0 without one).
  std::uint8_t reasons = 0;      ///< PdgReason bits of the last failed plan or re-plan.
  int units = 0;                 ///< Planner work units done in this update.
  bool plan_started = false;     ///< Event: a plan became active this cycle.
  bool replan_rejected = false;  ///< Event: a re-plan was infeasible; the old plan is kept.
  bool failed = false;           ///< Event: the first plan was infeasible.
};

class DivertGuidance {
 public:
  explicit DivertGuidance(const DivertConfig& config) noexcept;

  /// Starts a divert: hold `hold_position_m` (CoM) and plan from it at rest to the target.
  /// `hover_thrust_accel_mps2` is the hover's thrust acceleration (its horizontal part, the
  /// tilt that holds the vehicle against the wind, starts the plan's rate limit).
  void begin(const Vec3& hold_position_m, double mass_kg, const Vec3& target_position_m,
             const Vec3& target_velocity_mps, double now_s,
             const Vec3& hover_thrust_accel_mps2 = Vec3{}) noexcept;
  /// Stops planning and tracking (phase kIdle).
  void cancel() noexcept;

  /// One control cycle: planner work, plan switching, re-plan scheduling and the reference.
  [[nodiscard]] DivertStatus update(double now_s, const Vec3& position_m, const Vec3& velocity_mps,
                                    double mass_kg) noexcept;

  [[nodiscard]] DivertPhase phase() const noexcept { return phase_; }
  [[nodiscard]] bool has_plan() const noexcept { return has_active_; }
  [[nodiscard]] const PdgPlan& active_plan() const noexcept { return active_; }
  /// A finished plan waiting for its start time (nullptr if none).
  [[nodiscard]] const PdgPlan* pending_plan() const noexcept {
    return has_pending_ ? &pending_ : nullptr;
  }
  /// When the first plan starts (begin() time plus the initial latency).
  [[nodiscard]] double first_plan_start_s() const noexcept { return first_start_s_; }
  /// Latency from begin() to the start of the first plan, s.
  [[nodiscard]] double initial_latency_s() const noexcept { return initial_latency_s_; }
  /// Lead time of a re-plan, s.
  [[nodiscard]] double replan_lookahead_s() const noexcept { return lookahead_s_; }
  [[nodiscard]] const DivertConfig& config() const noexcept { return config_; }
  [[nodiscard]] const PdgPlanner& planner() const noexcept { return planner_; }
  /// Re-plans requested, accepted and rejected since begin().
  [[nodiscard]] int replans() const noexcept { return replans_; }
  [[nodiscard]] int replans_rejected() const noexcept { return replans_rejected_; }
  /// The last plan the planner completed (feasible or not) since begin(); nullptr before the
  /// first one. Its `feasible`, `converged` and `reasons` give the latest solve's outcome.
  [[nodiscard]] const PdgPlan* last_completed() const noexcept {
    return has_completed_ ? &planner_.plan() : nullptr;
  }

 private:
  void schedule_replan(double now_s, const Vec3& position_m, const Vec3& velocity_mps,
                       double mass_kg) noexcept;

  DivertConfig config_;
  PdgPlanner planner_;
  double initial_latency_s_ = 0.0;
  double lookahead_s_ = 0.0;

  DivertPhase phase_ = DivertPhase::kIdle;
  Vec3 hold_;
  double first_start_s_ = 0.0;
  PdgPlan active_;
  PdgPlan pending_;
  bool has_active_ = false;
  bool has_pending_ = false;
  bool replanning_ = false;
  bool has_completed_ = false;
  double next_replan_s_ = 0.0;
  int replans_ = 0;
  int replans_rejected_ = 0;
};

}  // namespace hoverslam::guidance
