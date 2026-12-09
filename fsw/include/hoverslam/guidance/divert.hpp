#pragma once

// Divert manager: has the planner solve in its own thread (plan_worker.hpp) and supplies the
// reference the tracker follows.
//
//   begin()   the vehicle holds its position while the first plan (with a time-of-flight
//             search) is computed. The request is posted at begin()'s cycle N with the hold
//             point and starts at cycle N + first_plan_handoff_cycles, where the loop takes
//             it: the start time is fixed in advance and never depends on how fast a solve
//             converges.
//   tracking  the reference is the active plan sampled at the current time.
//   re-plan   every replan_period_s while enough time is left, a re-plan is posted at cycle N
//             from the state predicted for cycle N + replan_handoff_cycles (the estimate plus
//             the plan's own motion), and taken over at that cycle. It searches
//             [T - replan_tf_back_s, T - replan_tf_back_s + replan_tf_window_s], T the time
//             the active plan has left (with replan_solve_at_time_left, solving at T first);
//             the best valid solve wins, and a failed solve never moves the search to later
//             arrivals. The glide cone applies from replan_glide_recovery_s into the re-plan,
//             so a start that tracking error has put slightly below the cone is not refused.
//             An infeasible re-plan is reported and the active plan is kept.
//   arrived   past the end of the plan: the reference holds the plan's terminal point.
//
// The handoff (docs/fsw/guidance.md, "Planner thread and handoff"): with wait_for_plans (as-
// fast-as-possible SIL) the loop blocks at N + K until the plan is there, so every flight is
// bit-identical on every host. Without it (real-time pacing) a plan that is not there at
// N + K is a planner overrun: the request is abandoned; a first plan's overrun fails the divert
// (DIVERT_ABANDONED), a re-plan's keeps the active plan.

#include <cstddef>
#include <cstdint>

#include "hoverslam/guidance/pdg.hpp"
#include "hoverslam/guidance/pdg_planner.hpp"
#include "hoverslam/guidance/plan_worker.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/state_access.hpp"

namespace hoverslam::guidance {

struct DivertConfig {
  PdgLimits limits;
  PdgWeights weights;
  PdgSearchSettings search;
  /// Cycles from posting the first plan's request to taking its result (K of the handoff):
  /// the first plan's latency. Covers the search's work bound (615 units) at 400 µs per unit.
  int first_plan_handoff_cycles = 25;
  /// The same for a re-plan (its lookahead). Its work bound (164 units) at 400 µs per unit
  /// needs 7; 10 leaves margin for a loaded host (docs/fsw/guidance.md).
  int replan_handoff_cycles = 10;
  double cycle_s = 0.01;                 ///< Control period (the handoff's cycle grid).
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
  int units = 0;                 ///< Planner work units done in this update (inline only).
  /// Wall time this update blocked at its handoff for the plan (as-fast-as-possible pacing),
  /// ns; 0 in every cycle that took no plan.
  std::int64_t wait_ns = 0;
  bool plan_started = false;     ///< Event: a plan became active this cycle.
  bool replan_rejected = false;  ///< Event: a re-plan was infeasible; the old plan is kept.
  bool failed = false;           ///< Event: the first plan was infeasible or overran.
  /// Event: a plan was not ready at its handoff cycle (real-time pacing only); with `failed`
  /// it was the first plan, otherwise a re-plan (the active plan is kept).
  bool planner_overrun = false;
};

class DivertGuidance {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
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

  /// Starts the planner thread (init only; see PlanWorker::start_thread). Without it the
  /// plans are solved inline, in the cycle that takes them: the same plans, bit for bit.
  bool start_planner_thread(std::size_t stack_bytes, int nice_increment) noexcept {
    return worker_.start_thread(stack_bytes, nice_increment);
  }
  void stop_planner_thread() noexcept { worker_.stop_thread(); }
  /// True (the default): the handoff cycle waits for its plan (as-fast-as-possible pacing).
  /// False: a plan not ready at its handoff cycle is a planner overrun (real-time pacing).
  void set_wait_for_plans(bool wait) noexcept { wait_for_plans_ = wait; }
  [[nodiscard]] bool wait_for_plans() const noexcept { return wait_for_plans_; }
  /// Real-time triplex (docs/fdir.md section 5.3): the voter's decision for a handoff in the
  /// next update. kTake waits for the plan, kLate applies the planner-overrun response even if
  /// the plan is ready; kHost (the default) follows wait_for_plans().
  enum class HandoffDecision : std::uint8_t { kHost, kTake, kLate };
  void set_handoff_decision(HandoffDecision d) noexcept { decision_ = d; }
  /// Handoff cycle of the request outstanding (cycle_s grid), or -1 without one.
  [[nodiscard]] std::int64_t plan_due_cycle() const noexcept {
    return outstanding_ ? due_cycle_ : -1;
  }
  /// Host: the outstanding request's plan could be taken now without waiting.
  [[nodiscard]] bool plan_ready() const noexcept { return outstanding_ && worker_.result_ready(); }

  /// One control cycle: planner work, plan switching, re-plan scheduling and the reference.
  [[nodiscard]] DivertStatus update(double now_s, const Vec3& position_m, const Vec3& velocity_mps,
                                    double mass_kg) noexcept;

  [[nodiscard]] DivertPhase phase() const noexcept { return phase_; }
  [[nodiscard]] bool has_plan() const noexcept { return has_active_; }
  [[nodiscard]] const PdgPlan& active_plan() const noexcept { return active_; }
  /// When the first plan starts (begin() time plus the handoff latency).
  [[nodiscard]] double first_plan_start_s() const noexcept { return first_start_s_; }
  /// Latency from begin() to the start of the first plan, s.
  [[nodiscard]] double initial_latency_s() const noexcept { return initial_latency_s_; }
  /// Lead time of a re-plan, s.
  [[nodiscard]] double replan_lookahead_s() const noexcept { return lookahead_s_; }
  [[nodiscard]] const DivertConfig& config() const noexcept { return config_; }
  [[nodiscard]] const PlanWorker& worker() const noexcept { return worker_; }
  /// Tests only (PlanWorker::hold_for_test: a planner overrun on demand).
  [[nodiscard]] PlanWorker& worker_for_test() noexcept { return worker_; }
  /// Re-plans requested, accepted and rejected since begin().
  [[nodiscard]] int replans() const noexcept { return replans_; }
  [[nodiscard]] int replans_rejected() const noexcept { return replans_rejected_; }
  /// Planner overruns since begin() (real-time pacing only).
  [[nodiscard]] int overruns() const noexcept { return overruns_; }
  /// The last plan taken at a handoff (feasible or not) since begin(); nullptr before the
  /// first one. Its `feasible`, `converged` and `reasons` give the latest solve's outcome.
  [[nodiscard]] const PdgPlan* last_completed() const noexcept {
    return has_completed_ ? &last_ : nullptr;
  }

 private:
  void schedule_replan(double now_s, const Vec3& position_m, const Vec3& velocity_mps,
                       double mass_kg) noexcept;
  /// Index of the control cycle at `now_s` on the cycle_s grid.
  [[nodiscard]] std::int64_t cycle_index(double now_s) const noexcept;
  void post(const PlanRequest& request, double now_s, int handoff_cycles) noexcept;

  DivertConfig config_;
  PlanWorker worker_;
  double initial_latency_s_ = 0.0;
  double lookahead_s_ = 0.0;

  DivertPhase phase_ = DivertPhase::kIdle;
  Vec3 hold_;
  double first_start_s_ = 0.0;
  PdgPlan active_;
  PdgPlan last_;  ///< The plan taken at the last handoff.
  std::int64_t due_cycle_ = 0;  ///< Handoff cycle of the request outstanding.
  bool outstanding_ = false;    ///< A request is posted and not yet taken.
  bool has_active_ = false;
  bool replanning_ = false;
  bool has_completed_ = false;
  bool wait_for_plans_ = true;
  HandoffDecision decision_ = HandoffDecision::kHost;
  double next_replan_s_ = 0.0;
  int replans_ = 0;
  int replans_rejected_ = 0;
  int overruns_ = 0;
};

}  // namespace hoverslam::guidance
