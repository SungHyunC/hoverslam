#pragma once

// LAND_AT guidance: what the flight computer flies in DIVERT and TERMINAL_DESCENT.
//
//   accept    check_target(): necessary conditions only, cheap enough for the cycle the
//             command arrives in (docs/fsw/guidance.md, "Accepting LAND_AT"). A target it
//             passes may still turn out infeasible once the full plan is solved.
//   DIVERT    DivertGuidance: hold the hover while the first plan is computed, then fly the
//             plan (with re-plans) to the gate, gate_height_m above the pad, at rest. The
//             gate is reached when the plan has ended and the vehicle is within
//             gate_radius_m of the point above the pad and slower than gate_speed_mps.
//   TERMINAL  a vertical descent onto the pad (the stage-1 DESCENT profile: descent rate
//             proportional to height, touchdown_speed_mps for the last metre) while the same
//             tracker, its wind integrator carried over from DIVERT, nulls the horizontal
//             error over the pad centre.
//   abandon   the first plan infeasible, the solver failing, the first plan not ready at its
//             handoff cycle (real-time pacing), or the gate not reached within
//             gate_timeout_s of the plan's end: abandon() reports why (DIVERT_ABANDONED).
//
// Everything is fixed-size; no allocation, no exceptions.

#include <array>
#include <cstddef>
#include <cstdint>

#include "hoverslam/guidance/divert.hpp"
#include "hoverslam/guidance/pdg.hpp"
#include "hoverslam/guidance/tracker.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/state_access.hpp"

namespace hoverslam::guidance {

struct LandAtConfig {
  DivertConfig divert;           ///< Plan limits, weights, search and re-plan settings.
  TrackerConfig tracker;         ///< Tracking law (DIVERT and TERMINAL_DESCENT).
  double com_height_m = 3.0;     ///< CoM above the landing-gear base, upright.
  double gate_height_m = 8.0;    ///< Base height of the gate above the pad.
  double gate_radius_m = 1.0;    ///< Horizontal capture radius of the gate.
  double gate_speed_mps = 0.5;   ///< Capture speed of the gate.
  double gate_timeout_s = 10.0;  ///< After the plan ends, time allowed to capture the gate.
  // Terminal descent profile (the stage-1 DESCENT law).
  double descent_speed_mps = 2.0;
  double descent_gain_per_s = 0.5;
  double touchdown_speed_mps = 0.5;
  double descent_accel_mps2 = 1.0;
  double off_pad_height_m = 0.2;  ///< Integrators run only above this base height.
};

/// Time the terminal-descent profile of `config` takes from a base height and vertical speed
/// to the ground, s (the profile alone, without tracking lag). Used for time_to_go and for
/// the propellant the terminal descent needs.
[[nodiscard]] double descent_profile_time_s(const LandAtConfig& config, double height_m,
                                            double vz_mps) noexcept;

/// Why DIVERT gave up (TelemetryEvent.value of DIVERT_ABANDONED, docs/icd.md section 7.1).
enum class AbandonReason : std::uint8_t {
  kNone = 0,
  kInfeasible = 1,     ///< The first full plan found no feasible trajectory.
  kSolverFailure = 2,  ///< The first plan's solver failed or its input was invalid.
  kNavDegraded = 3,    ///< nav_status DEGRADED (decided by the flight computer).
  kGateTimeout = 4,    ///< The gate was not captured within gate_timeout_s.
  kPlannerOverrun = 5,  ///< The first plan was not ready at its handoff cycle (real time).
  /// The IMU or GNSS down to one usable unit or none (SENSOR_REDUNDANCY_LOW, docs/fdir.md
  /// section 3.6; decided by the flight computer).
  kSensorRedundancy = 6,
};

struct LandAtCommand {
  Vec3 thrust_dir_world{0.0, 0.0, 1.0};  ///< For the attitude controller.
  double throttle = 0.0;
  double max_tilt_rad = 0.0;  ///< Tilt limit for the attitude controller.
  bool at_gate = false;       ///< DIVERT: the gate is captured (-> TERMINAL_DESCENT).
  AbandonReason abandon = AbandonReason::kNone;
  int units = 0;  ///< Planner work units done in this cycle (inline planning only).
  /// Wall time this cycle blocked for its plan at a handoff (as-fast-as-possible pacing), ns;
  /// a statistic, never used in a decision.
  std::int64_t plan_wait_ns = 0;
  /// A plan was not ready at its handoff cycle (PLANNER_OVERRUN; real-time pacing only):
  /// 1 the first plan, 2 a re-plan; 0 none.
  int planner_overrun = 0;
};

/// Up to 20 base-centre points of the trajectory being flown (GuidancePlan, icd.md 7).
struct PlanPoints {
  static constexpr std::size_t kMax = 20;
  std::size_t count = 0;
  std::array<double, kMax> time_s{};
  std::array<Vec3, kMax> base_position_m{};
};

class LandAtGuidance {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  LandAtGuidance(const LandAtConfig& config, double max_thrust_n, double throttle_min,
                 double throttle_max) noexcept;

  /// Necessary conditions for a feasible plan from the state (CoM position, velocity, mass)
  /// to `pad_position_m`: PdgReason bits, 0 if the target may be reachable. Never rejects a
  /// target the full plan could reach (docs/fsw/guidance.md lists the bounds).
  [[nodiscard]] std::uint8_t check_target(const Vec3& position_m, const Vec3& velocity_mps,
                                          double mass_kg,
                                          const Vec3& pad_position_m) const noexcept;

  /// Starts a divert to the pad: hold `position_m` and plan from it. `hover_thrust_accel_mps2`
  /// is the hover's thrust acceleration (world frame), whose horizontal part starts the plan.
  void begin(std::uint8_t pad_id, const Vec3& pad_position_m, const Vec3& position_m,
             double mass_kg, double now_s, const Vec3& hover_thrust_accel_mps2 = Vec3{}) noexcept;
  /// Ends the divert (another mode took over).
  void cancel() noexcept;
  [[nodiscard]] bool active() const noexcept { return active_; }

  /// One cycle in DIVERT (`terminal` false) or TERMINAL_DESCENT (`terminal` true; the first
  /// terminal cycle starts the descent profile from `base_height_m`). CoM position and
  /// velocity estimates, mass estimate, base height, body +z axis in the world frame.
  [[nodiscard]] LandAtCommand update(bool terminal, double now_s, const Vec3& position_m,
                                     const Vec3& velocity_mps, double mass_kg, double base_height_m,
                                     const Vec3& body_z_world, double dt) noexcept;

  // --- Telemetry (docs/icd.md section 7) -----------------------------------------------
  [[nodiscard]] std::uint8_t pad_id() const noexcept { return pad_id_; }
  [[nodiscard]] msgs::GuidanceStatus status() const noexcept;
  /// Id of the plan being flown (increments with every plan adopted since boot); 0: none.
  [[nodiscard]] std::uint32_t plan_id() const noexcept { return active_ ? plan_id_ : 0; }
  /// MET of the time origin of the plan being flown.
  [[nodiscard]] double plan_t0_s() const noexcept;
  [[nodiscard]] double time_to_go_s() const noexcept { return time_to_go_s_; }
  /// TERMINAL_DESCENT's height reference, the base height above the world origin (the pad's
  /// height plus the profile's, which keeps going down at touchdown speed below the pad), or
  /// `fallback` before TERMINAL_DESCENT has begun.
  [[nodiscard]] double terminal_height_ref_m(double fallback) const noexcept {
    return active_ && terminal_started_ ? pad_.z + height_ref_ : fallback;
  }
  [[nodiscard]] bool predicted_touchdown(Vec3& base_position_m) const noexcept;
  /// Points of the plan being flown, ending with the planned touchdown. False without a plan.
  [[nodiscard]] bool plan_points(PlanPoints& out) const noexcept;

  [[nodiscard]] const DivertGuidance& divert() const noexcept { return divert_; }
  /// The planner thread and the handoff mode (DivertGuidance).
  bool start_planner_thread(std::size_t stack_bytes, int nice_increment) noexcept {
    return divert_.start_planner_thread(stack_bytes, nice_increment);
  }
  void stop_planner_thread() noexcept { divert_.stop_planner_thread(); }
  void set_wait_for_plans(bool wait) noexcept { divert_.set_wait_for_plans(wait); }
  void set_handoff_decision(DivertGuidance::HandoffDecision d) noexcept {
    divert_.set_handoff_decision(d);
  }
  /// Tests only: PlanWorker::hold_for_test (a planner overrun on demand).
  void hold_planner_for_test(bool held) noexcept { divert_.worker_for_test().hold_for_test(held); }
  [[nodiscard]] const LandAtConfig& config() const noexcept { return config_; }
  /// Propellant the active plan still burns from `now_s` to its end (its mass profile), kg;
  /// false without an active plan.
  [[nodiscard]] bool plan_propellant_left_kg(double now_s, double& kg) const noexcept;
  /// Duration of the terminal descent from the gate (profile only), s.
  [[nodiscard]] double terminal_duration_s() const noexcept { return terminal_duration_s_; }

 private:
  [[nodiscard]] double descend_profile(double dt) noexcept;
  [[nodiscard]] double profile_time_from(double height_m, double vz_mps) const noexcept;

  LandAtConfig config_;
  DivertGuidance divert_;
  PlanTracker tracker_;
  double g0_;
  double terminal_duration_s_ = 0.0;

  bool active_ = false;
  bool terminal_started_ = false;
  std::uint8_t pad_id_ = 0;
  Vec3 pad_;
  std::uint32_t plan_id_ = 0;
  std::uint32_t next_plan_id_ = 1;
  double arrived_s_ = -1.0;
  double time_to_go_s_ = 0.0;
  // Terminal descent reference (base height).
  double height_ref_ = 0.0;
  double vz_ref_ = 0.0;
  double az_ref_ = 0.0;
};

}  // namespace hoverslam::guidance
