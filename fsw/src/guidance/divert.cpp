#include "hoverslam/guidance/divert.hpp"

#include <algorithm>
#include <cmath>

#include "hoverslam/guidance/pdg.hpp"
#include "hoverslam/guidance/pdg_planner.hpp"
#include "hoverslam/linalg.hpp"

namespace hoverslam::guidance {
namespace {

/// Time margin added to the computed planning latencies (one extra cycle each).
constexpr int kLatencyMarginCycles = 1;
/// Shortest time of flight a re-plan searches.
constexpr double kMinReplanTfS = 0.5;

}  // namespace

DivertGuidance::DivertGuidance(const DivertConfig& config) noexcept
    : config_(config), planner_(config.limits, config.weights, config.search) {
  config_.units_per_cycle = std::max(config_.units_per_cycle, 1);
  if (config_.first_plan_units_per_cycle <= 0) {
    config_.first_plan_units_per_cycle = config_.units_per_cycle;
  }
  // Worst-case planning time in cycles, from the planner's work bound: a search for the
  // first plan, a window search for a re-plan.
  const PdgSearchSettings& s = planner_.settings();
  const int first = config_.first_plan_units_per_cycle;
  const int search_cycles = (s.max_units() + first - 1) / first;
  config_.replan_evaluations = std::clamp(config_.replan_evaluations, 1, s.golden_evaluations);
  const int solve_cycles =
      (planner_.max_units_for(config_.replan_evaluations) + config_.units_per_cycle - 1) /
      config_.units_per_cycle;
  initial_latency_s_ = static_cast<double>(search_cycles + kLatencyMarginCycles) * config_.cycle_s;
  lookahead_s_ = static_cast<double>(solve_cycles + kLatencyMarginCycles) * config_.cycle_s;
}

void DivertGuidance::begin(const Vec3& hold_position_m, double mass_kg,
                           const Vec3& target_position_m, const Vec3& target_velocity_mps,
                           double now_s, const Vec3& hover_thrust_accel_mps2) noexcept {
  phase_ = DivertPhase::kPlanning;
  hold_ = hold_position_m;
  has_active_ = false;
  has_pending_ = false;
  replanning_ = false;
  has_completed_ = false;
  replans_ = 0;
  replans_rejected_ = 0;
  PdgInput in;
  in.position_m = hold_position_m;
  in.velocity_mps = Vec3{};
  // Hovering in wind holds a tilt: the plan's rate limit starts from that horizontal thrust.
  in.thrust_accel_mps2 = Vec3{hover_thrust_accel_mps2.x, hover_thrust_accel_mps2.y, 0.0};
  // Propellant burnt while hovering until the plan starts: m g / (Isp g0) per second.
  in.mass_kg = mass_kg * (1.0 - (initial_latency_s_ / config_.limits.isp_s));
  in.target_position_m = target_position_m;
  in.target_velocity_mps = target_velocity_mps;
  first_start_s_ = now_s + initial_latency_s_;
  planner_.request(in, first_start_s_);
}

void DivertGuidance::cancel() noexcept {
  planner_.cancel();
  phase_ = DivertPhase::kIdle;
  has_active_ = false;
  has_pending_ = false;
  replanning_ = false;
  has_completed_ = false;
}

DivertStatus DivertGuidance::update(double now_s, const Vec3& position_m, const Vec3& velocity_mps,
                                    double mass_kg) noexcept {
  DivertStatus st;
  const double g0 = config_.limits.g0_mps2;
  if (phase_ == DivertPhase::kIdle) {
    st.phase = phase_;
    st.reference.position_m = position_m;
    st.reference.thrust_accel_mps2 = Vec3{0.0, 0.0, g0};
    return st;
  }

  // 1. Planner work, bounded per cycle.
  if (planner_.busy()) {
    const int budget = phase_ == DivertPhase::kPlanning ? config_.first_plan_units_per_cycle
                                                        : config_.units_per_cycle;
    const bool done = planner_.step(budget);
    st.units = planner_.last_step_units();
    if (done) {
      has_completed_ = true;
      const PdgPlan& p = planner_.plan();
      if (p.feasible) {
        pending_ = p;
        has_pending_ = true;
      } else if (!has_active_) {
        phase_ = DivertPhase::kFailed;
        st.failed = true;
        st.reasons = p.reasons;
      } else {
        ++replans_rejected_;
        st.replan_rejected = true;
        st.reasons = p.reasons;
      }
      replanning_ = false;
    }
  }

  // 2. A finished plan takes over at its start time.
  if (has_pending_ && now_s >= pending_.t0_s) {
    active_ = pending_;
    has_active_ = true;
    has_pending_ = false;
    if (phase_ == DivertPhase::kPlanning) {
      phase_ = DivertPhase::kTracking;
      next_replan_s_ = now_s + config_.replan_period_s;
    }
    st.plan_started = true;
  }

  // 3. Reference.
  st.reference.position_m = hold_;
  st.reference.velocity_mps = Vec3{};
  st.reference.thrust_accel_mps2 = Vec3{0.0, 0.0, g0};
  st.reference.mass_kg = mass_kg;
  if (has_active_ && (phase_ == DivertPhase::kTracking || phase_ == DivertPhase::kArrived)) {
    const double tau = now_s - active_.t0_s;
    const PdgTrajectory& t = active_.trajectory;
    st.reference = t.sample(tau, g0);
    // Only the horizontal part leads: the attitude loop lags, the throttle hardly does.
    const Vec3 ahead = t.sample(tau + config_.thrust_lead_s, g0).thrust_accel_mps2;
    st.reference.thrust_accel_mps2.x = ahead.x;
    st.reference.thrust_accel_mps2.y = ahead.y;
    st.time_to_go_s = std::max(t.tf_s - tau, 0.0);
    if (tau >= t.tf_s) {
      phase_ = DivertPhase::kArrived;
      has_pending_ = false;
      planner_.cancel();
      replanning_ = false;
    }
  }

  // 4. Re-plan.
  if (phase_ == DivertPhase::kTracking && !replanning_ && !has_pending_ &&
      now_s >= next_replan_s_ && st.time_to_go_s - lookahead_s_ > config_.replan_min_time_to_go_s) {
    schedule_replan(now_s, position_m, velocity_mps, mass_kg);
    next_replan_s_ = now_s + config_.replan_period_s;
  }
  st.phase = phase_;
  return st;
}

void DivertGuidance::schedule_replan(double now_s, const Vec3& position_m, const Vec3& velocity_mps,
                                     double mass_kg) noexcept {
  const double g0 = config_.limits.g0_mps2;
  const PdgTrajectory& t = active_.trajectory;
  const double tau_now = now_s - active_.t0_s;
  const double tau_start = tau_now + lookahead_s_;
  const PdgSample a = t.sample(tau_now, g0);
  const PdgSample b = t.sample(tau_start, g0);
  // The state at the re-plan start: today's estimate carried along the active plan.
  PdgInput in = active_.input;
  in.position_m = position_m + (b.position_m - a.position_m);
  in.velocity_mps = velocity_mps + (b.velocity_mps - a.velocity_mps);
  in.mass_kg = mass_kg - (a.mass_kg - b.mass_kg);
  // The new plan continues the thrust direction of the active one (rate limit).
  in.thrust_accel_mps2 = b.thrust_accel_mps2;
  const bool below_cone = glide_slope_deficit_m(config_.limits, in.position_m,
                                                in.target_position_m) >
                          config_.search.glide_slope_tol_m;
  in.glide_slope_from_s = below_cone ? config_.replan_glide_recovery_s : 0.0;
  const double tf_left = t.tf_s - tau_start;
  const double lo = std::max(tf_left - config_.replan_tf_back_s, kMinReplanTfS);
  planner_.request_window(in, now_s + lookahead_s_, lo, lo + config_.replan_tf_window_s,
                          config_.replan_evaluations,
                          config_.replan_solve_at_time_left ? tf_left : 0.0);
  replanning_ = true;
  ++replans_;
}

}  // namespace hoverslam::guidance
