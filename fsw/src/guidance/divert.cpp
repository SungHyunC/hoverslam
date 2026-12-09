#include "hoverslam/guidance/divert.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "hoverslam/guidance/pdg.hpp"
#include "hoverslam/guidance/pdg_planner.hpp"
#include "hoverslam/guidance/plan_worker.hpp"
#include "hoverslam/linalg.hpp"

namespace hoverslam::guidance {
namespace {

/// Shortest time of flight a re-plan searches.
constexpr double kMinReplanTfS = 0.5;

/// The configuration with its handoff cycles and re-plan evaluations in range.
DivertConfig sanitized(DivertConfig c) noexcept {
  c.first_plan_handoff_cycles = std::max(c.first_plan_handoff_cycles, 1);
  c.replan_handoff_cycles = std::max(c.replan_handoff_cycles, 1);
  // The planner runs at least 2 golden-section evaluations (PdgPlanner).
  c.replan_evaluations =
      std::clamp(c.replan_evaluations, 1, std::max(c.search.golden_evaluations, 2));
  return c;
}

}  // namespace

DivertGuidance::DivertGuidance(const DivertConfig& config) noexcept
    : config_(sanitized(config)),
      worker_(config.limits, config.weights, config.search),
      // The fixed handoff latencies: the plan starts where the loop takes it.
      initial_latency_s_(static_cast<double>(config_.first_plan_handoff_cycles) *
                         config_.cycle_s),
      lookahead_s_(static_cast<double>(config_.replan_handoff_cycles) * config_.cycle_s) {}

std::int64_t DivertGuidance::cycle_index(double now_s) const noexcept {
  return std::llround(now_s / config_.cycle_s);
}

void DivertGuidance::post(const PlanRequest& request, double now_s, int handoff_cycles) noexcept {
  worker_.post(request);
  due_cycle_ = cycle_index(now_s) + handoff_cycles;
  outstanding_ = true;
}

void DivertGuidance::begin(const Vec3& hold_position_m, double mass_kg,
                           const Vec3& target_position_m, const Vec3& target_velocity_mps,
                           double now_s, const Vec3& hover_thrust_accel_mps2) noexcept {
  phase_ = DivertPhase::kPlanning;
  hold_ = hold_position_m;
  has_active_ = false;
  replanning_ = false;
  has_completed_ = false;
  replans_ = 0;
  replans_rejected_ = 0;
  overruns_ = 0;
  PlanRequest r;
  PdgInput& in = r.input;
  in.position_m = hold_position_m;
  in.velocity_mps = Vec3{};
  // Hovering in wind holds a tilt: the plan's rate limit starts from that horizontal thrust.
  in.thrust_accel_mps2 = Vec3{hover_thrust_accel_mps2.x, hover_thrust_accel_mps2.y, 0.0};
  // Propellant burnt while hovering until the plan starts: m g / (Isp g0) per second.
  in.mass_kg = mass_kg * (1.0 - (initial_latency_s_ / config_.limits.isp_s));
  in.target_position_m = target_position_m;
  in.target_velocity_mps = target_velocity_mps;
  first_start_s_ = now_s + initial_latency_s_;
  r.t0_s = first_start_s_;
  post(r, now_s, config_.first_plan_handoff_cycles);
}

void DivertGuidance::cancel() noexcept {
  worker_.cancel();
  outstanding_ = false;
  phase_ = DivertPhase::kIdle;
  has_active_ = false;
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

  // 1. The handoff: at its fixed cycle, the request's plan is taken and starts now.
  if (outstanding_ && cycle_index(now_s) >= due_cycle_) {
    outstanding_ = false;
    replanning_ = false;
    // Real-time triplex: the voter's stamped decision, so every replica takes the same branch.
    const bool taken = decision_ != HandoffDecision::kLate &&
                       worker_.take(wait_for_plans_ || decision_ == HandoffDecision::kTake, last_);
    st.wait_ns = worker_.last_wait_ns();
    if (taken) {
      has_completed_ = true;
      st.units = worker_.threaded() ? 0 : last_.units;
      if (last_.feasible) {
        active_ = last_;
        has_active_ = true;
        if (phase_ == DivertPhase::kPlanning) {
          phase_ = DivertPhase::kTracking;
          next_replan_s_ = now_s + config_.replan_period_s;
        }
        st.plan_started = true;
      } else if (!has_active_) {
        phase_ = DivertPhase::kFailed;
        st.failed = true;
        st.reasons = last_.reasons;
      } else {
        ++replans_rejected_;
        st.replan_rejected = true;
        st.reasons = last_.reasons;
      }
    } else {
      // Planner overrun (real-time pacing): the plan would start late from a stale state, so
      // the request is abandoned. Without a plan the divert fails; with one it is kept.
      worker_.cancel();
      ++overruns_;
      st.planner_overrun = true;
      if (!has_active_) {
        phase_ = DivertPhase::kFailed;
        st.failed = true;
      }
    }
  }

  // 2. Reference.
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
      worker_.cancel();
      outstanding_ = false;
      replanning_ = false;
    }
  }

  // 3. Re-plan.
  if (phase_ == DivertPhase::kTracking && !replanning_ && now_s >= next_replan_s_ &&
      st.time_to_go_s - lookahead_s_ > config_.replan_min_time_to_go_s) {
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
  PlanRequest r;
  PdgInput& in = r.input;
  in = active_.input;
  in.position_m = position_m + (b.position_m - a.position_m);
  in.velocity_mps = velocity_mps + (b.velocity_mps - a.velocity_mps);
  in.mass_kg = mass_kg - (a.mass_kg - b.mass_kg);
  // The new plan continues the thrust direction of the active one (rate limit).
  in.thrust_accel_mps2 = b.thrust_accel_mps2;
  const bool below_cone =
      glide_slope_deficit_m(config_.limits, in.position_m, in.target_position_m) >
      config_.search.glide_slope_tol_m;
  in.glide_slope_from_s = below_cone ? config_.replan_glide_recovery_s : 0.0;
  const double tf_left = t.tf_s - tau_start;
  const double lo = std::max(tf_left - config_.replan_tf_back_s, kMinReplanTfS);
  r.t0_s = now_s + lookahead_s_;
  r.window = true;
  r.tf_lo_s = lo;
  r.tf_hi_s = lo + config_.replan_tf_window_s;
  r.evaluations = config_.replan_evaluations;
  r.anchor_tf_s = config_.replan_solve_at_time_left ? tf_left : 0.0;
  post(r, now_s, config_.replan_handoff_cycles);
  replanning_ = true;
  ++replans_;
}

}  // namespace hoverslam::guidance
