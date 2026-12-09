#include "hoverslam/guidance/land_at.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "hoverslam/guidance/divert.hpp"
#include "hoverslam/guidance/pdg.hpp"
#include "hoverslam/guidance/pdg_planner.hpp"
#include "hoverslam/guidance/tracker.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"

namespace hoverslam::guidance {
namespace {

/// Plan reasons that mean the solver, not the target, failed.
constexpr std::uint8_t kSolverReasons = kPdgSolverFailure | kPdgInvalidInput;

/// Below this acceleration a direction gives no time bound (0 is a valid lower bound).
constexpr double kMinBoundAccel = 1e-6;
/// Step of the terminal-profile time estimate.
constexpr double kProfileStepS = 0.02;
/// Longest terminal profile the estimate integrates (far beyond any real descent).
constexpr double kMaxProfileS = 120.0;

/// Shortest time to cover `distance` with speed `speed` already along it at best and an
/// acceleration of at most `accel`: distance <= speed t + accel t^2 / 2. A lower bound on the
/// flight time whatever the end state (0 when `accel` gives no bound).
double min_time(double distance, double speed, double accel) noexcept {
  if (!(distance > 0.0)) {
    return 0.0;
  }
  if (!(accel > kMinBoundAccel)) {
    return 0.0;
  }
  const double v = std::max(speed, 0.0);
  return (std::sqrt((v * v) + (2.0 * accel * distance)) - v) / accel;
}

}  // namespace

LandAtGuidance::LandAtGuidance(const LandAtConfig& config, double max_thrust_n, double throttle_min,
                               double throttle_max) noexcept
    : config_(config),
      divert_(config.divert),
      tracker_(config.tracker, config.divert.limits.g0_mps2, max_thrust_n, throttle_min,
               throttle_max),
      g0_(config.divert.limits.g0_mps2),
      terminal_duration_s_(profile_time_from(config.gate_height_m, 0.0)) {}

std::uint8_t LandAtGuidance::check_target(const Vec3& position_m, const Vec3& velocity_mps,
                                          double mass_kg,
                                          const Vec3& pad_position_m) const noexcept {
  const PdgLimits& lim = config_.divert.limits;
  PdgInput in;
  in.position_m = position_m;
  in.velocity_mps = velocity_mps;
  in.mass_kg = mass_kg;
  in.target_position_m =
      pad_position_m + Vec3{0.0, 0.0, config_.gate_height_m + config_.com_height_m};
  if (!valid_pdg_input(lim, in)) {
    return kPdgInvalidInput;
  }
  std::uint8_t reasons = 0;
  // A first plan must start inside the glide-slope cone over the gate: the planner refuses
  // a start below it with the same test (a policy refusal, not a feasibility bound).
  if (glide_slope_deficit_m(lim, position_m, in.target_position_m) >
      config_.divert.search.glide_slope_tol_m) {
    reasons |= kPdgGlideSlope;
  }
  if (mass_kg <= lim.min_final_mass_kg) {
    // At the floor already: the bounds below need a start above it.
    return static_cast<std::uint8_t>(reasons | kPdgPropellant);
  }
  // Time bound. With thrust T <= T_max and mass m >= m_min, the horizontal acceleration is
  // at most T_max sin(theta) / m_min; the vertical one at most T_max / m_min - g upward and,
  // since T_z >= T_min cos(theta) and m <= m0, at most g - T_min cos(theta) / m0 downward.
  const double a_h = lim.thrust_max_n * std::sin(lim.max_tilt_rad) / lim.min_final_mass_kg;
  const double a_up = (lim.thrust_max_n / lim.min_final_mass_kg) - lim.g0_mps2;
  const double a_dn = lim.g0_mps2 - (lim.thrust_min_n * std::cos(lim.max_tilt_rad) / mass_kg);
  const Vec3 d = in.target_position_m - position_m;
  const double t_h =
      min_time(hypot2(d.x, d.y), hypot2(velocity_mps.x, velocity_mps.y), a_h);
  const double t_v =
      d.z > 0.0 ? min_time(d.z, velocity_mps.z, a_up) : min_time(-d.z, -velocity_mps.z, a_dn);
  const double t_min = std::max(t_h, t_v);
  if (t_min > config_.divert.search.tf_max_s) {
    reasons |= kPdgUnreachable;  // beyond the planner's longest time of flight
  }
  // Thrust floor near the weight. When T_min cos(theta) >= m0 g, no thrust the plan may use
  // accelerates the vehicle downward (the mass only falls), so it can descend only as far as
  // its present sink rate carries it while it is braked at a_dn: no descending plan exists.
  if (d.z < 0.0 && !(a_dn > 0.0)) {
    const double sink = std::max(-velocity_mps.z, 0.0);
    const double brake = std::max(-a_dn, kMinBoundAccel);
    if (-d.z > (sink * sink) / (2.0 * brake)) {
      reasons |= kPdgUnreachable;
    }
  }
  // Propellant bound. Over a flight of tf >= t_min, the thrust acceleration integrates to at
  // least  integral u_z = (v_f,z - v_0,z) + g tf  and to at least T_min tf / m0, and the mass
  // falls as m_f = m0 exp(-integral ||u|| / (Isp g0)).
  const double t = std::max(t_min, 0.0);
  const double dv = std::max((-velocity_mps.z) + (lim.g0_mps2 * t),
                             lim.thrust_min_n * t / mass_kg);  // target velocity is 0
  const double m_f = mass_kg * std::exp(-dv / (lim.isp_s * lim.g0_mps2));
  if (m_f < lim.min_final_mass_kg) {
    reasons |= kPdgPropellant;
  }
  return reasons;
}

void LandAtGuidance::begin(std::uint8_t pad_id, const Vec3& pad_position_m, const Vec3& position_m,
                           double mass_kg, double now_s,
                           const Vec3& hover_thrust_accel_mps2) noexcept {
  active_ = true;
  terminal_started_ = false;
  pad_id_ = pad_id;
  pad_ = pad_position_m;
  plan_id_ = 0;
  arrived_s_ = -1.0;
  tracker_.reset();
  const Vec3 gate = pad_ + Vec3{0.0, 0.0, config_.gate_height_m + config_.com_height_m};
  divert_.begin(position_m, mass_kg, gate, Vec3{}, now_s, hover_thrust_accel_mps2);
  time_to_go_s_ = divert_.initial_latency_s() + terminal_duration_s_;
}

void LandAtGuidance::cancel() noexcept {
  divert_.cancel();
  active_ = false;
  terminal_started_ = false;
  plan_id_ = 0;
  time_to_go_s_ = 0.0;
}

namespace {

/// One step of the terminal-descent profile: the descent-rate reference follows
/// descent_gain_per_s x height between touchdown_speed_mps and descent_speed_mps, changing by
/// at most descent_accel_mps2.
double profile_step(const LandAtConfig& c, double h, double vz, double dt) noexcept {
  const double speed = std::clamp(c.descent_gain_per_s * std::max(h, 0.0), c.touchdown_speed_mps,
                                  c.descent_speed_mps);
  const double dv_max = c.descent_accel_mps2 * dt;
  return std::clamp(-speed - vz, -dv_max, dv_max);
}

}  // namespace

double LandAtGuidance::descend_profile(double dt) noexcept {
  const double dv = profile_step(config_, height_ref_, vz_ref_, dt);
  vz_ref_ += dv;
  height_ref_ += vz_ref_ * dt;
  return dv / dt;
}

double descent_profile_time_s(const LandAtConfig& config, double height_m, double vz_mps) noexcept {
  // Integrates the profile of LandAtGuidance::descend_profile until the reference reaches
  // the ground.
  double h = height_m;
  double v = vz_mps;
  double t = 0.0;
  if (!std::isfinite(h) || !std::isfinite(v)) {
    return 0.0;
  }
  while (h > 0.0 && t < kMaxProfileS) {
    v += profile_step(config, h, v, kProfileStepS);
    h += v * kProfileStepS;
    t += kProfileStepS;
  }
  return t;
}

double LandAtGuidance::profile_time_from(double height_m, double vz_mps) const noexcept {
  return descent_profile_time_s(config_, height_m, vz_mps);
}

LandAtCommand LandAtGuidance::update(bool terminal, double now_s, const Vec3& position_m,
                                     const Vec3& velocity_mps, double mass_kg, double base_height_m,
                                     const Vec3& body_z_world, double dt) noexcept {
  LandAtCommand cmd;
  cmd.max_tilt_rad = config_.tracker.max_tilt_rad;
  PdgSample ref;
  if (!terminal) {
    const DivertStatus st = divert_.update(now_s, position_m, velocity_mps, mass_kg);
    cmd.units = st.units;
    cmd.plan_wait_ns = st.wait_ns;  // this cycle's handoff only
    if (st.planner_overrun) {
      cmd.planner_overrun = st.failed ? 1 : 2;  // the first plan, or a re-plan
    }
    if (st.plan_started) {
      plan_id_ = next_plan_id_++;
    }
    if (st.failed) {
      const PdgPlan* p = divert_.last_completed();
      const bool solver = p == nullptr || (p->reasons & kSolverReasons) != 0;
      if (st.planner_overrun) {
        cmd.abandon = AbandonReason::kPlannerOverrun;
      } else {
        cmd.abandon = solver ? AbandonReason::kSolverFailure : AbandonReason::kInfeasible;
      }
    }
    ref = st.reference;
    // Before the first plan flies: the time until it starts.
    double to_gate = st.time_to_go_s;
    if (!divert_.has_plan()) {
      to_gate = std::max(divert_.first_plan_start_s() - now_s, 0.0);
    }
    time_to_go_s_ = to_gate + terminal_duration_s_;
    if (st.phase == DivertPhase::kArrived) {
      if (arrived_s_ < 0.0) {
        arrived_s_ = now_s;
      }
      const Vec3 gate = ref.position_m;
      const double miss = hypot2(position_m.x - gate.x, position_m.y - gate.y);
      cmd.at_gate = miss < config_.gate_radius_m && norm(velocity_mps) < config_.gate_speed_mps;
      if (!cmd.at_gate && now_s - arrived_s_ > config_.gate_timeout_s) {
        cmd.abandon = AbandonReason::kGateTimeout;
      }
    }
  } else {
    if (!terminal_started_) {
      terminal_started_ = true;
      height_ref_ = base_height_m;
      vz_ref_ = velocity_mps.z;
      az_ref_ = 0.0;
    }
    az_ref_ = descend_profile(dt);
    ref.position_m = Vec3{pad_.x, pad_.y, pad_.z + height_ref_ + config_.com_height_m};
    ref.velocity_mps = Vec3{0.0, 0.0, vz_ref_};
    ref.thrust_accel_mps2 = Vec3{0.0, 0.0, g0_ + az_ref_};
    ref.mass_kg = mass_kg;
    time_to_go_s_ = profile_time_from(height_ref_, vz_ref_);
  }
  const bool integrate = base_height_m > config_.off_pad_height_m;
  const TrackerOutput out =
      tracker_.update(ref, position_m, velocity_mps, mass_kg, body_z_world, integrate, dt);
  cmd.thrust_dir_world = out.thrust_dir_world;
  cmd.throttle = out.throttle;
  return cmd;
}

msgs::GuidanceStatus LandAtGuidance::status() const noexcept {
  if (!active_) {
    return msgs::GuidanceStatus::kNone;
  }
  const PdgPlan* p = divert_.last_completed();
  if (p == nullptr) {
    return msgs::GuidanceStatus::kNone;  // the first plan is still being computed
  }
  if (p->feasible) {
    return p->converged ? msgs::GuidanceStatus::kSolved : msgs::GuidanceStatus::kSuboptimal;
  }
  if ((p->reasons & kSolverReasons) != 0) {
    return msgs::GuidanceStatus::kFailed;
  }
  return msgs::GuidanceStatus::kInfeasible;
}

double LandAtGuidance::plan_t0_s() const noexcept {
  return divert_.has_plan() ? divert_.active_plan().t0_s : 0.0;
}

bool LandAtGuidance::plan_propellant_left_kg(double now_s, double& kg) const noexcept {
  if (!active_ || !divert_.has_plan()) {
    return false;
  }
  const PdgPlan& p = divert_.active_plan();
  const PdgTrajectory& t = p.trajectory;
  const double m_now = t.sample(now_s - p.t0_s, g0_).mass_kg;
  kg = std::max(m_now - element(t.mass_kg, PdgTrajectory::kN), 0.0);
  return true;
}

bool LandAtGuidance::predicted_touchdown(Vec3& base_position_m) const noexcept {
  if (!active_ || !divert_.has_plan()) {
    return false;
  }
  const PdgTrajectory& t = divert_.active_plan().trajectory;
  const Vec3& end = element(t.position_m, PdgTrajectory::kN);
  base_position_m = Vec3{end.x, end.y, pad_.z};
  return true;
}

bool LandAtGuidance::plan_points(PlanPoints& out) const noexcept {
  out = PlanPoints{};
  if (plan_id() == 0 || !divert_.has_plan()) {
    return false;
  }
  const PdgTrajectory& t = divert_.active_plan().trajectory;
  // Every second node (0, 2, ..., N: 11 points), then the touchdown below the gate.
  const Vec3 base_offset{0.0, 0.0, config_.com_height_m};
  for (std::size_t k = 0; k <= PdgTrajectory::kN && out.count + 1 < PlanPoints::kMax; k += 2) {
    element(out.time_s, out.count) = static_cast<double>(k) * t.dt_s;
    element(out.base_position_m, out.count) = element(t.position_m, k) - base_offset;
    ++out.count;
  }
  const Vec3& gate = element(t.position_m, PdgTrajectory::kN);
  element(out.time_s, out.count) = t.tf_s + terminal_duration_s_;
  element(out.base_position_m, out.count) = Vec3{gate.x, gate.y, pad_.z};
  ++out.count;
  return true;
}

}  // namespace hoverslam::guidance
