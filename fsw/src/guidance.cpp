#include "hoverslam/guidance.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <numbers>

#include "hoverslam/config.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"

namespace hoverslam {
namespace {

/// Base height above which the vehicle is considered off the pad (integrator enable).
constexpr double kOffPadHeightM = 0.2;
constexpr double kInf = std::numeric_limits<double>::infinity();

}  // namespace

double Guidance::shape(double target, double max_speed, double max_accel, double dt, double& pos,
                       double& vel) noexcept {
  const double error = target - pos;
  const double dv_max = max_accel * dt;
  if (std::abs(error) <= dv_max * dt && std::abs(vel) <= dv_max) {
    // Close enough to stop within one step: settle exactly on the target.
    const double accel = -vel / dt;
    pos = target;
    vel = 0.0;
    return accel;
  }
  // Fastest speed for this step from which the discrete reference can still stop at the
  // target: moving m steps of dv_max after this one covers dt * dv_max * m (m + 1) / 2, so
  // m <= (sqrt(1 + 8 |e| / (dt dv_max)) - 1) / 2. (Continuous limit: sqrt(2 a |e|).)
  const double stop_speed =
      dv_max * (std::sqrt(1.0 + (8.0 * std::abs(error) / (dt * dv_max))) - 1.0) / 2.0;
  const double desired = std::copysign(std::min(max_speed, stop_speed), error);
  const double dv = std::clamp(desired - vel, -dv_max, dv_max);
  vel += dv;
  pos += vel * dt;
  return dv / dt;
}

void Guidance::descend(double max_speed, double accel_mps2, double dt) noexcept {
  const double speed = std::clamp(config_.descent_gain_per_s * std::max(height_ref_, 0.0),
                                  config_.touchdown_speed_mps,
                                  std::max(max_speed, config_.touchdown_speed_mps));
  const double dv_max = accel_mps2 * dt;
  const double dv = std::clamp(-speed - vz_ref_, -dv_max, dv_max);
  vz_ref_ += dv;
  az_ref_ = dv / dt;
  height_ref_ += vz_ref_ * dt;
}

void Guidance::land_here(double mode_speed_mps, const Vec3& position, double dt) noexcept {
  if (arresting_) {
    hold_ = position;  // the hold point follows the vehicle; it stays where the arrest ends
    descend(std::min(abort_.arrest_descent_speed_mps, mode_speed_mps),
            arrest_limited_ ? config_.descent_accel_mps2 : abort_.arrest_descent_accel_mps2, dt);
  } else {
    descend(mode_speed_mps, config_.descent_accel_mps2, dt);
  }
}

GuidanceOutput Guidance::update(msgs::FlightMode mode, bool entered, double time_in_mode_s,
                                double target_height_m, double height, double vz,
                                const Vec3& position, double dt) noexcept {
  using msgs::FlightMode;
  GuidanceOutput out;
  const bool airborne_mode = mode == FlightMode::kAscent || mode == FlightMode::kHover ||
                             mode == FlightMode::kDescent || mode == FlightMode::kAbort ||
                             mode == FlightMode::kDivert || mode == FlightMode::kTerminalDescent;
  if (!airborne_mode) {
    // Engine off: keep the references on the measured state so the next entry is bumpless.
    height_ref_ = height;
    vz_ref_ = 0.0;
    az_ref_ = 0.0;
    hold_ = position;
    out.height_ref_m = height_ref_;
    out.hold_position_m = hold_;
    return out;
  }

  if (entered && mode == FlightMode::kAscent) {
    height_ref_ = std::max(height, 0.0);
    vz_ref_ = 0.0;
    hold_ = position;
  }
  if (entered && mode == FlightMode::kAbort) {
    // Start the abort profile from the measured state; hold the current horizontal position.
    height_ref_ = height;
    vz_ref_ = vz;
    hold_ = position;
  }

  az_ref_ = 0.0;
  switch (mode) {
    case FlightMode::kAscent:
      if (time_in_mode_s >= config_.spool_up_s) {
        az_ref_ = shape(target_height_m, config_.ascent_speed_mps, config_.ascent_accel_mps2, dt,
                        height_ref_, vz_ref_);
      }
      break;
    case FlightMode::kHover:
      az_ref_ = shape(target_height_m, config_.ascent_speed_mps, config_.ascent_accel_mps2, dt,
                      height_ref_, vz_ref_);
      break;
    case FlightMode::kDescent:
      land_here(config_.descent_speed_mps, position, dt);
      break;
    case FlightMode::kDivert:
    case FlightMode::kTerminalDescent:
      // LAND_AT guidance flies these modes (guidance/land_at.hpp). The references follow the
      // measured state so that DESCENT, entered when a divert is abandoned, starts bumplessly
      // where the vehicle is.
      height_ref_ = height;
      vz_ref_ = vz;
      hold_ = position;
      break;
    case FlightMode::kAbort:
      land_here(config_.abort_descent_speed_mps, position, dt);
      break;
    case FlightMode::kBoot:
    case FlightMode::kIdle:
    case FlightMode::kArmed:
    case FlightMode::kLanded:
      break;
  }

  out.engine_on = true;
  out.control_active = true;
  out.integrate = height > kOffPadHeightM;
  out.height_ref_m = height_ref_;
  out.vz_ref_mps = vz_ref_;
  out.az_ref_mps2 = az_ref_;
  out.hold_position_m = hold_;
  return out;
}

bool AbortArrest::update(bool land_here, bool restart, double horizontal_mps, double met_s,
                         bool limit) noexcept {
  // A restart above the entry speed wins over the exit test.
  if (land_here && restart && horizontal_mps > config_.arrest_enter_speed_mps) {
    active_ = true;
    limited_ = limit;
    start_met_s_ = met_s;
  } else if (!land_here || (active_ && (horizontal_mps < config_.arrest_exit_speed_mps ||
                                        met_s - start_met_s_ >= config_.arrest_timeout_s))) {
    active_ = false;
    limited_ = false;
  } else {
    limited_ = active_ && (limited_ || limit);
  }
  return active_;
}

Vec3 AbortArrest::lateral_accel(const Vec3& v, double accel_limit_mps2) const noexcept {
  const double limit = accel_limit_mps2 < 0.0 ? config_.arrest_accel_limit_mps2
                                              : std::min(accel_limit_mps2,
                                                         config_.arrest_accel_limit_mps2);
  Vec3 a{-config_.arrest_gain_per_s * v.x, -config_.arrest_gain_per_s * v.y, 0.0};
  const double mag = std::sqrt((a.x * a.x) + (a.y * a.y));
  if (mag > limit) {
    a = a * (limit / mag);
  }
  return a;
}

bool GroundStallDetector::update(bool descending, double height, double vz, double height_ref,
                                 double thrust_n, double mass_kg, double g_mps2,
                                 double dt) noexcept {
  const bool held = descending && height < config_.stall_height_m &&
                    std::abs(vz) < config_.speed_mps &&
                    height_ref < height - config_.stall_ref_below_m && mass_kg > 0.0;
  if (!held) {
    reset();
    return false;
  }
  held_s_ += dt;
  deficit_mps_ += (g_mps2 - (thrust_n / mass_kg)) * dt;
  // Compared with half a cycle of tolerance so that N cycles of dt make N dt exactly.
  const double needed_mps = config_.stall_thrust_margin * g_mps2 * config_.stall_time_s;
  return held_s_ >= config_.stall_time_s - (0.5 * dt) && deficit_mps_ >= needed_mps;
}

bool TouchdownDetector::update(bool descending, double height, double vz) noexcept {
  if (descending && height < config_.height_m && std::abs(vz) < config_.speed_mps) {
    count_ = std::min(count_ + 1, config_.confirm_cycles);
  } else {
    count_ = 0;
  }
  return count_ >= config_.confirm_cycles;
}

ImpactMonitor::ImpactMonitor(const TouchdownConfig& config, const VehicleConfig& vehicle) noexcept
    : config_(config),
      leg_count_(std::clamp(vehicle.leg_count, VehicleConfig::kMinLegs, VehicleConfig::kMaxLegs)) {
  const double r = vehicle.leg_footprint_radius_m;
  const auto n = static_cast<double>(leg_count_);
  for (int i = 0; i < leg_count_; ++i) {
    // As the simulator places them (sim/src/dynamics.rs): first + i * 2 pi / n.
    const double az =
        vehicle.first_leg_azimuth_rad + (static_cast<double>(i) * 2.0 * std::numbers::pi / n);
    *std::next(legs_.begin(), i) = Vec3{r * std::cos(az), r * std::sin(az), 0.0};
  }
}

double ImpactMonitor::lowest_foot_m(double height_m, const Quat& attitude) const noexcept {
  double lowest = kInf;
  const auto* const end = std::next(legs_.begin(), leg_count_);
  for (const auto* leg = legs_.begin(); leg != end; ++leg) {
    lowest = std::min(lowest, rotate(attitude, *leg).z);
  }
  return height_m + lowest;
}

void ImpactMonitor::reset() noexcept {
  contact_ = false;
  sink_max_ = 0.0;
  released_max_ = 0.0;
  recent_count_ = 0;
  recent_next_ = 0;
}

void ImpactMonitor::update(bool descending, double height_m, const Quat& attitude, double vz_mps,
                           double horizontal_mps, bool may_latch) noexcept {
  if (!descending) {
    reset();
    return;
  }
  if (height_m >= kZoneM) {
    // Out of the zone (or back up above it): keep the contact's speed, forget the look-back.
    release();
    recent_count_ = 0;
    recent_next_ = 0;
    return;
  }
  sink_max_ = std::max(sink_max_, -vz_mps);  // never frozen: fast_ground_contact stays armed
  const double lowest_foot = lowest_foot_m(height_m, attitude);
  if (contact_) {
    if (lowest_foot <= config_.height_m + kReleaseM) {
      return;  // still on its feet: the horizontal speed at contact stays frozen
    }
    release();  // airborne again (a glitch that recovered, or a bounce): re-arm
  }
  *std::next(recent_.begin(), recent_next_) = horizontal_mps;
  recent_next_ = (recent_next_ + 1) % static_cast<int>(recent_.size());
  recent_count_ = std::min(recent_count_ + 1, static_cast<int>(recent_.size()));
  contact_ =
      may_latch && lowest_foot < config_.height_m && std::abs(vz_mps) < config_.speed_mps;
}

double ImpactMonitor::window_max_mps() const noexcept {
  const auto* const end = std::next(recent_.begin(), recent_count_);
  return recent_count_ > 0 ? *std::max_element(recent_.begin(), end) : 0.0;
}

void ImpactMonitor::release() noexcept {
  if (contact_) {
    released_max_ = std::max(released_max_, window_max_mps());
  }
  contact_ = false;
}

double ImpactMonitor::horizontal_mps() const noexcept {
  return std::max(released_max_, window_max_mps());
}

}  // namespace hoverslam
