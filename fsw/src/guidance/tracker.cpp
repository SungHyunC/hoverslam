#include "hoverslam/guidance/tracker.hpp"

#include <algorithm>
#include <cmath>

#include "hoverslam/guidance/pdg.hpp"
#include "hoverslam/linalg.hpp"

namespace hoverslam::guidance {
namespace {
/// The commanded thrust acceleration keeps at least this fraction of g upward.
constexpr double kMinUpwardFraction = 0.2;
}  // namespace

TrackerOutput PlanTracker::update(const PdgSample& ref, const Vec3& position, const Vec3& velocity,
                                  double mass_kg, const Vec3& body_z_world, bool integrate,
                                  double dt) noexcept {
  TrackerOutput out;
  const bool finite = is_finite(ref.position_m) && is_finite(ref.velocity_mps) &&
                      is_finite(ref.thrust_accel_mps2) && is_finite(position) &&
                      is_finite(velocity) && is_finite(body_z_world) && std::isfinite(mass_kg) &&
                      mass_kg > 0.0 && std::isfinite(dt);
  if (!finite) {
    // Never pass a NaN on: point up and hold the thrust the mass estimate needs to hover.
    reset();
    const double m = std::isfinite(mass_kg) && mass_kg > 0.0 ? mass_kg : 0.0;
    out.thrust_n = m * g0_;
    out.throttle = std::clamp(out.thrust_n / max_thrust_n_, throttle_min_, throttle_max_);
    return out;
  }
  const TrackerConfig& c = config_;
  out.position_error_m = ref.position_m - position;
  out.velocity_error_mps = ref.velocity_mps - velocity;
  const Vec3& e = out.position_error_m;
  const Vec3& ev = out.velocity_error_mps;
  Vec3 fb{(c.kp_xy_per_s2 * e.x) + (c.kd_xy_per_s * ev.x),
          (c.kp_xy_per_s2 * e.y) + (c.kd_xy_per_s * ev.y),
          (c.kp_z_per_s2 * e.z) + (c.kd_z_per_s * ev.z)};
  fb += integral_;
  const double fb_norm = norm(fb);
  if (fb_norm > c.max_correction_mps2) {
    fb *= c.max_correction_mps2 / fb_norm;
  }
  Vec3 a = ref.thrust_accel_mps2 + fb;
  a.z = std::max(a.z, kMinUpwardFraction * g0_);

  // Tilt limit with vertical priority: shrink the horizontal part.
  const double horizontal = std::hypot(a.x, a.y);
  const double max_horizontal = a.z * std::tan(c.max_tilt_rad);
  if (horizontal > max_horizontal) {
    const double s = max_horizontal / horizontal;
    a.x *= s;
    a.y *= s;
    out.tilt_limited = true;
  }
  out.accel_cmd_mps2 = a;
  out.thrust_dir_world = normalized(a, Vec3{0.0, 0.0, 1.0});

  // Throttle: deliver the vertical acceleration through the current thrust axis.
  const double cos_tilt = std::max(body_z_world.z, c.min_cos_tilt);
  out.thrust_n = mass_kg * a.z / cos_tilt;
  const double raw = out.thrust_n / max_thrust_n_;
  out.throttle = std::clamp(raw, throttle_min_, throttle_max_);
  const bool high = raw > throttle_max_;
  const bool low = raw < throttle_min_;
  out.throttle_saturated = high || low;

  if (integrate) {
    // Conditional integration: freeze an axis while a limit acts in its error's direction.
    const auto step = [&](double current, double error, double ki, bool blocked_up,
                          bool blocked_down) {
      const double next = current + (ki * error * dt);
      if ((next > current && blocked_up) || (next < current && blocked_down)) {
        return current;
      }
      return clamp_abs(next, c.integrator_limit_mps2);
    };
    const bool lat = out.tilt_limited;
    integral_.x = step(integral_.x, e.x, c.ki_xy_per_s3, lat, lat);
    integral_.y = step(integral_.y, e.y, c.ki_xy_per_s3, lat, lat);
    integral_.z = step(integral_.z, e.z, c.ki_z_per_s3, high, low);
  }
  return out;
}

}  // namespace hoverslam::guidance
