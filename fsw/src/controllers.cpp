#include "hoverslam/controllers.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include "hoverslam/config.hpp"
#include "hoverslam/linalg.hpp"

namespace hoverslam {

// --- HorizontalController ------------------------------------------------------------------

Vec3 HorizontalController::update(const Vec3& position_ref, const Vec3& velocity_ref,
                                  const Vec3& position, const Vec3& velocity) const noexcept {
  const Vec3 pos_err{position_ref.x - position.x, position_ref.y - position.y, 0.0};
  const Vec3 vel_err{velocity_ref.x - velocity.x, velocity_ref.y - velocity.y, 0.0};
  const Vec3 accel = (pos_err * config_.kp_per_s2) + (vel_err * config_.kd_per_s);
  const double magnitude = norm(accel);
  if (magnitude > config_.accel_limit_mps2) {
    return accel * (config_.accel_limit_mps2 / magnitude);
  }
  return accel;
}

// --- VerticalController --------------------------------------------------------------------

VerticalController::VerticalController(const VerticalConfig& config, double g0_mps2,
                                       double max_thrust_n, double throttle_min,
                                       double throttle_max) noexcept
    : config_(config),
      g0_(g0_mps2),
      max_thrust_n_(max_thrust_n),
      throttle_min_(throttle_min),
      throttle_max_(throttle_max) {}

VerticalOutput VerticalController::update(double height_ref, double vz_ref, double az_ref,
                                          double height, double vz, double mass_kg, double cos_tilt,
                                          bool integrate, double dt) noexcept {
  const double error = height_ref - height;
  const double rate_error = vz_ref - vz;
  const double pd = (config_.kp_per_s2 * error) + (config_.kd_per_s * rate_error);

  // Candidate integrator step; committed below unless it would deepen a saturation.
  double integral = integral_;
  if (integrate) {
    integral = std::clamp(integral_ + (config_.ki_per_s3 * error * dt),
                          -config_.integrator_limit_mps2, config_.integrator_limit_mps2);
  }

  // Saturation direction: +1 when the command is limited from above (acceleration limit or
  // full throttle), -1 when limited from below, 0 when unsaturated.
  int limited = 0;
  const auto evaluate = [&](double integral_term) {
    VerticalOutput out;
    const double accel = az_ref + pd + integral_term;
    out.accel_cmd_mps2 = clamp_abs(accel, config_.accel_limit_mps2);
    // Gravity and mass feedforward; divide by cos(tilt) so the vertical component of thrust
    // is what the loop asked for.
    const double c = std::max(cos_tilt, config_.min_cos_tilt);
    out.thrust_n = mass_kg * (g0_ + out.accel_cmd_mps2) / c;
    const double raw = out.thrust_n / max_thrust_n_;
    out.throttle = std::clamp(raw, throttle_min_, throttle_max_);
    const bool high = accel > config_.accel_limit_mps2 || raw > throttle_max_;
    const bool low = accel < -config_.accel_limit_mps2 || raw < throttle_min_;
    out.saturated = high || low;
    limited = 0;
    if (high) {
      limited = 1;
    } else if (low) {
      limited = -1;
    }
    return out;
  };

  VerticalOutput out = evaluate(integral);
  const bool winding_up = (limited > 0 && error > 0.0) || (limited < 0 && error < 0.0);
  if (winding_up) {
    out = evaluate(integral_);  // Conditional integration: keep the previous integral.
  } else {
    integral_ = integral;
  }
  return out;
}

// --- AttitudeController --------------------------------------------------------------------

AttitudeController::AttitudeController(const AttitudeConfig& config,
                                       const VehicleConfig& vehicle) noexcept
    : config_(config),
      gimbal_limit_rad_(vehicle.gimbal_limit_rad),
      gimbal_rate_limit_radps_(vehicle.gimbal_rate_limit_radps),
      lever_z_m_(vehicle.gimbal_point_body_m.z) {}

Vec3 AttitudeController::limit_tilt(const Vec3& direction, double max_tilt_rad) noexcept {
  const Vec3 d = normalized(direction, Vec3{0.0, 0.0, 1.0});
  if (d.z >= std::cos(max_tilt_rad)) {
    return d;
  }
  const double horizontal = std::hypot(d.x, d.y);
  if (horizontal < 1e-12) {
    return Vec3{0.0, 0.0, 1.0};  // Pointing straight down: no preferred tilt direction.
  }
  const double s = std::sin(max_tilt_rad) / horizontal;
  return Vec3{d.x * s, d.y * s, std::cos(max_tilt_rad)};
}

AttitudeOutput AttitudeController::update(const Vec3& thrust_dir_world, const Quat& attitude,
                                          const Vec3& body_rate, double thrust_n,
                                          const Vec3& inertia, double dt) noexcept {
  return update(thrust_dir_world, attitude, body_rate, thrust_n, inertia, dt,
                config_.max_tilt_cmd_rad);
}

AttitudeOutput AttitudeController::update(const Vec3& thrust_dir_world, const Quat& attitude,
                                          const Vec3& body_rate, double thrust_n,
                                          const Vec3& inertia, double dt,
                                          double max_tilt_rad) noexcept {
  AttitudeOutput out;
  const Vec3 desired_world = limit_tilt(thrust_dir_world, max_tilt_rad);
  const Vec3 desired_body = rotate_inverse(attitude, desired_world);

  // Rotation vector taking body +z onto the desired axis: axis (z × d), angle atan2(|z×d|, z·d).
  const Vec3 axis{-desired_body.y, desired_body.x, 0.0};
  const double sin_angle = norm(axis);
  const double angle = std::atan2(sin_angle, desired_body.z);
  out.tilt_error_body = sin_angle > 1e-12 ? axis * (angle / sin_angle) : Vec3{};

  // Angle-bias observer, per axis. The offset torque is rz T beta (a CoM offset or a
  // misalignment scales with the thrust), so the state is beta, constant at any throttle:
  //   rate_est' = rz T (delta + beta_est) / I + l1 (w - rate_est)
  //   beta_est' = l2 I / (rz T) (w - rate_est)
  // with the gimbal angle commanded last cycle and the thrust estimate. Error poles
  // s^2 + l1 s + l2: critically damped at the configured bandwidth, at every thrust. While
  // it is off the estimate is held and the rate estimate restarts from the gyro, so it
  // resumes without a jump.
  const double thrust_auth = std::max(thrust_n, config_.min_thrust_n);
  const double authority = lever_z_m_ * thrust_auth;  // rz T, N m per rad of gimbal
  const std::array<double, 2> rate{body_rate.x, body_rate.y};
  const std::array<double, 2> inertia_xy{inertia.x, inertia.y};
  const double wo = config_.trim_observer_radps;
  if (integrate_trim_ && wo > 0.0 && std::abs(authority) > 1e-6) {
    if (!observing_) {
      rate_est_radps_ = rate;
      observing_ = true;
    }
    const double l1 = 2.0 * wo;
    const double l2 = wo * wo;
    for (std::size_t i = 0; i < 2; ++i) {
      const double residual = element(rate, i) - element(rate_est_radps_, i);
      const double gimbal = element(previous_, i) + element(bias_est_rad_, i);
      element(rate_est_radps_, i) +=
          ((authority * gimbal / element(inertia_xy, i)) + (l1 * residual)) * dt;
      // Clamped to the trim authority, so a torque beyond it (or a model error) cannot run
      // the estimate away: the clamp is the anti-windup.
      element(bias_est_rad_, i) = clamp_abs(
          element(bias_est_rad_, i) + (l2 * element(inertia_xy, i) / authority * residual * dt),
          config_.trim_limit_rad);
    }
  } else {
    observing_ = false;
  }
  // The trim cancels the bias: delta_trim = -beta.
  for (std::size_t i = 0; i < 2; ++i) {
    element(trim_, i) = -element(bias_est_rad_, i);
    element(torque_est_nm_, i) = authority * element(bias_est_rad_, i);
  }
  // The thrust is the body axis turned by the gimbal angle (a rotation vector (dx, dy) in
  // body axes, small angles); at equilibrium the gimbal holds the trim, so the body is aimed
  // at the desired axis turned back by it: e' = e - trim.
  const Vec3 aim_error{out.tilt_error_body.x - std::get<0>(trim_),
                       out.tilt_error_body.y - std::get<1>(trim_), 0.0};

  // PD with rate damping -> angular acceleration -> torque.
  const double alpha_x = (config_.kp_per_s2 * aim_error.x) - (config_.kd_per_s * body_rate.x);
  const double alpha_y = (config_.kp_per_s2 * aim_error.y) - (config_.kd_per_s * body_rate.y);
  const double torque_x = inertia.x * alpha_x;
  const double torque_y = inertia.y * alpha_y;

  // Small-angle gimbal torque: tau = r × F with r = (0, 0, rz) and F ≈ T (δy, −δx, 1)
  // gives tau_x = rz T δx and tau_y = rz T δy. The trim adds to the PD's gimbal angle.
  std::array<double, 2> cmd = trim_;
  if (std::abs(authority) > 1e-6) {
    cmd = {
        std::get<0>(trim_) + (torque_x / authority),
        std::get<1>(trim_) + (torque_y / authority),
    };
  }

  bool saturated = false;
  const double max_step = gimbal_rate_limit_radps_ * dt;
  const auto limit = [&](double value, double previous) {
    const double angle_limited = clamp_abs(value, gimbal_limit_rad_);
    const double rate_limited = std::clamp(angle_limited, previous - max_step, previous + max_step);
    saturated = saturated || angle_limited != value || rate_limited != angle_limited;
    return rate_limited;
  };
  out.gimbal_rad = {
      limit(std::get<0>(cmd), std::get<0>(previous_)),
      limit(std::get<1>(cmd), std::get<1>(previous_)),
  };
  out.saturated = saturated;
  previous_ = out.gimbal_rad;
  return out;
}

std::array<double, 2> AttitudeController::hold_trim(double dt) noexcept {
  const double max_step = gimbal_rate_limit_radps_ * dt;
  for (std::size_t i = 0; i < 2; ++i) {
    element(previous_, i) =
        std::clamp(clamp_abs(element(trim_, i), gimbal_limit_rad_),
                   element(previous_, i) - max_step, element(previous_, i) + max_step);
  }
  observing_ = false;
  return previous_;
}

}  // namespace hoverslam
