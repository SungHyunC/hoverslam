#include "hoverslam/estimator.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>

#include "hoverslam/config.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"

namespace hoverslam {
namespace {

/// Low-pass time constant of the GNSS-derived reference acceleration.
constexpr double kRefAccelTauS = 0.5;
/// Floor on measurement variances, so a zero sigma in the config cannot make the filter
/// overconfident.
constexpr double kMinVariance = 1e-6;

[[nodiscard]] bool imu_usable(const msgs::SensorFrame& f) noexcept {
  return f.imu_valid && is_finite(Vec3::from(f.imu_specific_force_mps2)) &&
         is_finite(Vec3::from(f.imu_angular_rate_radps));
}

[[nodiscard]] double square(double v) noexcept {
  return v * v;
}

}  // namespace

// --- AxisKalman ----------------------------------------------------------------------------

void AxisKalman::reset(double position, double velocity, double position_var,
                       double velocity_var) noexcept {
  p_ = position;
  v_ = velocity;
  ppp_ = position_var;
  ppv_ = 0.0;
  pvv_ = velocity_var;
}

void AxisKalman::predict(double accel, double dt, double accel_var) noexcept {
  // x' = F x + B a,  F = [1 dt; 0 1],  B = [dt^2/2; dt]
  p_ += (v_ * dt) + (0.5 * accel * dt * dt);
  v_ += accel * dt;
  // P' = F P F^T + Q,  Q = accel_var * B B^T (white acceleration noise held over dt)
  const double dt2 = dt * dt;
  const double ppp = ppp_ + (2.0 * dt * ppv_) + (dt2 * pvv_) + (accel_var * dt2 * dt2 / 4.0);
  const double ppv = ppv_ + (dt * pvv_) + (accel_var * dt2 * dt / 2.0);
  const double pvv = pvv_ + (accel_var * dt2);
  ppp_ = ppp;
  ppv_ = ppv;
  pvv_ = pvv;
}

void AxisKalman::update_position(double measured, double var) noexcept {
  const double s = ppp_ + std::max(var, kMinVariance);
  const double kp = ppp_ / s;
  const double kv = ppv_ / s;
  const double innovation = measured - p_;
  p_ += kp * innovation;
  v_ += kv * innovation;
  // Joseph-free form is fine for a 2x2 with scalar updates at these magnitudes.
  const double ppp = (1.0 - kp) * ppp_;
  const double ppv = (1.0 - kp) * ppv_;
  const double pvv = pvv_ - (kv * ppv_);
  ppp_ = ppp;
  ppv_ = ppv;
  pvv_ = pvv;
}

void AxisKalman::update_velocity(double measured, double var) noexcept {
  const double s = pvv_ + std::max(var, kMinVariance);
  const double kp = ppv_ / s;
  const double kv = pvv_ / s;
  const double innovation = measured - v_;
  p_ += kp * innovation;
  v_ += kv * innovation;
  const double ppp = ppp_ - (kp * ppv_);
  const double ppv = (1.0 - kv) * ppv_;
  const double pvv = (1.0 - kv) * pvv_;
  ppp_ = ppp;
  ppv_ = ppv;
  pvv_ = pvv;
}

// --- CascadedEstimator ---------------------------------------------------------------------

CascadedEstimator::CascadedEstimator(VehicleConfig vehicle, const EstimatorConfig& config) noexcept
    : vehicle_(std::move(vehicle)), config_(config) {}

void CascadedEstimator::reset() noexcept {
  state_ = NavState{};
  ref_accel_world_ = Vec3{};
  last_gnss_velocity_ = Vec3{};
  since_last_fix_s_ = 0.0;
  last_fix_count_ = 0;
  have_fix_ = false;
  corrected_ = false;
}

void CascadedEstimator::initialize(const msgs::SensorFrame& frame) noexcept {
  const double g = vehicle_.g0_mps2;
  Quat q{};
  if (imu_usable(frame)) {
    // Static alignment: the specific force points along world up.
    const Vec3 f = Vec3::from(frame.imu_specific_force_mps2);
    const double fn = norm(f);
    if (fn > 0.5 * g && fn < 1.5 * g) {
      const Vec3 u = f * (1.0 / fn);
      const Vec3 up{0.0, 0.0, 1.0};
      const double angle = std::acos(std::clamp(dot(u, up), -1.0, 1.0));
      q = from_axis_angle(cross(u, up), angle);
    }
    state_.body_rate_radps = Vec3::from(frame.imu_angular_rate_radps);
  }
  state_.attitude = q;

  Vec3 position{0.0, 0.0, vehicle_.com_height_above_base_m};
  Vec3 velocity{};
  if (frame.gnss_valid && is_finite(Vec3::from(frame.gnss_position_m)) &&
      is_finite(Vec3::from(frame.gnss_velocity_mps))) {
    position = Vec3::from(frame.gnss_position_m) - rotate(q, vehicle_.gnss_antenna_body_m);
    velocity = Vec3::from(frame.gnss_velocity_mps);
    have_fix_ = true;
    last_gnss_velocity_ = velocity;
  }
  last_fix_count_ = frame.gnss_fix_count;
  const double pv = square(config_.initial_position_sigma_m);
  const double vv = square(config_.initial_velocity_sigma_mps);
  axis_x_.reset(position.x, velocity.x, pv, vv);
  axis_y_.reset(position.y, velocity.y, pv, vv);
  axis_z_.reset(position.z, velocity.z, pv, vv);
  apply_altimeter(frame);
  state_.initialized = true;
}

void CascadedEstimator::update(const msgs::SensorFrame& frame, double dt_s) noexcept {
  corrected_ = false;
  if (!state_.initialized) {
    initialize(frame);
  } else {
    const bool new_fix = frame.gnss_valid && frame.gnss_fix_count != last_fix_count_;
    propagate_attitude(frame, dt_s);
    update_reference_accel(frame, dt_s);

    // Translational prediction with the IMU (zero input if the IMU is unusable).
    Vec3 accel{};
    if (imu_usable(frame)) {
      accel = rotate(state_.attitude, Vec3::from(frame.imu_specific_force_mps2)) +
              Vec3{0.0, 0.0, -vehicle_.g0_mps2};
    }
    const double q = square(config_.accel_process_sigma_mps2);
    axis_x_.predict(accel.x, dt_s, q);
    axis_y_.predict(accel.y, dt_s, q);
    axis_z_.predict(accel.z, dt_s, q);
    state_.accel_world_mps2 = accel;

    if (new_fix) {
      apply_gnss(frame);
    }
    apply_altimeter(frame);
  }
  if (frame.gnss_valid) {
    last_fix_count_ = frame.gnss_fix_count;
  }

  state_.position_m = {axis_x_.position(), axis_y_.position(), axis_z_.position()};
  state_.velocity_mps = {axis_x_.velocity(), axis_y_.velocity(), axis_z_.velocity()};
  state_.position_sigma_m = {std::sqrt(axis_x_.position_var()), std::sqrt(axis_y_.position_var()),
                             std::sqrt(axis_z_.position_var())};
  state_.velocity_sigma_mps = {std::sqrt(axis_x_.velocity_var()), std::sqrt(axis_y_.velocity_var()),
                               std::sqrt(axis_z_.velocity_var())};
}

void CascadedEstimator::propagate_attitude(const msgs::SensorFrame& frame, double dt_s) noexcept {
  if (!imu_usable(frame)) {
    return;  // Hold the last attitude; the fault monitor flags IMU_INVALID.
  }
  const Vec3 omega = Vec3::from(frame.imu_angular_rate_radps);
  state_.body_rate_radps = omega;
  // Body-rate integration: q <- q ⊗ exp(omega dt).
  Quat q = normalized(state_.attitude * from_rotation_vector(omega * dt_s));

  // Complementary correction toward the expected specific force (world frame).
  const Vec3 f_world = rotate(q, Vec3::from(frame.imu_specific_force_mps2));
  const Vec3 expected = ref_accel_world_ + Vec3{0.0, 0.0, vehicle_.g0_mps2};
  const double fn = norm(f_world);
  const double en = norm(expected);
  if (fn > 1.0 && en > 1.0 && std::abs(fn - en) < config_.accel_gate_mps2) {
    const Vec3 error_axis = cross(f_world * (1.0 / fn), expected * (1.0 / en));
    const double gain = dt_s / (config_.attitude_correction_tau_s + dt_s);
    // Left-multiply: the correction is a small rotation expressed in the world frame.
    q = normalized(from_rotation_vector(error_axis * gain) * q);
    corrected_ = true;
  }
  state_.attitude = q;
}

void CascadedEstimator::update_reference_accel(const msgs::SensorFrame& frame,
                                               double dt_s) noexcept {
  since_last_fix_s_ += dt_s;
  const Vec3 gnss_velocity = Vec3::from(frame.gnss_velocity_mps);
  const bool new_fix =
      frame.gnss_valid && frame.gnss_fix_count != last_fix_count_ && is_finite(gnss_velocity);
  if (!new_fix) {
    return;
  }
  if (have_fix_ && since_last_fix_s_ > 1e-3) {
    const Vec3 measured = (gnss_velocity - last_gnss_velocity_) * (1.0 / since_last_fix_s_);
    const double alpha = since_last_fix_s_ / (kRefAccelTauS + since_last_fix_s_);
    ref_accel_world_ += (measured - ref_accel_world_) * alpha;
  }
  last_gnss_velocity_ = gnss_velocity;
  have_fix_ = true;
  since_last_fix_s_ = 0.0;
}

void CascadedEstimator::apply_gnss(const msgs::SensorFrame& frame) noexcept {
  const Vec3 pos = Vec3::from(frame.gnss_position_m);
  const Vec3 vel = Vec3::from(frame.gnss_velocity_mps);
  if (!is_finite(pos) || !is_finite(vel)) {
    return;
  }
  const Quat& q = state_.attitude;
  const Vec3& lever = vehicle_.gnss_antenna_body_m;
  const Vec3 com_pos = pos - rotate(q, lever);
  const Vec3 com_vel = vel - rotate(q, cross(state_.body_rate_radps, lever));
  const Vec3& ps = vehicle_.gnss_position_sigma_m;
  const double vv = square(vehicle_.gnss_velocity_sigma_mps);
  axis_x_.update_position(com_pos.x, square(ps.x));
  axis_y_.update_position(com_pos.y, square(ps.y));
  axis_z_.update_position(com_pos.z, square(ps.z));
  axis_x_.update_velocity(com_vel.x, vv);
  axis_y_.update_velocity(com_vel.y, vv);
  axis_z_.update_velocity(com_vel.z, vv);
}

void CascadedEstimator::apply_altimeter(const msgs::SensorFrame& frame) noexcept {
  const double range = frame.altimeter_range_m;
  const double cos_tilt = body_z_in_world(state_.attitude).z;
  if (!frame.altimeter_valid || !std::isfinite(range) || range < 0.0 ||
      cos_tilt < config_.altimeter_min_cos_tilt) {
    return;
  }
  // The beam runs along body -z from the mount; over flat ground at z = 0 the mount height is
  // range * cos(tilt). Remove the mount lever arm to get the CoM height.
  const double mount_dz = rotate(state_.attitude, vehicle_.altimeter_mount_body_m).z;
  const double com_z = (range * cos_tilt) - mount_dz;
  axis_z_.update_position(com_z, square(vehicle_.altimeter_sigma_m));
}

}  // namespace hoverslam
