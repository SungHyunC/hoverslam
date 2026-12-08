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
/// After an IMU outage longer than this, the gravity correction runs with a short time
/// constant for a while so the dead-reckoned attitude re-converges quickly.
constexpr std::uint32_t kLongOutageCycles = 25;
constexpr double kRecoveryTauS = 0.5;
constexpr double kRecoveryWindowS = 3.0;
/// IMU-free model: observer time constant (s) and Kalman process-noise scale.
constexpr double kModelObserverT = 3.0;
constexpr double kModelProcessNoiseScale = 10.0;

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

double AxisKalman::position_innovation_var(double var) const noexcept {
  return ppp_ + std::max(var, kMinVariance);
}

// --- CascadedEstimator ---------------------------------------------------------------------

CascadedEstimator::CascadedEstimator(VehicleConfig vehicle, const EstimatorConfig& config) noexcept
    : vehicle_(std::move(vehicle)), config_(config), model_force_{0.0, 0.0, vehicle_.g0_mps2} {}

void CascadedEstimator::reset() noexcept {
  state_ = NavState{};
  ref_accel_world_ = Vec3{};
  last_gnss_velocity_ = Vec3{};
  since_last_fix_s_ = 0.0;
  last_fix_count_ = 0;
  have_fix_ = false;
  corrected_ = false;
  thrust_n_ = 0.0;
  mass_kg_ = 0.0;
  model_force_ = Vec3{0.0, 0.0, vehicle_.g0_mps2};
  model_alpha_bias_ = Vec3{};
  gimbal_bias_rad_ = {0.0, 0.0};
  recovery_s_ = 0.0;
  gates_ = GateStats{};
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
  apply_altimeter(frame, false);  // no prior to judge it by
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

    // Translational prediction with the IMU, or with the actuator model while the IMU is out.
    // The model ignores drag and ground contact, so its process noise is larger and the
    // altimeter and GNSS dominate.
    const bool imu = imu_usable(frame);
    const Vec3 force = imu ? Vec3::from(frame.imu_specific_force_mps2) : model_force_;
    const Vec3 accel = rotate(state_.attitude, force) + Vec3{0.0, 0.0, -vehicle_.g0_mps2};
    const double q =
        square(config_.accel_process_sigma_mps2 * (imu ? 1.0 : kModelProcessNoiseScale));
    axis_x_.predict(accel.x, dt_s, q);
    axis_y_.predict(accel.y, dt_s, q);
    axis_z_.predict(accel.z, dt_s, q);
    state_.accel_world_mps2 = accel;

    // The gates are off only once the IMU is declared lost (class comment).
    if (new_fix) {
      apply_gnss(frame, !imu_lost_);
    }
    apply_altimeter(frame, !imu_lost_);
  }
  if (frame.gnss_valid) {
    last_fix_count_ = frame.gnss_fix_count;
  }

  state_.position_m = {axis_x_.position(), axis_y_.position(), axis_z_.position()};
  state_.velocity_mps = {axis_x_.velocity(), axis_y_.velocity(), axis_z_.velocity()};
  state_.position_sigma_m = {
      std::sqrt(axis_x_.position_var()),
      std::sqrt(axis_y_.position_var()),
      std::sqrt(axis_z_.position_var()),
  };
  state_.velocity_sigma_mps = {
      std::sqrt(axis_x_.velocity_var()),
      std::sqrt(axis_y_.velocity_var()),
      std::sqrt(axis_z_.velocity_var()),
  };
}

void CascadedEstimator::propagate_attitude(const msgs::SensorFrame& frame, double dt_s) noexcept {
  if (!imu_usable(frame)) {
    propagate_model(frame, dt_s);
    return;
  }
  if (state_.imu_outage_cycles >= kLongOutageCycles) {
    recovery_s_ = kRecoveryWindowS;
  }
  state_.imu_outage_cycles = 0;
  recovery_s_ = std::max(0.0, recovery_s_ - dt_s);
  const Vec3 omega = Vec3::from(frame.imu_angular_rate_radps);
  state_.body_rate_radps = omega;
  // Body-rate integration: q <- q ⊗ exp(omega dt).
  state_.attitude = normalized(state_.attitude * from_rotation_vector(omega * dt_s));
  const double tau = recovery_s_ > 0.0 ? kRecoveryTauS : config_.attitude_correction_tau_s;
  const Vec3 error = tilt_error(Vec3::from(frame.imu_specific_force_mps2));
  // Left-multiply: the correction is a small rotation expressed in the world frame.
  state_.attitude =
      normalized(from_rotation_vector(error * (dt_s / (tau + dt_s))) * state_.attitude);
}

void CascadedEstimator::propagate_model(const msgs::SensorFrame& frame, double dt_s) noexcept {
  // IMU-free dead reckoning: the engine is the only large torque, and both its thrust
  // (chamber pressure) and direction (gimbal resolver) are measured. Euler's equations with
  // that torque predict the body rate; the GNSS-derived acceleration then corrects attitude,
  // rate and a constant angular-acceleration bias (unknown torques such as a CoM offset)
  // through a third-order observer with all poles at -1/kModelObserverT.
  const bool outage_start = state_.imu_outage_cycles == 0;
  if (outage_start) {
    model_alpha_bias_ = Vec3{};
  }
  ++state_.imu_outage_cycles;
  Vec3 force_body{0.0, 0.0, vehicle_.g0_mps2};  // engine off: resting on the ground
  Vec3& w = state_.body_rate_radps;
  if (thrust_n_ > 0.0 && mass_kg_ > 0.0) {
    Vec3 gimbal{std::get<0>(frame.gimbal_angle_meas_rad), std::get<1>(frame.gimbal_angle_meas_rad),
                0.0};
    if (!is_finite(gimbal)) {
      gimbal = Vec3{};
    }
    const auto thrust_at = [this](const Vec3& g) {
      const Vec3 dir{std::sin(g.y) * std::cos(g.x), -std::sin(g.x), std::cos(g.y) * std::cos(g.x)};
      return dir * thrust_n_;
    };
    const Vec3 thrust = thrust_at(gimbal);
    const Vec3 torque = cross(vehicle_.gimbal_point_body_m, thrust);
    const Vec3 inertia = vehicle_.inertia_at(mass_kg_);
    if (outage_start) {
      // The torque of the angle bias the attitude controller has learned (a CoM offset, a
      // thrust misalignment), which the model does not otherwise know: r_z T beta / I.
      const Vec3 beta{std::get<0>(gimbal_bias_rad_), std::get<1>(gimbal_bias_rad_), 0.0};
      const Vec3 offset = cross(vehicle_.gimbal_point_body_m, thrust_at(gimbal + beta)) - torque;
      if (is_finite(offset)) {
        model_alpha_bias_ = Vec3{offset.x / inertia.x, offset.y / inertia.y, 0.0};
      }
    }
    const Vec3 iw{inertia.x * w.x, inertia.y * w.y, inertia.z * w.z};
    const Vec3 net = torque - cross(w, iw);
    w += (Vec3{net.x / inertia.x, net.y / inertia.y, net.z / inertia.z} + model_alpha_bias_) * dt_s;
    force_body = thrust * (1.0 / mass_kg_);
  }
  model_force_ = force_body;
  state_.attitude = normalized(state_.attitude * from_rotation_vector(w * dt_s));

  constexpr double kT = kModelObserverT;
  const Vec3 error = tilt_error(force_body);
  state_.attitude = normalized(from_rotation_vector(error * (3.0 / kT * dt_s)) * state_.attitude);
  const Vec3 error_body = rotate_inverse(state_.attitude, error);
  w += error_body * (3.0 / (kT * kT) * dt_s);
  model_alpha_bias_ += error_body * (1.0 / (kT * kT * kT) * dt_s);
}

Vec3 CascadedEstimator::tilt_error(const Vec3& force_body) noexcept {
  // Rotation (world frame, rad) that would line the specific force (IMU or model) up with
  // the expected one, a_ref - g. Zero while the magnitudes disagree (thrust transients).
  const Vec3 f_world = rotate(state_.attitude, force_body);
  const Vec3 expected = ref_accel_world_ + Vec3{0.0, 0.0, vehicle_.g0_mps2};
  const double fn = norm(f_world);
  const double en = norm(expected);
  if (fn > 1.0 && en > 1.0 && std::abs(fn - en) < config_.accel_gate_mps2) {
    corrected_ = true;
    return cross(f_world * (1.0 / fn), expected * (1.0 / en));
  }
  return Vec3{};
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

void CascadedEstimator::apply_gnss(const msgs::SensorFrame& frame, bool gate) noexcept {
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
  const Vec3 pv{square(ps.x), square(ps.y), square(ps.z)};
  const double vv = square(vehicle_.gnss_velocity_sigma_mps);
  bool use_position = true;
  if (gate) {
    // The axes are independent filters, so d^2 is the sum of the per-axis terms.
    const double d2 =
        (square(com_pos.x - axis_x_.position()) / axis_x_.position_innovation_var(pv.x)) +
        (square(com_pos.y - axis_y_.position()) / axis_y_.position_innovation_var(pv.y)) +
        (square(com_pos.z - axis_z_.position()) / axis_z_.position_innovation_var(pv.z));
    ++gates_.gnss_tested;
    gates_.gnss_max_d2 = std::max(gates_.gnss_max_d2, d2);
    use_position = d2 <= config_.gnss_gate_chi2;
    if (!use_position) {
      ++gates_.gnss_rejected;
    }
  }
  if (use_position) {
    axis_x_.update_position(com_pos.x, pv.x);
    axis_y_.update_position(com_pos.y, pv.y);
    axis_z_.update_position(com_pos.z, pv.z);
  }
  axis_x_.update_velocity(com_vel.x, vv);
  axis_y_.update_velocity(com_vel.y, vv);
  axis_z_.update_velocity(com_vel.z, vv);
}

void CascadedEstimator::apply_altimeter(const msgs::SensorFrame& frame, bool gate) noexcept {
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
  const double var = square(vehicle_.altimeter_sigma_m);
  if (gate) {
    const double d2 = square(com_z - axis_z_.position()) / axis_z_.position_innovation_var(var);
    ++gates_.altimeter_tested;
    gates_.altimeter_max_d2 = std::max(gates_.altimeter_max_d2, d2);
    if (!(d2 <= config_.altimeter_gate_chi2)) {
      ++gates_.altimeter_rejected;
      return;
    }
  }
  axis_z_.update_position(com_z, var);
}

}  // namespace hoverslam
