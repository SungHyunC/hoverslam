#pragma once

// Stage-1 control laws. All are allocation-free value types with explicit reset().
//
//   HorizontalController: position/velocity error -> lateral acceleration (tilt) command
//   VerticalController:   altitude PID + gravity/mass feedforward -> thrust and throttle
//   AttitudeController:   PD on thrust-axis error with rate damping plus a gimbal trim from
//                         an angle-bias observer -> gimbal angles, saturated to the
//                         gimbal limit and rate limit

#include <array>

#include "hoverslam/config.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/state_access.hpp"

namespace hoverslam {

/// Lateral position hold: PD on horizontal position and velocity error.
class HorizontalController {
 public:
  explicit HorizontalController(const HorizontalConfig& config) noexcept : config_(config) {}

  /// Returns the commanded world-frame horizontal acceleration (z = 0), magnitude-limited.
  [[nodiscard]] Vec3 update(const Vec3& position_ref, const Vec3& velocity_ref,
                            const Vec3& position, const Vec3& velocity) const noexcept;

 private:
  HorizontalConfig config_;
};

struct VerticalOutput {
  double accel_cmd_mps2 = 0.0;  ///< Commanded vertical acceleration (before gravity).
  double thrust_n = 0.0;        ///< Thrust needed, before throttle limits.
  double throttle = 0.0;        ///< Throttle within [throttle_min, throttle_max].
  bool saturated = false;       ///< Throttle limit active.
};

/// Altitude PID with gravity and mass feedforward, tilt compensation and anti-windup by
/// conditional integration (the integrator freezes while the throttle saturates in the
/// direction the error pushes).
class VerticalController {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  VerticalController(const VerticalConfig& config, double g0_mps2, double max_thrust_n,
                     double throttle_min, double throttle_max) noexcept;

  void reset() noexcept { integral_ = 0.0; }

  /// `height_ref`, `vz_ref`, `az_ref`: reference trajectory (height of the base above the pad).
  /// `cos_tilt`: cosine of the current thrust-axis tilt. `integrate`: false while on the
  /// ground so the integrator cannot wind up against the pad.
  [[nodiscard]] VerticalOutput update(double height_ref, double vz_ref, double az_ref,
                                      double height, double vz, double mass_kg, double cos_tilt,
                                      bool integrate, double dt) noexcept;

  [[nodiscard]] double integral() const noexcept { return integral_; }

 private:
  VerticalConfig config_;
  double g0_;
  double max_thrust_n_;
  double throttle_min_;
  double throttle_max_;
  double integral_ = 0.0;  ///< Integral term in m/s^2 (ki * integral of error).
};

struct AttitudeOutput {
  std::array<double, 2> gimbal_rad{};  ///< Commanded gimbal angles about body x and y.
  Vec3 tilt_error_body;                ///< Rotation vector from body +z to the desired axis.
  bool saturated = false;              ///< Angle or rate limit active on either axis.
};

/// Points the thrust along a desired world direction. Roll is not controlled (a single
/// gimbaled engine has no roll authority).
///
/// Gimbal trim: a lateral CoM offset or a thrust misalignment makes a torque proportional to
/// the thrust, rz T beta, for a constant equivalent gimbal-angle bias beta (CoM offset / rz
/// plus the misalignment). Cancelling it needs a steady gimbal angle -beta at any throttle,
/// which a PD loop only holds with a steady attitude error. A second-order observer per axis
/// estimates beta from the measured body rate and the gimbal angle commanded; the trim is
/// -beta, and the body is aimed that far the other way, so the thrust (the body axis turned
/// by the gimbal) points along the desired direction. Tracking lag does not enter the
/// estimate (it is not a torque the model misses). The observer runs only while
/// set_trim_integration(true) (airborne, thrusting, attitude observable) and holds its
/// estimate otherwise; the estimate is clamped to trim_limit_rad (so it cannot wind up) and
/// cleared by reset_trim() (ARM, engine off).
class AttitudeController {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  AttitudeController(const AttitudeConfig& config, const VehicleConfig& vehicle) noexcept;

  /// Restarts the gimbal rate limit from the centred gimbal and the observer's rate estimate
  /// from the next gyro sample. Keeps the trim.
  void reset() noexcept {
    previous_ = {0.0, 0.0};
    observing_ = false;
  }
  /// Clears the trim, the angle-bias estimate and the rate-limit state.
  void reset_trim() noexcept {
    reset();
    trim_ = {0.0, 0.0};
    bias_est_rad_ = {0.0, 0.0};
    torque_est_nm_ = {0.0, 0.0};
    rate_est_radps_ = {0.0, 0.0};
  }
  /// For a cycle without attitude or rate (a short IMU dropout): commands the held trim, the
  /// gimbal angle that makes no torque about the CoM, within the gimbal rate limit. The
  /// observer restarts from the next gyro sample.
  [[nodiscard]] std::array<double, 2> hold_trim(double dt) noexcept;
  /// Whether the next update()s run the observer (held, and the trim still applied, when
  /// false).
  void set_trim_integration(bool on) noexcept { integrate_trim_ = on; }
  /// Gimbal trim about body x and y, rad.
  [[nodiscard]] const std::array<double, 2>& trim_rad() const noexcept { return trim_; }
  /// Estimated offset torque about body x and y at the last update's thrust, N m
  /// (rz T beta; for telemetry and tests).
  [[nodiscard]] const std::array<double, 2>& offset_torque_nm() const noexcept {
    return torque_est_nm_;
  }

  /// Limits the tilt of `direction` from vertical to `max_tilt_rad`.
  [[nodiscard]] static Vec3 limit_tilt(const Vec3& direction, double max_tilt_rad) noexcept;

  /// `thrust_dir_world`: desired thrust axis (any length). `thrust_n`: current thrust
  /// estimate. `inertia`: principal inertia at the current mass.
  [[nodiscard]] AttitudeOutput update(const Vec3& thrust_dir_world, const Quat& attitude,
                                      const Vec3& body_rate, double thrust_n, const Vec3& inertia,
                                      double dt) noexcept;
  /// As above with a tilt limit other than max_tilt_cmd_rad (the LAND_AT tracker's).
  [[nodiscard]] AttitudeOutput update(const Vec3& thrust_dir_world, const Quat& attitude,
                                      const Vec3& body_rate, double thrust_n, const Vec3& inertia,
                                      double dt, double max_tilt_rad) noexcept;

 private:
  AttitudeConfig config_;
  double gimbal_limit_rad_;
  double gimbal_rate_limit_radps_;
  double lever_z_m_;  ///< Gimbal pivot z in body axes (negative: below the CoM).
  std::array<double, 2> previous_{};
  std::array<double, 2> trim_{};            ///< Gimbal trim, rad.
  std::array<double, 2> bias_est_rad_{};    ///< Equivalent gimbal-angle bias, beta.
  std::array<double, 2> torque_est_nm_{};   ///< rz T beta at the last update.
  std::array<double, 2> rate_est_radps_{};  ///< Observer's body rate, x and y.
  bool observing_ = false;                  ///< The observer ran last cycle.
  bool integrate_trim_ = false;
};

}  // namespace hoverslam
