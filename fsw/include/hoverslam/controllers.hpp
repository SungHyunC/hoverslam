#pragma once

// Stage-1 control laws. All are allocation-free value types with explicit reset().
//
//   HorizontalController: position/velocity error -> lateral acceleration (tilt) command
//   VerticalController:   altitude PID + gravity/mass feedforward -> thrust and throttle
//   AttitudeController:   PD on thrust-axis error with rate damping -> gimbal angles,
//                         saturated to the gimbal limit and rate limit

#include <array>

#include "hoverslam/config.hpp"
#include "hoverslam/linalg.hpp"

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

/// Points the thrust axis (body +z) along a desired world direction. Roll is not controlled
/// (a single gimbaled engine has no roll authority).
class AttitudeController {
 public:
  AttitudeController(const AttitudeConfig& config, const VehicleConfig& vehicle) noexcept;

  void reset() noexcept { previous_ = {0.0, 0.0}; }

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
};

}  // namespace hoverslam
