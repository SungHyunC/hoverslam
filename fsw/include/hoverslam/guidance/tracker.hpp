#pragma once

// Trajectory-following law: turns a reference (position, velocity and thrust acceleration of
// a powered-descent plan at the current time) into the commands fsw's attitude controller
// and engine already consume: a desired thrust direction in the world frame and a throttle.
//
//   a_cmd = u_ref + Kp (r_ref - r) + Kd (v_ref - v) + integral          (per axis)
//
// The plan's thrust acceleration u_ref is the feedforward; the PD terms (horizontal and
// vertical gains separate) correct the tracking error, and a clamped integral absorbs a
// constant force the plan does not model (wind drag, thrust or mass error). Then:
//   * tilt limit: the horizontal part of a_cmd is scaled down until a_cmd is within
//     max_tilt of vertical (the vertical channel has priority);
//   * throttle: T = m a_cmd,z / cos(current tilt), the stage-1 vertical law, so the vertical
//     acceleration is delivered even while the attitude is still turning; clamped to the
//     engine's throttle range. The integrator freezes while the throttle or the tilt limit
//     is active in the direction of the error (conditional anti-windup).

#include "hoverslam/guidance/pdg.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/state_access.hpp"

namespace hoverslam::guidance {

struct TrackerConfig {
  double kp_xy_per_s2 = 0.6;
  double kd_xy_per_s = 1.4;
  double ki_xy_per_s3 = 0.05;
  double kp_z_per_s2 = 1.2;
  double kd_z_per_s = 2.0;
  double ki_z_per_s3 = 0.25;
  double integrator_limit_mps2 = 1.5;  ///< Per axis.
  double max_correction_mps2 = 4.0;    ///< Magnitude limit of the feedback part.
  double max_tilt_rad = 0.28;          ///< Thrust-direction tilt limit (~16 deg).
  double min_cos_tilt = 0.7;           ///< Floor on cos(tilt) in the throttle law.
};

struct TrackerOutput {
  Vec3 thrust_dir_world{0.0, 0.0, 1.0};  ///< Unit vector for the attitude controller.
  double throttle = 0.0;                 ///< Within [throttle_min, throttle_max].
  double thrust_n = 0.0;                 ///< Before the throttle clamp.
  Vec3 accel_cmd_mps2;                   ///< Commanded thrust acceleration (after limits).
  Vec3 position_error_m;                 ///< Reference minus estimate.
  Vec3 velocity_error_mps;
  bool throttle_saturated = false;
  bool tilt_limited = false;
};

class PlanTracker {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  PlanTracker(const TrackerConfig& config, double g0_mps2, double max_thrust_n, double throttle_min,
              double throttle_max) noexcept
      : config_(config),
        g0_(g0_mps2),
        max_thrust_n_(max_thrust_n),
        throttle_min_(throttle_min),
        throttle_max_(throttle_max) {}

  void reset() noexcept { integral_ = Vec3{}; }

  /// `body_z_world`: current thrust axis (body +z in the world frame). `integrate`: false
  /// while on the ground. Non-finite inputs give a vertical, hover-throttle command.
  [[nodiscard]] TrackerOutput update(const PdgSample& ref, const Vec3& position,
                                     const Vec3& velocity, double mass_kg, const Vec3& body_z_world,
                                     bool integrate, double dt) noexcept;

  [[nodiscard]] const Vec3& integral() const noexcept { return integral_; }
  [[nodiscard]] const TrackerConfig& config() const noexcept { return config_; }

 private:
  TrackerConfig config_;
  double g0_;
  double max_thrust_n_;
  double throttle_min_;
  double throttle_max_;
  Vec3 integral_;
};

}  // namespace hoverslam::guidance
