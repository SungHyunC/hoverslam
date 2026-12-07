#pragma once

// Guidance: turns the flight mode and the navigation state into reference trajectories for
// the controllers, and detects touchdown.
//
//   ASCENT   spool-up hold on the pad, then a speed- and acceleration-limited climb to the
//            target height (a smooth trapezoidal profile, no reference steps)
//   HOVER    hold the target height and the launch point
//   DESCENT  descent rate proportional to height, between touchdown_speed and descent_speed,
//            rate-limited; the reference keeps going down at touchdown speed until contact
//   ABORT    the same profile with the faster abort descent rate, holding the abort point

#include <cstdint>

#include "hoverslam/config.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"

namespace hoverslam {

struct GuidanceOutput {
  bool engine_on = false;       ///< Engine commanded on.
  bool control_active = false;  ///< Run the controllers (else zero gimbal, throttle 0).
  bool integrate = false;       ///< Vertical integrator enabled (off on the pad).
  double height_ref_m = 0.0;    ///< Base height above the pad.
  double vz_ref_mps = 0.0;
  double az_ref_mps2 = 0.0;  ///< Feedforward vertical acceleration of the reference.
  Vec3 hold_position_m;      ///< Horizontal hold point (x, y; z unused).
};

class Guidance {
 public:
  explicit Guidance(const GuidanceConfig& config) noexcept : config_(config) {}

  /// Call every cycle. `entered` is true in the first cycle of `mode`. `height` and
  /// `vz` are the estimated base height and vertical speed, `position` the CoM estimate.
  [[nodiscard]] GuidanceOutput update(msgs::FlightMode mode, bool entered, double time_in_mode_s,
                                      double target_height_m, double height, double vz,
                                      const Vec3& position, double dt) noexcept;

  /// Speed- and acceleration-limited step of a 1-D reference toward `target`.
  /// Updates `pos` and `vel` in place and returns the reference acceleration.
  [[nodiscard]] static double shape(double target, double max_speed, double max_accel, double dt,
                                    double& pos, double& vel) noexcept;

 private:
  void descend(double max_speed, double dt) noexcept;

  GuidanceConfig config_;
  double height_ref_ = 0.0;
  double vz_ref_ = 0.0;
  double az_ref_ = 0.0;
  Vec3 hold_;
};

/// Touchdown: base height below `height_m` and |vz| below `speed_mps` for `confirm_cycles`
/// consecutive cycles while descending (DESCENT or ABORT).
class TouchdownDetector {
 public:
  explicit TouchdownDetector(const TouchdownConfig& config) noexcept : config_(config) {}
  void reset() noexcept { count_ = 0; }
  /// Returns true once confirmed (and keeps returning true while the condition holds).
  [[nodiscard]] bool update(bool descending, double height, double vz) noexcept;

 private:
  TouchdownConfig config_;
  int count_ = 0;
};

}  // namespace hoverslam
