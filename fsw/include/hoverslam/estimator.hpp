#pragma once

// Navigation. StateEstimator is the seam between sensors and GNC: stage 1 ships
// CascadedEstimator (complementary attitude filter + per-axis position/velocity Kalman
// filters); stage 2 can swap in a full error-state EKF behind the same interface.

#include <cstdint>

#include "hoverslam/config.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"

namespace hoverslam {

/// Best estimate of the vehicle state. Position and velocity are of the center of mass in
/// the world frame (ENU, origin at the pad center on the ground).
struct NavState {
  Vec3 position_m;
  Vec3 velocity_mps;
  Quat attitude;            ///< Body to world.
  Vec3 body_rate_radps;     ///< Body frame.
  Vec3 accel_world_mps2;    ///< Kinematic acceleration used in the last prediction.
  Vec3 position_sigma_m;    ///< 1-sigma position uncertainty per axis.
  Vec3 velocity_sigma_mps;  ///< 1-sigma velocity uncertainty per axis.
  /// Consecutive updates without a usable IMU sample (0: the IMU was used this cycle).
  /// While it is non-zero the state is dead-reckoned on the actuator model (see
  /// set_thrust_estimate) and corrected with GNSS and the altimeter.
  std::uint32_t imu_outage_cycles = 0;
  bool initialized = false;
};

class StateEstimator {
 public:
  StateEstimator() = default;
  virtual ~StateEstimator() = default;
  StateEstimator(const StateEstimator&) = delete;
  StateEstimator& operator=(const StateEstimator&) = delete;
  StateEstimator(StateEstimator&&) = delete;
  StateEstimator& operator=(StateEstimator&&) = delete;

  /// Forgets all state; the next update re-initializes from the sensors.
  virtual void reset() noexcept = 0;
  /// Propagates by `dt_s` with the IMU and applies the aiding measurements in `frame`.
  virtual void update(const msgs::SensorFrame& frame, double dt_s) noexcept = 0;
  [[nodiscard]] virtual const NavState& state() const noexcept = 0;
  /// Engine thrust (from the chamber pressure) and vehicle mass for this cycle, for an
  /// IMU-free prediction while the IMU is out. Call before update(); 0 thrust = engine off.
  virtual void set_thrust_estimate(double thrust_n, double mass_kg) noexcept {
    (void)thrust_n;
    (void)mass_kg;
  }
};

/// Two-state (position, velocity) Kalman filter for one world axis, driven by a known
/// acceleration input. Covariance is stored as its three unique entries.
class AxisKalman {
 public:
  void reset(double position, double velocity, double position_var, double velocity_var) noexcept;
  void predict(double accel, double dt, double accel_var) noexcept;
  /// Scalar position measurement with variance `var`.
  void update_position(double measured, double var) noexcept;
  /// Scalar velocity measurement with variance `var`.
  void update_velocity(double measured, double var) noexcept;

  [[nodiscard]] double position() const noexcept { return p_; }
  [[nodiscard]] double velocity() const noexcept { return v_; }
  [[nodiscard]] double position_var() const noexcept { return ppp_; }
  [[nodiscard]] double velocity_var() const noexcept { return pvv_; }

 private:
  double p_ = 0.0;
  double v_ = 0.0;
  double ppp_ = 1.0;  ///< var(p)
  double ppv_ = 0.0;  ///< cov(p, v)
  double pvv_ = 1.0;  ///< var(v)
};

/// Stage-1 estimator.
///
/// Attitude: gyro integration (quaternion exponential map) with a complementary correction
/// that slowly rotates the measured specific force onto the expected one. The expected
/// specific force is (a_ref - g), with a_ref the low-passed derivative of GNSS velocity, so
/// the correction stays unbiased during sustained accelerations; it is gated off when the
/// magnitudes disagree (e.g. while thrust is changing quickly).
///
/// Translation: one AxisKalman per world axis. Prediction uses the specific force rotated
/// to the world frame plus gravity; GNSS position and velocity (lever-arm corrected) and the
/// tilt-compensated altimeter are the measurements.
class CascadedEstimator final : public StateEstimator {
 public:
  CascadedEstimator(VehicleConfig vehicle, const EstimatorConfig& config) noexcept;

  void reset() noexcept override;
  void update(const msgs::SensorFrame& frame, double dt_s) noexcept override;
  [[nodiscard]] const NavState& state() const noexcept override { return state_; }
  void set_thrust_estimate(double thrust_n, double mass_kg) noexcept override {
    thrust_n_ = thrust_n;
    mass_kg_ = mass_kg;
  }

  /// Diagnostics for tests: whether the last update applied the gravity correction.
  [[nodiscard]] bool attitude_corrected() const noexcept { return corrected_; }

 private:
  void initialize(const msgs::SensorFrame& frame) noexcept;
  void propagate_attitude(const msgs::SensorFrame& frame, double dt_s) noexcept;
  void propagate_model(const msgs::SensorFrame& frame, double dt_s) noexcept;
  [[nodiscard]] Vec3 tilt_error(const Vec3& force_body) noexcept;
  void update_reference_accel(const msgs::SensorFrame& frame, double dt_s) noexcept;
  void apply_gnss(const msgs::SensorFrame& frame) noexcept;
  void apply_altimeter(const msgs::SensorFrame& frame) noexcept;

  VehicleConfig vehicle_;
  EstimatorConfig config_;
  NavState state_;
  AxisKalman axis_x_;
  AxisKalman axis_y_;
  AxisKalman axis_z_;
  Vec3 ref_accel_world_;  ///< Low-passed GNSS-derived kinematic acceleration.
  Vec3 last_gnss_velocity_;
  double thrust_n_ = 0.0;    ///< Thrust estimate for the IMU-free model.
  double mass_kg_ = 0.0;     ///< Mass estimate for the IMU-free model (0: unknown).
  Vec3 model_force_;         ///< Body specific force from the model, last outage cycle.
  Vec3 model_alpha_bias_;    ///< Estimated unmodelled angular acceleration (body).
  double recovery_s_ = 0.0;  ///< Remaining fast-correction time after a long IMU outage.
  double since_last_fix_s_ = 0.0;
  std::uint32_t last_fix_count_ = 0;
  bool have_fix_ = false;
  bool corrected_ = false;
};

}  // namespace hoverslam
