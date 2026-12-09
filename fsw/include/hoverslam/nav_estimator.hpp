#pragma once

// The flight estimator (docs/fsw/README.md, Estimation).
//
// The error-state EKF of docs/nav.md (nav::NavFilter, behind the measurement management of
// section 12: nav::ManagedFilter) is the primary estimate: guidance and
// control fly on its output whenever it is usable (NOMINAL or DEGRADED, and finite). The
// stage-1 CascadedEstimator runs beside it on every frame as an independent backup, for the
// cases in which the filter's estimate must not or cannot be used (docs/icd.md section 9.1):
//
//   * the fallback descent: the IMU lost in flight (IMU_INVALID) or the filter INVALID, which
//     includes an estimate that is not finite (status());
//   * the touchdown zone of a descent flown on the backup (FlightComputer::backup_required);
//   * on the pad until the filter has aligned (UNINITIALIZED, ALIGNING).
//
// The backup reads the frame the filter reads (docs/fdir.md FDIR-3): with management on, the
// fused frame of the units management has checked and not isolated (backup_sample()), so a
// unit the filter no longer trusts never reaches the backup either; with management off, unit
// A, as in stage 2.
//
// While the IMU is usable the backup gates its GNSS position and altimeter measurements
// (CascadedEstimator), so the sensor fault that made the filter INVALID does not pull it too.
//
// The flight computer picks the source every cycle with select(); state() is the picked one.
// No heap allocation and no exceptions after construction.

#include <array>
#include <cstdint>

#include "hoverslam/config.hpp"
#include "hoverslam/cycle_stats.hpp"
#include "hoverslam/estimator.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/nav/management.hpp"
#include "hoverslam/nav/nav_filter.hpp"
#include "hoverslam/state_access.hpp"

namespace hoverslam {

/// Test hook (NavEstimator::inject_error): an error added to the selected estimate, as a
/// sensor or filter fault would put it there. Zero is no error.
struct EstimateError {
  Vec3 position_m;
  Vec3 velocity_mps;
  double roll_rad = 0.0;  ///< Attitude error about body x.

  [[nodiscard]] bool any() const noexcept {
    return position_m.x != 0.0 || position_m.y != 0.0 || position_m.z != 0.0 ||
           velocity_mps.x != 0.0 || velocity_mps.y != 0.0 || velocity_mps.z != 0.0 ||
           roll_rad != 0.0;
  }
};

class NavEstimator {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  NavEstimator(const VehicleConfig& vehicle, const EstimatorConfig& backup,
               const nav::Params& params) noexcept;

  /// Thrust and mass for the backup's IMU-free model (see StateEstimator). Call before update().
  void set_thrust_estimate(double thrust_n, double mass_kg) noexcept {
    backup_.set_thrust_estimate(thrust_n, mass_kg);
  }
  /// Steps the filter and the backup on one SensorFrame (`meta`: its header).
  void update(const msgs::SensorFrame& frame, const msgs::PacketMeta& meta, double dt_s) noexcept;
  /// Whether IMU_INVALID is active, for the backup's gates (CascadedEstimator::set_imu_lost).
  /// Call before update().
  void set_imu_lost(bool lost) noexcept { backup_.set_imu_lost(lost); }
  /// The attitude controller's gimbal-angle bias, for the backup's IMU-free model
  /// (CascadedEstimator::set_gimbal_bias). Call before update().
  void set_gimbal_bias(const std::array<double, 2>& beta_rad) noexcept {
    backup_.set_gimbal_bias(beta_rad);
  }
  /// Picks the source of state(): the backup if `backup` is true or the filter is not usable.
  /// Returns true if the source changed.
  bool select(bool backup) noexcept;

  /// The estimate guidance and control use.
  [[nodiscard]] const NavState& state() const noexcept {
    if (error_.any()) {
      return shown_;
    }
    return selected();
  }
  /// Test hook: adds `error` to state() from now on, through update() and select(), until it
  /// is replaced (a zero error removes it). The filter, the backup and status() are untouched,
  /// so this is an estimate that is wrong while the navigation reports nothing.
  void inject_error(const EstimateError& error) noexcept {
    error_ = error;
    refresh_shown();
  }
  [[nodiscard]] bool on_backup() const noexcept { return on_backup_; }
  /// Initialized and valid, NOMINAL or DEGRADED (docs/nav.md section 7.3), with a finite
  /// estimate (estimate_finite()).
  [[nodiscard]] bool filter_usable() const noexcept;
  /// The filter's status, or INVALID while its estimate is not finite, whatever the filter
  /// reports (docs/icd.md section 9.1). A finite but absurd IMU sample (a rate of 1e300 rad/s)
  /// passes the IMU checks and makes the attitude, then P, NaN; the filter's own status stays
  /// NOMINAL until it has rejected enough GNSS fixes to reset, and without GNSS for good. FDIR,
  /// the modes and telemetry read this status.
  [[nodiscard]] msgs::NavStatus status() const noexcept {
    return finite_ ? filter_.filter().status() : msgs::NavStatus::kInvalid;
  }
  /// Every number of filter_state() that guidance and control use (position, velocity,
  /// attitude, body rate, acceleration) and the bias estimates are finite. True before
  /// alignment.
  [[nodiscard]] bool estimate_finite() const noexcept { return finite_; }
  /// The filter's output record of the last frame (docs/nav.md sections 4.5 and 10.2).
  [[nodiscard]] const nav::Record& record() const noexcept { return filter_.record(); }
  [[nodiscard]] const nav::NavFilter& filter() const noexcept { return filter_.filter(); }
  /// nav.toml management.enabled: the filter and the backup read the fused frame.
  [[nodiscard]] bool managed() const noexcept { return filter_.managed(); }
  /// Measurement management's record of the last frame (docs/nav.md section 12): the
  /// SensorHealth fields, the frame's events and the fused frame.
  [[nodiscard]] const nav::ManagementRecord& management() const noexcept {
    return filter_.management();
  }
  /// The sample the backup read on the last frame (docs/fdir.md FDIR-3).
  [[nodiscard]] const SensorSample& backup_input() const noexcept { return backup_input_; }
  /// The filter's output as a NavState (zero and not initialized before alignment).
  [[nodiscard]] const NavState& filter_state() const noexcept { return output_; }
  [[nodiscard]] const NavState& backup_state() const noexcept { return backup_.state(); }
  [[nodiscard]] const GateStats& backup_gates() const noexcept { return backup_.gate_stats(); }
  /// Wall time of the filter step (nav::ManagedFilter::step, management included) per frame; diagnostics only.
  [[nodiscard]] const CycleStats& filter_time() const noexcept { return filter_time_; }
  /// filter_time() of the steps that fused a GNSS fix (a position or velocity update, or a
  /// reset: docs/nav.md sections 4.4 and 7.4), the most expensive ones; diagnostics only.
  [[nodiscard]] const CycleStats& filter_gnss_time() const noexcept { return filter_gnss_time_; }

 private:
  /// The backup's sample of this frame: the fused frame with management on, unit A without.
  [[nodiscard]] SensorSample backup_sample(const msgs::SensorFrame& frame) noexcept;

  nav::ManagedFilter filter_;
  CascadedEstimator backup_;
  SensorSample backup_input_;
  std::uint32_t backup_altimeter_count_ = 0;  ///< The fused altimeter count the backup read.
  NavState output_;
  CycleStats filter_time_;
  CycleStats filter_gnss_time_;
  [[nodiscard]] const NavState& selected() const noexcept {
    return on_backup_ ? backup_.state() : output_;
  }
  void refresh_shown() noexcept;

  EstimateError error_;
  NavState shown_;  ///< selected() plus error_, while error_.any().
  bool on_backup_ = true;
  bool finite_ = true;
};

}  // namespace hoverslam
