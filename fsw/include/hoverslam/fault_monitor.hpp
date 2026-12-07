#pragma once

// Fault detection (FDIR, stage-1 scope). Each FaultCode has a persistence filter: it is raised
// after its condition holds for a raise time and cleared after it is false for a clear time.
// Raise and clear emit FAULT_RAISED / FAULT_CLEARED events. The flight computer decides the
// response: abort-class faults drive the mode machine into ABORT while airborne.

#include <array>
#include <cstddef>
#include <cstdint>

#include "hoverslam/config.hpp"
#include "hoverslam/event_queue.hpp"
#include "hoverslam/msgs/messages.hpp"

namespace hoverslam {

/// Everything the monitors look at in one cycle.
struct FaultInputs {
  double dt_s = 0.01;
  bool airborne = false;              ///< Flight mode is ASCENT, HOVER, DESCENT or ABORT.
  bool climbing_or_hovering = false;  ///< ASCENT or HOVER (propellant check applies).
  bool imu_ok = true;                 ///< IMU valid and finite.
  bool new_gnss_fix = false;          ///< A new valid fix arrived this cycle.
  bool altimeter_valid = true;
  double height_m = 0.0;  ///< Estimated base height.
  double tilt_rad = 0.0;  ///< Estimated tilt from vertical.
  bool engine_on_cmd = false;
  double engine_on_time_s = 0.0;      ///< Time since the engine was commanded on.
  double expected_throttle = 0.0;     ///< Throttle the engine should be producing now.
  double measured_throttle = 0.0;     ///< Chamber pressure / max chamber pressure.
  double propellant_kg = 0.0;         ///< Estimated remaining propellant.
  double propellant_needed_kg = 0.0;  ///< Propellant to land from here plus the reserve.
  bool overrun = false;               ///< The previous cycle exceeded its time budget.
};

class FaultMonitor {
 public:
  FaultMonitor(const FaultConfig& config, double settle_time_s) noexcept;

  void update(const FaultInputs& in, EventQueue& events) noexcept;

  /// Raises or clears a fault immediately (executive-detected faults such as LOCKSTEP_LOST).
  void set(msgs::FaultCode code, bool active, float value, EventQueue& events) noexcept;

  [[nodiscard]] bool active(msgs::FaultCode code) const noexcept;
  /// TelemetryState.active_faults: bit (code - 1) per active fault.
  [[nodiscard]] std::uint32_t active_mask() const noexcept { return mask_; }
  /// True if an active fault requires an abort when airborne.
  [[nodiscard]] bool abort_required() const noexcept;

 private:
  struct Filter {
    bool active = false;
    double true_s = 0.0;
    double false_s = 0.0;
  };
  static constexpr std::size_t kCount = 9;  // FaultCode values 0..8

  void evaluate(msgs::FaultCode code, bool condition, double raise_s, double clear_s, double dt,
                msgs::Severity severity, float value, EventQueue& events) noexcept;

  FaultConfig config_;
  double settle_s_;  ///< Engine settle time before the chamber-pressure check applies.
  std::array<Filter, kCount> filters_{};
  std::uint32_t mask_ = 0;
  double since_fix_s_ = 0.0;
  int imu_bad_cycles_ = 0;  ///< Consecutive cycles with an unusable IMU sample.
};

}  // namespace hoverslam
