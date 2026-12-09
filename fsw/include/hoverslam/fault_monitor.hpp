#pragma once

// Fault detection (FDIR). Each FaultCode has a persistence filter: it is raised after its
// condition holds for a raise time and cleared after it is false for a clear time.
// Raise and clear emit FAULT_RAISED / FAULT_CLEARED events. The flight computer decides the
// response: abort-class faults drive the mode machine into ABORT while airborne.

#include <array>
#include <cstddef>
#include <cstdint>

#include "hoverslam/config.hpp"
#include "hoverslam/event_queue.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/state_access.hpp"

namespace hoverslam {

/// Bit of `code` in TelemetryState.active_faults (value - 1); 0 for NONE.
[[nodiscard]] constexpr std::uint32_t fault_bit(msgs::FaultCode code) noexcept {
  const auto value = static_cast<std::uint32_t>(code);
  return value == 0U || value > 32U ? 0U : 1U << (value - 1U);
}

/// Faults that abort an airborne vehicle (docs/icd.md section 9), NAV_INVALID among them: the
/// fallback descent on the backup estimator (section 9.1).
inline constexpr std::uint32_t kAbortFaultMask =
    fault_bit(msgs::FaultCode::kImuInvalid) | fault_bit(msgs::FaultCode::kGnssLost) |
    fault_bit(msgs::FaultCode::kEnginePressure) | fault_bit(msgs::FaultCode::kAttitudeLimit) |
    fault_bit(msgs::FaultCode::kNavInvalid);

/// Faults that refuse LAUNCH and LAND_AT with FAULT_ACTIVE (docs/icd.md section 8.1): the
/// abort set (NAV_INVALID included) and PROPELLANT_LOW. Warnings such as LOOP_OVERRUN (one
/// slow cycle) and ALTIMETER_INVALID do not block a command.
inline constexpr std::uint32_t kCommandBlockingFaultMask =
    kAbortFaultMask | fault_bit(msgs::FaultCode::kPropellantLow);

/// Everything the monitors look at in one cycle.
struct FaultInputs {
  double dt_s = 0.01;
  bool airborne = false;          ///< Flight mode is ASCENT, HOVER, DESCENT or ABORT.
  bool propellant_check = false;  ///< The propellant check applies (ASCENT, HOVER, DIVERT,
                                  ///< TERMINAL_DESCENT).
  bool imu_ok = true;             ///< IMU valid and finite.
  bool new_gnss_fix = false;      ///< A new valid fix arrived this cycle.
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
  bool nav_invalid = false;           ///< The navigation filter's status is INVALID.
  /// A divert plan was not ready at its handoff cycle last cycle (real-time pacing):
  /// 1 the first plan, 2 a re-plan; 0 none.
  int planner_overrun = 0;
};

class FaultMonitor {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  FaultMonitor(const FaultConfig& config, double settle_time_s) noexcept;

  void update(const FaultInputs& in, EventQueue& events) noexcept;

  /// Raises or clears a fault immediately (executive-detected faults such as LOCKSTEP_LOST).
  void set(msgs::FaultCode code, bool active, float value, EventQueue& events,
           msgs::Severity severity = msgs::Severity::kCritical) noexcept;

  [[nodiscard]] bool active(msgs::FaultCode code) const noexcept;
  /// TelemetryState.active_faults: bit (code - 1) per active fault.
  [[nodiscard]] std::uint32_t active_mask() const noexcept { return mask_; }
  /// True if an active fault requires an abort when airborne.
  [[nodiscard]] bool abort_required() const noexcept { return (mask_ & kAbortFaultMask) != 0U; }
  /// True if an active fault refuses LAUNCH and LAND_AT (kCommandBlockingFaultMask).
  [[nodiscard]] bool blocks_flight_commands() const noexcept {
    return (mask_ & kCommandBlockingFaultMask) != 0U;
  }

 private:
  struct Filter {
    bool active = false;
    double true_s = 0.0;
    double false_s = 0.0;
  };
  static constexpr std::size_t kCount = 19;  // FaultCode values 0..18
  static_assert(msgs::is_valid(static_cast<msgs::FaultCode>(kCount - 1)) &&
                    !msgs::is_valid(static_cast<msgs::FaultCode>(kCount)),
                "kCount must cover every FaultCode");

  void evaluate(msgs::FaultCode code, bool condition, double raise_s, double clear_s, double dt,
                msgs::Severity severity, float value, EventQueue& events) noexcept;

  FaultConfig config_;
  double settle_s_;  ///< Engine settle time before the chamber-pressure check applies.
  std::array<Filter, kCount> filters_{};
  std::uint32_t mask_ = 0;
  double since_fix_s_ = 0.0;
  int imu_bad_cycles_ = 0;  ///< Consecutive cycles with an unusable IMU sample.
  std::uint32_t nav_invalid_cycles_ = 0;  ///< Consecutive cycles with nav_status INVALID.
};

}  // namespace hoverslam
