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
/// fallback descent on the backup estimator (section 9.1); and the two disagreements of
/// measurement management that leave no majority (docs/fdir.md section 3.6): IMU_DISAGREE and
/// GNSS_DISAGREE.
inline constexpr std::uint32_t kAbortFaultMask =
    fault_bit(msgs::FaultCode::kImuInvalid) | fault_bit(msgs::FaultCode::kGnssLost) |
    fault_bit(msgs::FaultCode::kEnginePressure) | fault_bit(msgs::FaultCode::kAttitudeLimit) |
    fault_bit(msgs::FaultCode::kNavInvalid) | fault_bit(msgs::FaultCode::kImuDisagree) |
    fault_bit(msgs::FaultCode::kGnssDisagree);

/// Faults that refuse LAUNCH and LAND_AT with FAULT_ACTIVE (docs/icd.md section 8.1): the
/// abort set (NAV_INVALID included), PROPELLANT_LOW and SENSOR_REDUNDANCY_LOW (docs/fdir.md
/// section 3.6). Warnings such as LOOP_OVERRUN (one slow cycle), ALTIMETER_INVALID and
/// ALTIMETER_DISAGREE do not block a command.
inline constexpr std::uint32_t kCommandBlockingFaultMask =
    kAbortFaultMask | fault_bit(msgs::FaultCode::kPropellantLow) |
    fault_bit(msgs::FaultCode::kSensorRedundancyLow);

/// Faults that refuse LAND_AT only: the command-blocking set and NAV_MONITOR (docs/fdir.md
/// section 3.7: a common GNSS drift the filter has taken into b_p; a divert already running
/// continues).
inline constexpr std::uint32_t kLandAtBlockingFaultMask =
    kCommandBlockingFaultMask | fault_bit(msgs::FaultCode::kNavMonitor);

/// Index of each sensor kind in the per-kind arrays of SensorHealth and of the management
/// record: IMU, GNSS, altimeter.
inline constexpr std::size_t kImuKind = 0;
inline constexpr std::size_t kGnssKind = 1;
inline constexpr std::size_t kAltimeterKind = 2;

/// What measurement management reports to FDIR after a frame (docs/fdir.md section 3.6).
struct ManagementInputs {
  bool enabled = false;  ///< nav.toml management.enabled; false: none of the stage-3 faults.
  std::array<msgs::SensorSetStatus, 3> set_status{};
  /// Per kind: a unit is isolated (a kind with no usable unit but none isolated has lost its
  /// samples together: out of range, an outage; the kind's stage-2 fault covers it).
  std::array<bool, 3> any_isolated{};
  /// Per kind: the largest cross-comparison statistic of its units, as a fraction of the
  /// threshold (the DISAGREE faults' value).
  std::array<double, 3> statistic{};
  std::uint32_t monitor_flags = 0;  ///< docs/nav.md section 12.8.
  /// Raise times of GNSS_DISAGREE and ALTIMETER_DISAGREE: the tie-break's decision time
  /// (tie_break_decision_s), so that it decides first (FDIR-7).
  double gnss_disagree_raise_s = 0.0;
  double altimeter_disagree_raise_s = 0.0;
};

/// The longest the tie-break of two receivers or altimeters takes to decide (docs/nav.md
/// section 12.11), `window` and `isolate` in epochs of the kind's rate: the miscompare and the
/// verdict both read window means, so a step offset is fully in the far unit's window mean
/// at most window - 1 epochs after the first miscompare; the persistence run then reaches
/// `isolate` isolate - 1 epochs later. One more epoch covers the epochs' timing against the
/// frames (an epoch completes on its timeout, section 12.10). GNSS: (5 + 3 - 1) / 10 Hz =
/// 0.7 s, under the outage response on the fused frame (GNSS_LOST, about 0.9 s after the
/// last fused fix); altimeters: (10 + 5 - 1) / 100 Hz = 0.14 s.
[[nodiscard]] constexpr double tie_break_decision_s(int window, int isolate,
                                                    double rate_hz) noexcept {
  return static_cast<double>(window + isolate - 1) / rate_hz;
}

/// The kind is down to one usable unit, or to none with one isolated: SENSOR_REDUNDANCY_LOW
/// (docs/fdir.md section 3.6, FDIR-8).
[[nodiscard]] constexpr bool redundancy_low(msgs::SensorSetStatus status,
                                            bool any_isolated) noexcept {
  return status == msgs::SensorSetStatus::kSimplex ||
         (status == msgs::SensorSetStatus::kNone && any_isolated);
}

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
  ManagementInputs management;  ///< Measurement management's report of this frame.
  /// The altimeters are expected to return (on the ground, or airborne below
  /// altimeter_check_below_m): only then does their redundancy count.
  bool altimeter_expected = true;
};

class FaultMonitor {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  FaultMonitor(const FaultConfig& config, double settle_time_s) noexcept;

  void update(const FaultInputs& in, EventQueue& events) noexcept;

  /// Raises or clears a fault immediately (executive-detected faults such as LOCKSTEP_LOST;
  /// TOUCHDOWN_DISAGREE from the touchdown judgement, a warning).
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
  /// True if an active fault refuses LAND_AT (kLandAtBlockingFaultMask).
  [[nodiscard]] bool blocks_land_at() const noexcept {
    return (mask_ & kLandAtBlockingFaultMask) != 0U;
  }
  /// SENSOR_REDUNDANCY_LOW on the IMUs or the receivers as of the last update(): a running
  /// divert is abandoned (DIVERT_ABANDONED reason 6, docs/fdir.md section 3.6).
  [[nodiscard]] bool navigation_redundancy_low() const noexcept { return nav_redundancy_low_; }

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
  bool nav_redundancy_low_ = false;
  /// The stage-3 faults of measurement management (11 to 15; docs/fdir.md section 3).
  void update_management(const FaultInputs& in, EventQueue& events) noexcept;
};

}  // namespace hoverslam
