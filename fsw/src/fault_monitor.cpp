#include "hoverslam/fault_monitor.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "hoverslam/config.hpp"
#include "hoverslam/event_queue.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"

namespace hoverslam {
namespace {

using msgs::FaultCode;
using msgs::Severity;

/// Clear time for faults whose condition is instantaneous.
constexpr double kDefaultClearS = 0.5;
/// Saturation of the consecutive-cycle counters (about 1.4 years at 100 Hz).
constexpr std::uint32_t kMaxCycleCount = 0xFFFF'FFFFU;

[[nodiscard]] constexpr std::uint32_t bit(FaultCode code) noexcept {
  return fault_bit(code);
}

}  // namespace

FaultMonitor::FaultMonitor(const FaultConfig& config, double settle_time_s) noexcept
    : config_(config), settle_s_(settle_time_s) {}

bool FaultMonitor::active(FaultCode code) const noexcept {
  return (mask_ & bit(code)) != 0U;
}

void FaultMonitor::set(FaultCode code, bool active, float value, EventQueue& events,
                       Severity severity) noexcept {
  const auto index = static_cast<std::size_t>(code);
  if (code == FaultCode::kNone || index >= kCount) {
    return;
  }
  Filter& f = element(filters_, index);
  if (f.active == active) {
    return;
  }
  f.active = active;
  f.true_s = 0.0;
  f.false_s = 0.0;
  mask_ = active ? (mask_ | bit(code)) : (mask_ & ~bit(code));
  events.fault(code, active, severity, value);
}

void FaultMonitor::evaluate(FaultCode code, bool condition, double raise_s, double clear_s,
                            double dt, Severity severity, float value,
                            EventQueue& events) noexcept {
  Filter& f = element(filters_, static_cast<std::size_t>(code));
  if (condition) {
    f.true_s += dt;
    f.false_s = 0.0;
  } else {
    f.false_s += dt;
    f.true_s = 0.0;
  }
  if (!f.active && condition && f.true_s >= raise_s) {
    f.active = true;
    mask_ |= bit(code);
    events.fault(code, true, severity, value);
  } else if (f.active && !condition && f.false_s >= clear_s) {
    f.active = false;
    mask_ &= ~bit(code);
    events.fault(code, false, severity, value);
  }
}

void FaultMonitor::update(const FaultInputs& in, EventQueue& events) noexcept {
  const double dt = in.dt_s;
  since_fix_s_ = in.new_gnss_fix ? 0.0 : since_fix_s_ + dt;

  // IMU: a fault only after imu_persist_cycles consecutive unusable samples; the estimator
  // coasts through shorter dropouts.
  imu_bad_cycles_ = in.imu_ok ? 0 : imu_bad_cycles_ + 1;
  evaluate(FaultCode::kImuInvalid, imu_bad_cycles_ >= config_.imu_persist_cycles, 0.0,
           kDefaultClearS, dt, Severity::kCritical, static_cast<float>(imu_bad_cycles_), events);
  evaluate(FaultCode::kGnssLost, since_fix_s_ > config_.gnss_timeout_s, 0.0, 0.0, dt,
           Severity::kError, static_cast<float>(since_fix_s_), events);
  evaluate(FaultCode::kAltimeterInvalid,
           in.airborne && !in.altimeter_valid && in.height_m < config_.altimeter_check_below_m,
           config_.altimeter_persist_s, kDefaultClearS, dt, Severity::kWarning,
           static_cast<float>(in.height_m), events);

  const bool pressure_check = in.engine_on_cmd && in.engine_on_time_s > settle_s_;
  const double pressure_error = std::abs(in.measured_throttle - in.expected_throttle);
  evaluate(FaultCode::kEnginePressure,
           pressure_check && !(pressure_error <= config_.pressure_tolerance),
           config_.pressure_persist_s, kDefaultClearS, dt, Severity::kCritical,
           static_cast<float>(in.measured_throttle), events);

  // The tilt estimate is a dead-reckoned guess while the IMU is out; IMU_INVALID covers it.
  evaluate(FaultCode::kAttitudeLimit,
           in.airborne && in.imu_ok && in.tilt_rad > config_.max_tilt_rad, 0.0, kDefaultClearS, dt,
           Severity::kCritical, static_cast<float>(in.tilt_rad), events);
  evaluate(FaultCode::kLoopOverrun, in.overrun, 0.0, 1.0, dt, Severity::kWarning, 0.0F, events);
  // A warning: the divert's own response has already been taken (the request abandoned; a
  // first plan's overrun ends DIVERT through DIVERT_ABANDONED).
  evaluate(FaultCode::kPlannerOverrun, in.planner_overrun != 0, 0.0, 1.0, dt, Severity::kWarning,
           static_cast<float>(in.planner_overrun), events);
  evaluate(FaultCode::kPropellantLow,
           in.propellant_check && in.propellant_kg < in.propellant_needed_kg, 0.0, 1.0e9, dt,
           Severity::kWarning, static_cast<float>(in.propellant_kg), events);

  // The filter's own divergence detection (docs/nav.md section 7.4) is the persistence: raised
  // in the cycle the status becomes INVALID, cleared in the cycle it leaves it (ICD 7.1).
  nav_invalid_cycles_ =
      in.nav_invalid ? std::min(nav_invalid_cycles_, kMaxCycleCount - 1U) + 1U : 0U;
  evaluate(FaultCode::kNavInvalid, in.nav_invalid, 0.0, 0.0, dt, Severity::kCritical,
           static_cast<float>(nav_invalid_cycles_), events);
  update_management(in, events);
}

void FaultMonitor::update_management(const FaultInputs& in, EventQueue& events) noexcept {
  // With management off every condition is false: nothing is ever raised (FDIR-1).
  const ManagementInputs& m = in.management;
  const double dt = in.dt_s;
  const auto disagree = [&m](std::size_t kind) {
    return m.enabled && element(m.set_status, kind) == msgs::SensorSetStatus::kDuplexDisagree;
  };
  const auto statistic = [&m](std::size_t kind) {
    return static_cast<float>(element(m.statistic, kind));
  };
  // Two IMUs have no tie-break: management's persistence (docs/nav.md section 12.4) is the
  // raise time. Two receivers or altimeters wait for the tie-break to decide (FDIR-7): a
  // pair it settles isolates a unit and is no fault.
  evaluate(FaultCode::kImuDisagree, disagree(kImuKind), 0.0, kDefaultClearS, dt,
           Severity::kCritical, statistic(kImuKind), events);
  evaluate(FaultCode::kGnssDisagree, disagree(kGnssKind), m.gnss_disagree_raise_s,
           kDefaultClearS, dt, Severity::kCritical, statistic(kGnssKind), events);
  evaluate(FaultCode::kAltimeterDisagree, disagree(kAltimeterKind), m.altimeter_disagree_raise_s,
           kDefaultClearS, dt, Severity::kWarning, statistic(kAltimeterKind), events);

  // One usable unit or none left (docs/fdir.md section 3.6). Usable already has a window of
  // persistence, and a unit that comes back clears it. The altimeters count only where they
  // are expected to return, so the climb past their range is no loss of redundancy.
  bool low = false;
  bool nav_low = false;
  auto worst = msgs::SensorSetStatus::kNotManaged;
  for (std::size_t kind = 0; kind < 3; ++kind) {
    const msgs::SensorSetStatus status = element(m.set_status, kind);
    const bool counted = kind != kAltimeterKind || in.altimeter_expected;
    if (m.enabled && counted && redundancy_low(status, element(m.any_isolated, kind))) {
      low = true;
      nav_low = nav_low || kind != kAltimeterKind;
      worst = std::max(worst, status);
    }
  }
  nav_redundancy_low_ = nav_low;
  evaluate(FaultCode::kSensorRedundancyLow, low, 0.0, kDefaultClearS, dt, Severity::kWarning,
           static_cast<float>(worst), events);
  // The filter monitors (docs/nav.md section 12.8) evaluate their own windows: raised with
  // the flags, which already persist, and cleared after the flags have stayed clear for the
  // default clear time, so that a flag at its limit neither chatters nor opens LAND_AT for a
  // frame (docs/fdir.md section 3.7).
  evaluate(FaultCode::kNavMonitor, m.enabled && m.monitor_flags != 0U, 0.0, kDefaultClearS, dt,
           Severity::kWarning, static_cast<float>(m.monitor_flags), events);
}

}  // namespace hoverslam
