#include "hoverslam/fault_monitor.hpp"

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

/// Bit of `code` in TelemetryState.active_faults (value - 1); 0 for NONE.
[[nodiscard]] constexpr std::uint32_t bit(FaultCode code) noexcept {
  const auto value = static_cast<std::uint32_t>(code);
  return value == 0U || value > 32U ? 0U : 1U << (value - 1U);
}

}  // namespace

FaultMonitor::FaultMonitor(const FaultConfig& config, double settle_time_s) noexcept
    : config_(config), settle_s_(settle_time_s) {}

bool FaultMonitor::active(FaultCode code) const noexcept {
  return (mask_ & bit(code)) != 0U;
}

bool FaultMonitor::abort_required() const noexcept {
  constexpr std::uint32_t kAbortMask = bit(FaultCode::kImuInvalid) | bit(FaultCode::kGnssLost) |
                                       bit(FaultCode::kEnginePressure) |
                                       bit(FaultCode::kAttitudeLimit);
  return (mask_ & kAbortMask) != 0U;
}

void FaultMonitor::set(FaultCode code, bool active, float value, EventQueue& events) noexcept {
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
  events.fault(code, active, Severity::kCritical, value);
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
  evaluate(FaultCode::kPropellantLow,
           in.climbing_or_hovering && in.propellant_kg < in.propellant_needed_kg, 0.0, 1.0e9, dt,
           Severity::kWarning, static_cast<float>(in.propellant_kg), events);
}

}  // namespace hoverslam
