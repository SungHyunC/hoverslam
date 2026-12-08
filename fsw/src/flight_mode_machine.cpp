#include "hoverslam/flight_mode_machine.hpp"

#include <cmath>

#include "hoverslam/event_queue.hpp"
#include "hoverslam/msgs/messages.hpp"

namespace hoverslam {

using msgs::FlightMode;
using msgs::NackReason;

bool FlightModeMachine::is_airborne(FlightMode mode) noexcept {
  return mode == FlightMode::kAscent || mode == FlightMode::kHover ||
         mode == FlightMode::kDescent || mode == FlightMode::kAbort ||
         mode == FlightMode::kDivert || mode == FlightMode::kTerminalDescent;
}

void FlightModeMachine::complete_boot(double met_s, EventQueue& events) noexcept {
  if (mode_ == FlightMode::kBoot) {
    transition(FlightMode::kIdle, met_s, events);
  }
}

NackReason FlightModeMachine::execute(const msgs::Command& cmd, double met_s,
                                      EventQueue& events) noexcept {
  switch (cmd.opcode) {
    case msgs::CommandOpcode::kNoop:
      return NackReason::kNone;
    case msgs::CommandOpcode::kArm:
      if (mode_ != FlightMode::kIdle) {
        return NackReason::kInvalidInMode;
      }
      transition(FlightMode::kArmed, met_s, events);
      return NackReason::kNone;
    case msgs::CommandOpcode::kDisarm:
      if (mode_ != FlightMode::kArmed) {
        return NackReason::kInvalidInMode;
      }
      transition(FlightMode::kIdle, met_s, events);
      return NackReason::kNone;
    case msgs::CommandOpcode::kLaunch:
      if (mode_ != FlightMode::kArmed) {
        return NackReason::kInvalidInMode;
      }
      target_altitude_m_ = static_cast<double>(cmd.target_altitude_m);
      hover_duration_s_ = static_cast<double>(cmd.hover_duration_s);
      transition(FlightMode::kAscent, met_s, events);
      return NackReason::kNone;
    case msgs::CommandOpcode::kAbort:
      if (mode_ != FlightMode::kAscent && mode_ != FlightMode::kHover &&
          mode_ != FlightMode::kDescent && mode_ != FlightMode::kDivert &&
          mode_ != FlightMode::kTerminalDescent) {
        return NackReason::kInvalidInMode;
      }
      transition(FlightMode::kAbort, met_s, events);
      return NackReason::kNone;
    case msgs::CommandOpcode::kLandAt:
      // Valid in ASCENT and HOVER (docs/icd.md section 9). Stage-2 stub: the arguments and
      // the mode are checked, then the divert is refused until guidance implements it.
      if (mode_ != FlightMode::kAscent && mode_ != FlightMode::kHover) {
        return NackReason::kInvalidInMode;
      }
      return NackReason::kNotImplemented;
  }
  return NackReason::kInvalidInMode;  // Unreachable: decode rejects undefined opcodes.
}

void FlightModeMachine::update(const ModeConditions& c, EventQueue& events) noexcept {
  const double in_mode_s = c.met_s - entry_met_s_;
  switch (mode_) {
    case FlightMode::kAscent:
    case FlightMode::kHover:
    case FlightMode::kDescent:
    case FlightMode::kDivert:
    case FlightMode::kTerminalDescent:
      if (c.abort_fault) {
        transition(FlightMode::kAbort, c.met_s, events);
        return;
      }
      break;
    case FlightMode::kBoot:
    case FlightMode::kIdle:
    case FlightMode::kArmed:
    case FlightMode::kLanded:
    case FlightMode::kAbort:
      break;
  }
  switch (mode_) {
    case FlightMode::kAscent: {
      if (c.propellant_low) {
        transition(FlightMode::kDescent, c.met_s, events);
        break;
      }
      const bool at_altitude =
          std::abs(c.height_m - target_altitude_m_) < timings_.hover_capture_altitude_m &&
          std::abs(c.vertical_speed_mps) < timings_.hover_capture_speed_mps;
      if (at_altitude) {
        transition(FlightMode::kHover, c.met_s, events);
      }
      break;
    }
    case FlightMode::kHover:
      if (c.propellant_low || in_mode_s >= hover_duration_s_) {
        transition(FlightMode::kDescent, c.met_s, events);
      }
      break;
    case FlightMode::kDivert:
      // Not entered yet (LAND_AT is NACKed NOT_IMPLEMENTED). The terminal gate and plan loss
      // belong to the guidance implementation; propellant low already has its meaning here.
      if (c.propellant_low) {
        transition(FlightMode::kDescent, c.met_s, events);
      }
      break;
    case FlightMode::kDescent:
    case FlightMode::kAbort:
    case FlightMode::kTerminalDescent:
      if (c.touchdown) {
        transition(FlightMode::kLanded, c.met_s, events);
      }
      break;
    case FlightMode::kLanded:
      if (in_mode_s >= timings_.landed_settle_s) {
        transition(FlightMode::kIdle, c.met_s, events);
      }
      break;
    case FlightMode::kBoot:
    case FlightMode::kIdle:
    case FlightMode::kArmed:
      break;
  }
}

void FlightModeMachine::transition(FlightMode to, double met_s, EventQueue& events) noexcept {
  const msgs::Severity severity =
      to == FlightMode::kAbort ? msgs::Severity::kError : msgs::Severity::kInfo;
  events.mode_change(mode_, to, severity);
  mode_ = to;
  entry_met_s_ = met_s;
  ++transitions_;
}

}  // namespace hoverslam
