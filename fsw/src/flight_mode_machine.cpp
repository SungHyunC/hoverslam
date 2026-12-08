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

bool FlightModeMachine::valid_in_mode(msgs::CommandOpcode opcode) const noexcept {
  switch (opcode) {
    case msgs::CommandOpcode::kNoop:
      return true;
    case msgs::CommandOpcode::kArm:
      return mode_ == FlightMode::kIdle;
    case msgs::CommandOpcode::kDisarm:
    case msgs::CommandOpcode::kLaunch:
      return mode_ == FlightMode::kArmed;
    case msgs::CommandOpcode::kAbort:
      return mode_ == FlightMode::kAscent || mode_ == FlightMode::kHover ||
             mode_ == FlightMode::kDescent || mode_ == FlightMode::kDivert ||
             mode_ == FlightMode::kTerminalDescent;
    case msgs::CommandOpcode::kLandAt:
      return mode_ == FlightMode::kAscent || mode_ == FlightMode::kHover;
  }
  return false;  // Unreachable: decode rejects undefined opcodes.
}

NackReason FlightModeMachine::execute(const msgs::Command& cmd, double met_s,
                                      EventQueue& events) noexcept {
  if (!valid_in_mode(cmd.opcode)) {
    return NackReason::kInvalidInMode;
  }
  switch (cmd.opcode) {
    case msgs::CommandOpcode::kNoop:
      break;
    case msgs::CommandOpcode::kArm:
      transition(FlightMode::kArmed, met_s, events);
      break;
    case msgs::CommandOpcode::kDisarm:
      transition(FlightMode::kIdle, met_s, events);
      break;
    case msgs::CommandOpcode::kLaunch:
      target_altitude_m_ = static_cast<double>(cmd.target_altitude_m);
      hover_duration_s_ = static_cast<double>(cmd.hover_duration_s);
      transition(FlightMode::kAscent, met_s, events);
      break;
    case msgs::CommandOpcode::kAbort:
      transition(FlightMode::kAbort, met_s, events);
      break;
    case msgs::CommandOpcode::kLandAt:
      // The climb or hover and its timer end here (docs/icd.md section 9); the pad, nav and
      // reachability checks are the flight computer's, before this call.
      transition(FlightMode::kDivert, met_s, events);
      break;
  }
  return NackReason::kNone;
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
      if (c.nav_invalid) {
        transition(FlightMode::kAbort, c.met_s, events);
      } else if (c.propellant_low || c.nav_degraded || c.divert_abandon) {
        transition(FlightMode::kDescent, c.met_s, events);
      } else if (c.at_gate) {
        transition(FlightMode::kTerminalDescent, c.met_s, events);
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
