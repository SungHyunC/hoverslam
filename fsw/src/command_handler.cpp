#include "hoverslam/command_handler.hpp"

#include <cmath>

#include "hoverslam/event_queue.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"

namespace hoverslam {

msgs::NackReason validate_arguments(const msgs::Command& cmd) noexcept {
  const float alt = cmd.target_altitude_m;
  const float dur = cmd.hover_duration_s;
  // pad_id names a site pad for LAND_AT only (docs/icd.md section 8.1). Whether the pad
  // exists is checked by the mode machine (UNKNOWN_PAD), not here.
  if (cmd.opcode == msgs::CommandOpcode::kLandAt) {
    return cmd.pad_id != 0 && alt == 0.0F && dur == 0.0F ? msgs::NackReason::kNone
                                                          : msgs::NackReason::kBadArgument;
  }
  if (cmd.pad_id != 0) {
    return msgs::NackReason::kBadArgument;
  }
  if (cmd.opcode == msgs::CommandOpcode::kLaunch) {
    const bool alt_ok =
        std::isfinite(alt) && alt >= kMinTargetAltitudeM && alt <= kMaxTargetAltitudeM;
    const bool dur_ok =
        std::isfinite(dur) && dur >= kMinHoverDurationS && dur <= kMaxHoverDurationS;
    return alt_ok && dur_ok ? msgs::NackReason::kNone : msgs::NackReason::kBadArgument;
  }
  // Unused arguments must be exactly zero (NaN compares unequal and is rejected too).
  return alt == 0.0F && dur == 0.0F ? msgs::NackReason::kNone : msgs::NackReason::kBadArgument;
}

bool CommandHandler::enqueue(const msgs::Command& cmd, msgs::CommandSource source,
                             EventQueue& events) noexcept {
  if (count_ == kQueueCapacity) {
    events.command_result(cmd.cmd_seq, cmd.opcode, source, msgs::NackReason::kQueueFull);
    return false;
  }
  element(queue_, (head_ + count_) % kQueueCapacity) = Pending{.cmd = cmd, .source = source};
  ++count_;
  return true;
}

CommandHandler::Pending CommandHandler::pop() noexcept {
  const Pending item = element(queue_, head_);
  head_ = (head_ + 1) % kQueueCapacity;
  --count_;
  return item;
}

}  // namespace hoverslam
