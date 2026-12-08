#include "hoverslam/event_queue.hpp"

#include <cstdint>
#include <limits>
#include <optional>

#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"

namespace hoverslam {

void EventQueue::push(msgs::TelemetryEvent event) noexcept {
  event.event_id = next_id_++;
  if (size_ == kCapacity) {
    // Drop the oldest entry; the ground sees the gap in event_id.
    head_ = (head_ + 1) % kCapacity;
    --size_;
    if (dropped_ < std::numeric_limits<std::uint16_t>::max()) {
      ++dropped_;
    }
  }
  element(buffer_, (head_ + size_) % kCapacity) = event;
  ++size_;
}

std::optional<msgs::TelemetryEvent> EventQueue::pop() noexcept {
  if (size_ == 0) {
    return std::nullopt;
  }
  const msgs::TelemetryEvent event = element(buffer_, head_);
  head_ = (head_ + 1) % kCapacity;
  --size_;
  return event;
}

void EventQueue::mode_change(msgs::FlightMode from, msgs::FlightMode to,
                             msgs::Severity severity) noexcept {
  msgs::TelemetryEvent e{};
  e.kind = msgs::EventKind::kModeChange;
  e.severity = severity;
  e.mode_from = from;
  e.mode_to = to;
  push(e);
}

void EventQueue::fault(msgs::FaultCode code, bool raised, msgs::Severity severity,
                       float value) noexcept {
  msgs::TelemetryEvent e{};
  e.kind = raised ? msgs::EventKind::kFaultRaised : msgs::EventKind::kFaultCleared;
  e.severity = raised ? severity : msgs::Severity::kInfo;
  e.fault = code;
  e.value = value;
  push(e);
}

void EventQueue::command_result(std::uint32_t cmd_seq, msgs::CommandOpcode opcode,
                                msgs::CommandSource source, msgs::NackReason reason,
                                float value) noexcept {
  msgs::TelemetryEvent e{};
  const bool ack = reason == msgs::NackReason::kNone;
  e.kind = ack ? msgs::EventKind::kCmdAck : msgs::EventKind::kCmdNack;
  e.severity = ack ? msgs::Severity::kInfo : msgs::Severity::kWarning;
  e.cmd_seq = cmd_seq;
  e.cmd_opcode = opcode;
  e.cmd_source = source;
  e.nack_reason = reason;
  e.value = value;
  push(e);
}

void EventQueue::info(msgs::InfoCode code, msgs::Severity severity, float value) noexcept {
  msgs::TelemetryEvent e{};
  e.kind = msgs::EventKind::kInfo;
  e.severity = severity;
  e.code = code;
  e.value = value;
  push(e);
}

}  // namespace hoverslam
