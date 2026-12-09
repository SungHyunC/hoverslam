#pragma once

// Bounded downlink event queue (docs/icd.md, section 7): 32 entries, oldest dropped on
// overflow, at most 8 events sent per cycle. Fixed storage, no heap.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/state_access.hpp"

namespace hoverslam {

class EventQueue {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  static constexpr std::size_t kCapacity = 32;
  static constexpr std::size_t kMaxPerCycle = 8;

  /// Appends `event`, assigning the next event_id. Drops the oldest entry when full.
  void push(msgs::TelemetryEvent event) noexcept;

  /// Removes and returns the oldest event, if any.
  [[nodiscard]] std::optional<msgs::TelemetryEvent> pop() noexcept;

  [[nodiscard]] std::size_t size() const noexcept { return size_; }
  [[nodiscard]] bool empty() const noexcept { return size_ == 0; }
  [[nodiscard]] std::uint16_t dropped() const noexcept { return dropped_; }
  /// event_id the next pushed event will get.
  [[nodiscard]] std::uint32_t next_id() const noexcept { return next_id_; }

  // Constructors for the event kinds fsw emits.
  void mode_change(msgs::FlightMode from, msgs::FlightMode to, msgs::Severity severity) noexcept;
  void fault(msgs::FaultCode code, bool raised, msgs::Severity severity, float value) noexcept;
  void command_result(std::uint32_t cmd_seq, msgs::CommandOpcode opcode, msgs::CommandSource source,
                      msgs::NackReason reason, float value = 0.0F) noexcept;
  void info(msgs::InfoCode code, msgs::Severity severity, float value) noexcept;

 private:
  std::array<msgs::TelemetryEvent, kCapacity> buffer_{};
  std::size_t head_ = 0;  ///< Index of the oldest entry.
  std::size_t size_ = 0;
  std::uint32_t next_id_ = 0;
  std::uint16_t dropped_ = 0;
};

}  // namespace hoverslam
