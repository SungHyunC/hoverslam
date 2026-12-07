#pragma once

// Bounded downlink event queue (docs/icd.md, section 7): 32 entries, oldest dropped on
// overflow, at most 8 events sent per cycle. Fixed storage, no heap.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "hoverslam/msgs/messages.hpp"

namespace hoverslam {

/// Codes carried by EventKind::INFO events (TelemetryEvent.code). Documented in docs/fsw.
enum class InfoCode : std::uint8_t {
  kBootComplete = 1,       ///< Initialization finished (value: sequence entries loaded).
  kLockstepGap = 2,        ///< SensorFrame ticks skipped (value: ticks missing).
  kTouchdown = 3,          ///< Touchdown confirmed (value: vertical speed estimate, m/s).
  kEngineCutoff = 4,       ///< Engine commanded off in flight (value: base height, m).
  kStaleSensorFrame = 5,   ///< SensorFrame older than the last one dropped (value: tick).
  kHoverStart = 6,         ///< Hover timer started (value: hover duration, s).
  kPropellantDescent = 7,  ///< Descent started early on propellant (value: remaining kg).
  kHardImpact = 8,   ///< Out-of-limits touchdown: engine off, not LANDED (value: sink rate, m/s).
  kImuDegraded = 9,  ///< IMU lost in flight: gimbal centred, vertical-only descent (value: h).
};

class EventQueue {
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
                      msgs::NackReason reason) noexcept;
  void info(InfoCode code, msgs::Severity severity, float value) noexcept;

 private:
  std::array<msgs::TelemetryEvent, kCapacity> buffer_{};
  std::size_t head_ = 0;  ///< Index of the oldest entry.
  std::size_t size_ = 0;
  std::uint32_t next_id_ = 0;
  std::uint16_t dropped_ = 0;
};

}  // namespace hoverslam
