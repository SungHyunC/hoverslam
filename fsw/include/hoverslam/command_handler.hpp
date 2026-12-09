#pragma once

// Command intake (docs/icd.md, section 8): a bounded FIFO shared by uplink and sequence-file
// commands, per-source sequence-number tracking with duplicate re-acks and stale rejection,
// argument validation, and exactly one CMD_ACK / CMD_NACK event per command.

#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "hoverslam/event_queue.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/state_access.hpp"

namespace hoverslam {

/// Argument check shared by uplink commands and the sequence-file loader.
/// LAUNCH: target_altitude_m in [1, 50], hover_duration_s in [0, 60]. Any argument an opcode
/// does not use must be exactly zero.
[[nodiscard]] msgs::NackReason validate_arguments(const msgs::Command& cmd) noexcept;

inline constexpr float kMinTargetAltitudeM = 1.0F;
inline constexpr float kMaxTargetAltitudeM = 50.0F;
inline constexpr float kMinHoverDurationS = 0.0F;
inline constexpr float kMaxHoverDurationS = 60.0F;

/// Result of executing a command: the nack reason (kNone: accepted) and the event value
/// (docs/icd.md section 7.1; for example the active-fault mask of FAULT_ACTIVE).
struct CommandOutcome {
  msgs::NackReason reason = msgs::NackReason::kNone;
  float value = 0.0F;
};

class CommandHandler {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  static constexpr std::size_t kQueueCapacity = 8;

  /// Queues a command for the next cycle. On overflow emits a QUEUE_FULL nack and returns
  /// false; the command is not recorded as processed, so a retry can succeed.
  bool enqueue(const msgs::Command& cmd, msgs::CommandSource source, EventQueue& events) noexcept;

  /// Processes every queued command in arrival order. `execute(cmd)` applies a fresh,
  /// argument-valid command and returns kNone (accepted) or the nack reason, either as a
  /// msgs::NackReason or as a CommandOutcome carrying an event value too.
  template <typename Execute>
  void process(const Execute& execute, EventQueue& events) noexcept {
    while (count_ > 0) {
      const Pending item = pop();
      SourceState& state = state_for(item.source);
      const msgs::Command& cmd = item.cmd;
      if (state.any && cmd.cmd_seq == state.last_seq) {
        // Retransmission: re-emit the original outcome without executing again.
        events.command_result(cmd.cmd_seq, state.last_opcode, item.source, state.last_reason,
                              state.last_value);
        continue;
      }
      if (state.any && cmd.cmd_seq < state.last_seq) {
        events.command_result(cmd.cmd_seq, cmd.opcode, item.source,
                              msgs::NackReason::kStaleSequence);
        continue;
      }
      CommandOutcome outcome{.reason = validate_arguments(cmd), .value = 0.0F};
      if (outcome.reason == msgs::NackReason::kNone) {
        if constexpr (std::is_same_v<decltype(execute(cmd)), CommandOutcome>) {
          outcome = execute(cmd);
        } else {
          outcome.reason = execute(cmd);
        }
      }
      state.any = true;
      state.last_seq = cmd.cmd_seq;
      state.last_opcode = cmd.opcode;
      state.last_reason = outcome.reason;
      state.last_value = outcome.value;
      events.command_result(cmd.cmd_seq, cmd.opcode, item.source, outcome.reason, outcome.value);
    }
  }

  /// Highest processed uplink cmd_seq (TelemetryState.last_cmd_seq), 0 before the first.
  [[nodiscard]] std::uint32_t last_uplink_seq() const noexcept { return uplink_.last_seq; }
  [[nodiscard]] std::size_t queued() const noexcept { return count_; }

 private:
  struct Pending {
    msgs::Command cmd;
    msgs::CommandSource source = msgs::CommandSource::kUplink;
  };
  struct SourceState {
    bool any = false;
    std::uint32_t last_seq = 0;
    msgs::CommandOpcode last_opcode = msgs::CommandOpcode::kNoop;
    msgs::NackReason last_reason = msgs::NackReason::kNone;
    float last_value = 0.0F;
  };

  [[nodiscard]] Pending pop() noexcept;
  [[nodiscard]] SourceState& state_for(msgs::CommandSource source) noexcept {
    return source == msgs::CommandSource::kSequence ? sequence_ : uplink_;
  }

  std::array<Pending, kQueueCapacity> queue_{};
  std::size_t head_ = 0;
  std::size_t count_ = 0;
  SourceState uplink_;
  SourceState sequence_;
};

}  // namespace hoverslam
