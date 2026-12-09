#pragma once

// Flight-mode state machine (docs/icd.md, section 9; transition logic in docs/fsw/README.md).
//
//   BOOT -> IDLE <-> ARMED -> ASCENT -> HOVER -> DESCENT -> LANDED -> IDLE
//                               \---------\--------\--> ABORT -> LANDED
//                               ASCENT, HOVER --LAND_AT--> DIVERT -> TERMINAL_DESCENT -> LANDED
//
// IDLE is the safe state ("SAFE"): engine off, disarmed. Commands are guarded by mode; the
// automatic transitions are guarded by conditions computed each cycle. Every transition emits
// exactly one MODE_CHANGE event.

#include <cstdint>

#include "hoverslam/event_queue.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/state_access.hpp"

namespace hoverslam {

/// Per-cycle conditions that drive the automatic transitions.
struct ModeConditions {
  double met_s = 0.0;               ///< Mission elapsed time of this cycle.
  double height_m = 0.0;            ///< Estimated height of the vehicle base above the pad.
  double vertical_speed_mps = 0.0;  ///< Estimated vertical speed (up positive).
  bool touchdown = false;           ///< Touchdown confirmed by the detector this cycle.
  bool abort_fault = false;         ///< A fault that requires an abort is active.
  bool propellant_low = false;      ///< Remaining propellant only covers the descent.
  bool nav_invalid = false;         ///< nav_status INVALID (DIVERT aborts).
  bool nav_degraded = false;        ///< nav_status DEGRADED (DIVERT gives up the target).
  bool divert_abandon = false;      ///< LAND_AT guidance gave up (DIVERT -> DESCENT).
  bool at_gate = false;             ///< LAND_AT guidance captured the terminal gate.
};

struct ModeTimings {
  double hover_capture_altitude_m = 0.3;
  double hover_capture_speed_mps = 0.3;
  double landed_settle_s = 5.0;
};

class FlightModeMachine {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  explicit FlightModeMachine(const ModeTimings& timings) noexcept : timings_(timings) {}

  /// BOOT -> IDLE once initialization is complete.
  void complete_boot(double met_s, EventQueue& events) noexcept;

  /// Whether `opcode` is valid in the current mode (docs/icd.md section 8.1).
  [[nodiscard]] bool valid_in_mode(msgs::CommandOpcode opcode) const noexcept;

  /// Applies a fresh, argument-valid command that passed the flight computer's checks.
  /// Returns kNone (accepted, effect applied) or kInvalidInMode.
  [[nodiscard]] msgs::NackReason execute(const msgs::Command& cmd, double met_s,
                                         EventQueue& events) noexcept;

  /// Automatic transitions; call once per cycle after estimation and fault detection.
  void update(const ModeConditions& c, EventQueue& events) noexcept;

  [[nodiscard]] msgs::FlightMode mode() const noexcept { return mode_; }
  /// MET at which the current mode was entered.
  [[nodiscard]] double mode_entry_met_s() const noexcept { return entry_met_s_; }
  /// LAUNCH arguments of the current flight (0 before the first LAUNCH).
  [[nodiscard]] double target_altitude_m() const noexcept { return target_altitude_m_; }
  [[nodiscard]] double hover_duration_s() const noexcept { return hover_duration_s_; }
  /// Increments on every transition, so consumers can detect a mode entry cheaply.
  [[nodiscard]] std::uint32_t transition_count() const noexcept { return transitions_; }

  /// True in modes where the vehicle may be off the ground with the engine running.
  [[nodiscard]] static bool is_airborne(msgs::FlightMode mode) noexcept;

 private:
  void transition(msgs::FlightMode to, double met_s, EventQueue& events) noexcept;

  ModeTimings timings_;
  msgs::FlightMode mode_ = msgs::FlightMode::kBoot;
  double entry_met_s_ = 0.0;
  double target_altitude_m_ = 0.0;
  double hover_duration_s_ = 0.0;
  std::uint32_t transitions_ = 0;
};

}  // namespace hoverslam
