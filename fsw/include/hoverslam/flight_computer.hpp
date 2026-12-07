#pragma once

// The GNC cycle, independent of any I/O: one call to step() per SensorFrame.
//
//   1. commands      sequence entries due at this MET, then queued uplink commands
//   2. estimation    StateEstimator::update
//   3. FDIR          FaultMonitor::update
//   4. modes         FlightModeMachine::update (touchdown, faults, timers)
//   5. guidance      references for the current mode
//   6. control       horizontal -> thrust direction -> attitude (gimbal); vertical (throttle)
//   7. bookkeeping   mass and expected-thrust models, telemetry snapshot
//
// No heap allocation and no exceptions after construction.

#include <cstdint>
#include <span>

#include "hoverslam/command_handler.hpp"
#include "hoverslam/command_sequence.hpp"
#include "hoverslam/config.hpp"
#include "hoverslam/controllers.hpp"
#include "hoverslam/estimator.hpp"
#include "hoverslam/event_queue.hpp"
#include "hoverslam/fault_monitor.hpp"
#include "hoverslam/flight_mode_machine.hpp"
#include "hoverslam/guidance.hpp"
#include "hoverslam/msgs/messages.hpp"

namespace hoverslam {

/// Execution-time statistics the executive feeds back for telemetry.
struct CycleTiming {
  std::uint32_t last_us = 0;
  std::uint32_t max_us = 0;
  std::uint32_t overruns = 0;
};

class FlightComputer {
 public:
  /// `estimator` is owned by the caller and must outlive the flight computer.
  /// `sequence` entries must outlive it too (they are read, never copied).
  FlightComputer(const VehicleConfig& vehicle, const FswConfig& config, StateEstimator& estimator,
                 std::span<const SequenceEntry> sequence) noexcept;

  /// Runs one GNC cycle on `frame` (header `meta`) and returns the actuator command.
  [[nodiscard]] msgs::ActuatorCommand step(const msgs::SensorFrame& frame,
                                           const msgs::PacketMeta& meta) noexcept;

  /// Queues an uplinked command for the next cycle (QUEUE_FULL nack on overflow).
  void enqueue_uplink(const msgs::Command& cmd) noexcept;

  /// Executive-detected faults (LOOP_OVERRUN is passed through step via timing).
  void set_fault(msgs::FaultCode code, bool active, float value) noexcept;
  void set_timing(const CycleTiming& timing) noexcept { timing_ = timing; }
  void info_event(msgs::InfoCode code, msgs::Severity severity, float value) noexcept {
    events_.info(code, severity, value);
  }

  /// Snapshot for TelemetryState, as of the end of the last cycle.
  [[nodiscard]] msgs::TelemetryState telemetry() const noexcept;
  /// Engine-off command used when the executive must safe the vehicle (lockstep lost).
  [[nodiscard]] msgs::ActuatorCommand safe_command() const noexcept;

  [[nodiscard]] EventQueue& events() noexcept { return events_; }
  [[nodiscard]] const EventQueue& events() const noexcept { return events_; }
  [[nodiscard]] msgs::FlightMode mode() const noexcept { return modes_.mode(); }
  [[nodiscard]] const NavState& nav() const noexcept { return estimator_->state(); }
  [[nodiscard]] double height_m() const noexcept;
  [[nodiscard]] double mass_kg() const noexcept { return mass_kg_; }
  [[nodiscard]] std::uint32_t cycles() const noexcept { return cycles_; }
  [[nodiscard]] const GuidanceOutput& guidance_output() const noexcept { return guidance_out_; }
  [[nodiscard]] const FaultMonitor& faults() const noexcept { return faults_; }
  [[nodiscard]] const FlightModeMachine& modes() const noexcept { return modes_; }

 private:
  void process_commands(std::uint64_t met_us, double met_s) noexcept;
  /// Speed, tilt and tip-over checks of the touchdown; returns false for an out-of-limits
  /// impact (the vehicle is then not reported LANDED).
  [[nodiscard]] bool touchdown_in_limits(double tilt_rad) const noexcept;
  void track_impact(const msgs::SensorFrame& frame, bool new_fix, bool descending,
                    double height) noexcept;
  void control(double dt) noexcept;
  void update_engine_model(double dt) noexcept;

  VehicleConfig vehicle_;
  FswConfig config_;
  StateEstimator* estimator_;
  SequenceCursor sequence_;
  EventQueue events_;
  CommandHandler commands_;
  FlightModeMachine modes_;
  FaultMonitor faults_;
  Guidance guidance_;
  TouchdownDetector touchdown_;
  HorizontalController horizontal_;
  VerticalController vertical_;
  AttitudeController attitude_;

  GuidanceOutput guidance_out_;
  msgs::ActuatorCommand output_{};
  CycleTiming timing_;
  std::uint32_t cycles_ = 0;
  std::uint32_t last_fix_count_ = 0;
  std::uint32_t seen_transitions_ = 0;
  double met_s_ = 0.0;
  double mass_kg_;
  double expected_throttle_ = 0.0;  ///< First-order model of the commanded throttle.
  double engine_on_time_s_ = 0.0;
  double thrust_est_n_ = 0.0;
  bool imu_degraded_ = false;          ///< IMU_INVALID: gimbal centred, vertical channel only.
  bool crashed_ = false;               ///< Out-of-limits impact: engine off, never LANDED.
  double approach_vz_max_ = 0.0;       ///< Peak estimated sink rate in the touchdown zone.
  double approach_lateral_max_ = 0.0;  ///< Peak estimated horizontal speed there.
  int tipped_fixes_ = 0;  ///< Consecutive GNSS fixes with the antenna far below upright.
};

}  // namespace hoverslam
