#pragma once

// The GNC cycle, independent of any I/O: one call to step() per SensorFrame.
//
//   1. commands      sequence entries due at this MET, then queued uplink commands
//   2. estimation    NavEstimator::update (navigation filter, stage-1 backup), source selection
//   3. FDIR          FaultMonitor::update
//   4. modes         FlightModeMachine::update (touchdown, faults, timers)
//   5. guidance      references for the current mode; in DIVERT and TERMINAL_DESCENT the
//                    LAND_AT guidance (plan, tracker) gives the thrust direction and throttle
//   6. control       horizontal -> thrust direction -> attitude (gimbal); vertical (throttle)
//   7. bookkeeping   mass and expected-thrust models, telemetry snapshot
//
// No heap allocation and no exceptions after construction.

#include <cstdint>
#include <optional>
#include <span>

#include "hoverslam/abort_height.hpp"
#include "hoverslam/command_handler.hpp"
#include "hoverslam/command_sequence.hpp"
#include "hoverslam/config.hpp"
#include "hoverslam/controllers.hpp"
#include "hoverslam/estimator.hpp"
#include "hoverslam/event_queue.hpp"
#include "hoverslam/fault_monitor.hpp"
#include "hoverslam/flight_mode_machine.hpp"
#include "hoverslam/guidance.hpp"
#include "hoverslam/guidance/land_at.hpp"
#include "hoverslam/legs.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/nav/nav_filter.hpp"
#include "hoverslam/nav_estimator.hpp"
#include "hoverslam/sensor_units.hpp"
#include "hoverslam/state_access.hpp"

namespace hoverslam {

/// Execution-time statistics the executive feeds back for telemetry.
struct CycleTiming {
  std::uint32_t last_us = 0;
  std::uint32_t max_us = 0;
  std::uint32_t overruns = 0;
};

/// LAND_AT guidance settings from the vehicle and [divert] / [guidance] of fsw.toml: plan
/// limits (thrust band, tilt, glide slope, ceiling, final-mass floor), search and re-plan
/// settings, tracker, gate and terminal descent.
[[nodiscard]] guidance::LandAtConfig land_at_config(const VehicleConfig& vehicle,
                                                    const FswConfig& config) noexcept;

/// SENSORS_NOT_READY values (docs/icd.md section 7.1): the first failed readiness check.
inline constexpr int kNotReadyRedundancy = 1;   ///< A sensor kind is not TRIPLEX.
inline constexpr int kNotReadyCalibration = 2;  ///< The GNSS calibration is not complete.
inline constexpr int kNotReadyLegs = 3;  ///< A leg sensor does not read closed, or is disqualified.

class FlightComputer {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  /// `nav` configures the navigation filter (nav::make_params). `sequence` entries must
  /// outlive the flight computer (they are read, never copied). `site` is copied (its pads
  /// are the targets of LAND_AT and the launch positions LAUNCH accepts).
  FlightComputer(const VehicleConfig& vehicle, const FswConfig& config, const nav::Params& nav,
                 std::span<const SequenceEntry> sequence, SiteConfig site);

  /// Runs one GNC cycle on `packet` (header `meta`) and returns the actuator command.
  [[nodiscard]] msgs::ActuatorCommand step(const msgs::SensorFrame& packet,
                                           const msgs::PacketMeta& meta) noexcept;

  /// Queues an uplinked command for the next cycle (QUEUE_FULL nack on overflow).
  void enqueue_uplink(const msgs::Command& cmd) noexcept;
  /// A Command whose only fault is an undefined opcode (docs/icd.md section 8.2): nacked
  /// UNKNOWN_OPCODE on arrival, echoing the raw opcode; nothing runs and `cmd_seq` is not
  /// recorded as processed.
  void nack_unknown_opcode(std::uint32_t cmd_seq, std::uint8_t raw_opcode) noexcept;

  /// Executive-detected faults (LOOP_OVERRUN is passed through step via timing).
  void set_fault(msgs::FaultCode code, bool active, float value) noexcept;
  void set_timing(const CycleTiming& timing) noexcept { timing_ = timing; }
  void info_event(msgs::InfoCode code, msgs::Severity severity, float value) noexcept {
    events_.info(code, severity, value);
  }

  /// Snapshot for TelemetryState, as of the end of the last cycle.
  [[nodiscard]] msgs::TelemetryState telemetry() const noexcept;
  /// Snapshot for SensorHealth (docs/icd.md section 7), as of the end of the last cycle: the
  /// management record of the last frame field for field (with management off every health
  /// field reads NOT_MANAGED or 0), the leg switches, the filter's b_p and b_h and the gimbal
  /// trim.
  [[nodiscard]] msgs::SensorHealth sensor_health() const noexcept;
  /// The plan being flown, for GuidancePlan (docs/icd.md section 7); false without one.
  [[nodiscard]] bool guidance_plan(msgs::GuidancePlan& out) const noexcept;

  /// Navigation status (docs/icd.md section 7): the navigation filter's, INVALID while its
  /// estimate is not finite (NavEstimator::status()), unless a test has injected one.
  [[nodiscard]] msgs::NavStatus nav_status() const noexcept;
  /// Test hook: overrides nav_status() (nullopt restores the filter's). The command checks,
  /// the DIVERT and TERMINAL_DESCENT rules and telemetry use the override; FDIR (NAV_INVALID)
  /// and the choice of estimate use the estimator's (NavEstimator::status()).
  void inject_nav_status(std::optional<msgs::NavStatus> status) noexcept {
    nav_status_override_ = status;
  }
  /// Test hook: adds `error` to the estimate guidance, control and the touchdown assessment
  /// use (NavEstimator::inject_error); a zero error removes it.
  void inject_estimate_error(const EstimateError& error) noexcept {
    estimator_.inject_error(error);
  }
  /// Engine-off command used when the executive must safe the vehicle (lockstep lost).
  [[nodiscard]] msgs::ActuatorCommand safe_command() const noexcept;

  [[nodiscard]] EventQueue& events() noexcept { return events_; }
  [[nodiscard]] const EventQueue& events() const noexcept { return events_; }
  [[nodiscard]] msgs::FlightMode mode() const noexcept { return modes_.mode(); }
  /// The estimate guidance and control fly on (the filter's, or the backup's in the IMU-loss
  /// descent).
  [[nodiscard]] const NavState& nav() const noexcept { return estimator_.state(); }
  [[nodiscard]] const NavEstimator& estimator() const noexcept { return estimator_; }
  [[nodiscard]] double height_m() const noexcept;
  /// The height guidance and the vertical controller fly: height_m(), lowered by the
  /// lower-height rule in DESCENT and ABORT (AbortHeightRule, docs/fdir.md section 4.3).
  /// The lower-height rule of DESCENT and ABORT (docs/fdir.md section 4.4).
  [[nodiscard]] const AbortHeightRule& height_rule() const noexcept { return height_rule_; }
  [[nodiscard]] double flown_height_m() const noexcept {
    return height_m() + height_rule_.offset();
  }
  [[nodiscard]] double mass_kg() const noexcept { return mass_kg_; }
  /// Planner work units done in the last cycle (0 outside DIVERT, and with the planner
  /// thread, which does the work outside the cycle).
  [[nodiscard]] int planner_units() const noexcept { return land_cmd_.units; }
  /// Wall time the last cycle blocked for its divert plan at a handoff, ns (as-fast-as-
  /// possible pacing only; the executive leaves it out of the cycle's execution time).
  [[nodiscard]] std::int64_t plan_wait_ns() const noexcept { return land_cmd_.plan_wait_ns; }

  /// Starts the divert planner's thread (init only; docs/fsw/guidance.md, "Planner thread
  /// and handoff"), with the [divert] stack and niceness. False if it cannot be created.
  bool start_planner_thread() noexcept;
  void stop_planner_thread() noexcept { land_at_.stop_planner_thread(); }
  /// True (the default): a plan handoff waits for its plan (as-fast-as-possible pacing).
  /// False: a plan not ready at its handoff cycle is a planner overrun (real-time pacing).
  void set_wait_for_plans(bool wait) noexcept { land_at_.set_wait_for_plans(wait); }
  /// Real-time triplex: the voter's PLAN_TAKE / PLAN_LATE for a handoff in the next step
  /// (docs/fdir.md section 5.3).
  void set_handoff_decision(guidance::DivertGuidance::HandoffDecision d) noexcept {
    land_at_.set_handoff_decision(d);
  }
  /// Triplex: the voter isolated the channels in `mask` (CHANNEL_ISOLATED, a warning that
  /// never blocks a command; docs/fdir.md section 5.5).
  void channel_isolated(std::uint8_t mask) noexcept;
  /// Tests only: PlanWorker::hold_for_test (a planner overrun on demand).
  void hold_planner_for_test(bool held) noexcept { land_at_.hold_planner_for_test(held); }
  [[nodiscard]] std::uint32_t cycles() const noexcept { return cycles_; }
  [[nodiscard]] const GuidanceOutput& guidance_output() const noexcept { return guidance_out_; }
  [[nodiscard]] const FswConfig& config() const noexcept { return config_; }
  /// Thrust from the measured chamber pressure [N].
  [[nodiscard]] double thrust_est_n() const noexcept { return thrust_est_n_; }
  /// The arrest (AbortArrest): active, and limited to the stage-1 demands.
  [[nodiscard]] bool arresting() const noexcept { return arrest_.active(); }
  [[nodiscard]] bool arrest_limited() const noexcept { return arrest_.limited(); }
  [[nodiscard]] const FaultMonitor& faults() const noexcept { return faults_; }
  [[nodiscard]] const AttitudeController& attitude() const noexcept { return attitude_; }
  [[nodiscard]] const FlightModeMachine& modes() const noexcept { return modes_; }
  [[nodiscard]] const guidance::LandAtGuidance& land_at() const noexcept { return land_at_; }
  [[nodiscard]] const guidance::LandAtCommand& land_at_command() const noexcept {
    return land_cmd_;
  }
  [[nodiscard]] std::uint8_t target_pad_id() const noexcept { return target_pad_id_; }

 private:
  void process_commands(std::uint64_t met_us, double met_s) noexcept;
  /// The flight computer's checks of LAUNCH and LAND_AT (docs/icd.md section 7.1, order),
  /// then the mode machine; starts the divert of an accepted LAND_AT.
  [[nodiscard]] CommandOutcome execute_command(const msgs::Command& cmd, double met_s) noexcept;
  /// Horizontal distance from the position estimate to the nearest pad centre, and whether
  /// it is within that pad's landing zone plus the launch margin.
  /// Propellant PROPELLANT_LOW requires in `mode` (reserve included), kg.
  /// The lower-height rule's offset the propellant above the reserve pays for (docs/fdir.md
  /// section 4.3), from the flown height in DESCENT or ABORT.
  [[nodiscard]] double payable_offset_m(msgs::FlightMode mode, double flown_m,
                                        double vz_mps) const noexcept;
  [[nodiscard]] double propellant_needed_kg(msgs::FlightMode mode, double met_s, double height_m,
                                            double vz_mps) const noexcept;
  [[nodiscard]] bool on_a_pad(double& distance_m) const noexcept;
  /// SENSORS_NOT_READY's value for LAUNCH (docs/fdir.md section 3.7, docs/icd.md section 7.1):
  /// the first failed check, 0 when ready. Only with management on.
  [[nodiscard]] int sensors_not_ready() const noexcept;
  /// What a sequence entry with wait_nav_nominal waits for besides NOMINAL (docs/icd.md
  /// section 8.3): with management on, the GNSS calibration complete, or no longer possible
  /// (the receivers not TRIPLEX). Always true with management off.
  [[nodiscard]] bool sensors_settled() const noexcept;
  /// Measurement management's report of the last frame for FDIR.
  [[nodiscard]] ManagementInputs management_inputs() const noexcept;
  /// The management events of the last frame as INFO events (docs/icd.md section 7.1).
  void report_management_events() noexcept;
  /// Touchdown criteria out of limits (ImpactCause bits): peak sink rate in the zone,
  /// horizontal speed at contact, tilt (while the IMU is valid) and tip-over. 0 for a
  /// touchdown in limits.
  [[nodiscard]] unsigned impact_causes(double tilt_rad) const noexcept;
  /// HARD_IMPACT, then one IMPACT_* event per criterion out of limits (docs/icd.md 7.1).
  void report_hard_impact(unsigned causes, double tilt_rad) noexcept;
  /// Feeds the ImpactMonitor from the selected estimate (`height` and the attitude: this
  /// cycle's, after the source selection) and counts the GNSS tip-over fixes: while the legs
  /// are in use, only after a leg contact (or once the legs have disagreed with the estimate).
  void track_impact(const SensorSample& frame, bool new_fix, bool descending, double height,
                    bool source_changed) noexcept;
  /// LEG_CONTACT, the leg-contact latch of the descent and the legs-and-IMU tip-over count.
  /// The leg sensor FDIR (docs/fdir.md section 3.8, FDIR-12): OPEN_ON_PAD before LAUNCH,
  /// STUCK_CLOSED airborne; disqualifies, raises LEG_SENSOR_FAULT and sends SENSOR_ISOLATED.
  void judge_leg_sensors(msgs::FlightMode mode, double met_s, double height) noexcept;
  void track_legs(bool descending, double height, double tilt, bool foot_down) noexcept;
  void control(double dt) noexcept;
  void update_engine_model(double dt) noexcept;
  /// Whether guidance and control must fly the backup estimator even if the filter is usable:
  /// the IMU lost in flight, an ABORT that has flown the backup (it stays on it until
  /// touchdown), or a descent on the backup that has reached the touchdown zone (docs/icd.md
  /// section 9.1).
  [[nodiscard]] bool backup_required() const noexcept;
  /// INFO NAV_RESET when the filter reset this cycle: the first reset of an INVALID episode,
  /// then at most one event per second (docs/icd.md section 7.1).
  void report_nav_resets(double met_s) noexcept;

  VehicleConfig vehicle_;
  FswConfig config_;
  NavEstimator estimator_;
  SequenceCursor sequence_;
  EventQueue events_;
  CommandHandler commands_;
  FlightModeMachine modes_;
  FaultMonitor faults_;
  Guidance guidance_;
  TouchdownDetector touchdown_;
  GroundStallDetector stall_;  ///< Touchdown on a stalled descent (height estimate biased high).
  AbortArrest arrest_;         ///< Arrest before DESCENT and ABORT descend from a moving state.
  AbortHeightRule height_rule_;  ///< The lower-height rule of DESCENT and ABORT.
  ImpactMonitor impact_;
  LegSensors legs_;
  TouchdownJudge judge_;
  HorizontalController horizontal_;
  VerticalController vertical_;
  AttitudeController attitude_;
  SiteConfig site_;
  guidance::LandAtGuidance land_at_;
  guidance::LandAtCommand land_cmd_;
  std::optional<msgs::NavStatus> nav_status_override_;
  std::uint8_t target_pad_id_ = 0;  ///< Of the last accepted LAND_AT, until the next LAUNCH.

  GuidanceOutput guidance_out_;
  msgs::ActuatorCommand output_{};
  CycleTiming timing_;
  std::uint32_t cycles_ = 0;
  std::uint32_t last_fix_count_ = 0;
  std::array<bool, VehicleConfig::kMaxLegs> leg_contact_{};  ///< Raw leg switches of the last frame.
  std::uint32_t seen_transitions_ = 0;
  double met_s_ = 0.0;
  double mass_kg_;
  double expected_throttle_ = 0.0;  ///< First-order model of the commanded throttle.
  double engine_on_time_s_ = 0.0;
  double thrust_est_n_ = 0.0;
  bool imu_degraded_ = false;          ///< IMU_INVALID in flight: fly without the IMU.
  bool fallback_latched_ = false;      ///< This ABORT has flown the backup: stay on it.
  std::uint32_t nav_resets_ = 0;       ///< The filter's nav_resets count seen so far.
  bool reset_reported_ = false;        ///< NAV_RESET sent in the current INVALID episode.
  double reset_event_met_s_ = 0.0;     ///< MET of the last NAV_RESET event.
  bool crashed_ = false;               ///< Out-of-limits impact: engine off, never LANDED.
  int tipped_fixes_ = 0;  ///< Consecutive GNSS fixes with the antenna far below upright.
  bool leg_contact_seen_ = false;      ///< A leg has closed (debounced) in this descent.
  bool leg_contact_reported_ = false;  ///< LEG_CONTACT sent this flight.
  double liftoff_met_s_ = 0.0;  ///< MET of the last ASCENT entry (STUCK_CLOSED waits after it).
  int tilted_on_legs_ = 0;  ///< Consecutive cycles leaning past the limit after a leg contact.
};

}  // namespace hoverslam
