#include "hoverslam/flight_computer.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <utility>

#include "hoverslam/command_sequence.hpp"
#include "hoverslam/config.hpp"
#include "hoverslam/estimator.hpp"
#include "hoverslam/event_queue.hpp"
#include "hoverslam/flight_mode_machine.hpp"
#include "hoverslam/guidance/land_at.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/nav/nav_filter.hpp"
#include "hoverslam/nav_estimator.hpp"

namespace hoverslam {
namespace {

using msgs::FlightMode;
using msgs::NackReason;

/// Nominal cycle period, used for the first cycle and to bound dt on gaps.
constexpr double kNominalDtS = 0.01;
constexpr double kMaxDtS = 0.1;
/// Time added to the height-based descent-time estimate for the flare and touchdown.
constexpr double kDescentMarginS = 6.0;
/// The terminal descent from the gate takes the profile's own time (descent_profile_time_s:
/// 7.8 s from 8 m) plus this margin. The plan's final-mass floor pays for it (S3): with the
/// 7.8 s profile that is 10 s of hover flow, as the stage-1 rule from the gate.
constexpr double kTerminalMarginS = 2.2;
/// DIVERT and TERMINAL_DESCENT check this much of kTerminalMarginS: the rest (1.2 s of hover
/// flow, about 4 kg) is what the flight may burn above the plan before PROPELLANT_LOW is
/// raised. In TERMINAL_DESCENT the requirement then falls with the profile's time to go, so a
/// plan that ends at the floor reaches touchdown with the reserve and without the fault.
constexpr double kLandAtCheckMarginS = 1.0;
/// DIVERT while the first plan is computed (hover held): the stage-1 rule from the current
/// height with this margin.
constexpr double kDivertHoldMarginS = 4.0;
/// Number of engine time constants after ignition before the pressure check applies.
constexpr double kSettleTimeConstants = 5.0;
/// Below this measured throttle the engine is not burning (the minimum running throttle is
/// 0.4; chamber-pressure noise is 0.0025 of full scale).
constexpr double kMinBurnThrottle = 0.1;
/// ImpactCause bits: the touchdown criteria of HARD_IMPACT (docs/icd.md section 7.1).
constexpr unsigned kCauseSink = 1U;
constexpr unsigned kCauseHorizontal = 2U;
constexpr unsigned kCauseTilt = 4U;
constexpr unsigned kCauseTipOver = 8U;
/// Tip-over: the GNSS antenna this far below its upright height on the pad, for
/// kTipOverFixes consecutive fixes (4 sigma of the averaged vertical GNSS noise), means the
/// vehicle is lying over by more than about 60 degrees, provided the other sensors agree
/// (track_impact): no altimeter return, and the IMU tilt beyond the touchdown limit (or the
/// IMU lost).
constexpr double kTipOverMarginM = 2.5;
constexpr int kTipOverFixes = 3;
/// Leaning on the legs: after a leg contact, the IMU attitude past max_touchdown_tilt_rad for
/// this many consecutive cycles (0.3 s) without a touchdown is an impact out of limits (tilt).
constexpr int kTiltedOnLegsCycles = 30;
/// NAV_RESET: the first reset of an INVALID episode, then at most one event per this period.
/// A receiver that stays offset is reset at every fix (10 Hz); nav_resets counts them all.
constexpr double kNavResetEventPeriodS = 1.0;

// The [divert] handoff check (config.cpp) uses the planner's work bounds.
static_assert(guidance::PdgSearchSettings{}.max_units() == kFirstPlanMaxUnits,
              "kFirstPlanMaxUnits must be the first plan's work bound");
static_assert(guidance::DivertConfig{}.replan_evaluations *
                      (1 + guidance::PdgSearchSettings{}.max_iterations_per_solve) ==
                  kReplanMaxUnits,
              "kReplanMaxUnits must be a re-plan's work bound");

ModeTimings mode_timings(const FswConfig& c) noexcept {
  ModeTimings t;
  t.hover_capture_altitude_m = c.guidance.hover_capture_altitude_m;
  t.hover_capture_speed_mps = c.guidance.hover_capture_speed_mps;
  t.landed_settle_s = c.touchdown.landed_settle_s;
  return t;
}

bool is_land_at_mode(FlightMode mode) noexcept {
  return mode == FlightMode::kDivert || mode == FlightMode::kTerminalDescent;
}

}  // namespace

/// LAND_AT guidance settings from the vehicle and [divert] / [guidance] of fsw.toml.
guidance::LandAtConfig land_at_config(const VehicleConfig& v, const FswConfig& c) noexcept {
  guidance::LandAtConfig l;
  guidance::PdgLimits& lim = l.divert.limits;
  lim.g0_mps2 = v.g0_mps2;
  lim.isp_s = v.isp_s;
  lim.thrust_min_n = c.divert.plan_throttle_min * v.max_thrust_n;
  lim.thrust_max_n = c.divert.plan_throttle_max * v.max_thrust_n;
  // The plan stays below the highest point LAUNCH may reach.
  lim.max_position_z_m = static_cast<double>(kMaxTargetAltitudeM) + v.com_height_above_base_m;
  lim.max_tilt_rad = c.divert.plan_max_tilt_rad;
  lim.glide_slope_rad = c.divert.glide_slope_rad;
  lim.max_lateral_jerk_mps3 = c.divert.max_lateral_jerk_mps3;
  l.divert.first_plan_handoff_cycles = c.divert.first_plan_handoff_cycles;
  l.divert.replan_handoff_cycles = c.divert.replan_handoff_cycles;
  l.divert.cycle_s = kNominalDtS;
  l.divert.replan_period_s = c.divert.replan_period_s;
  l.divert.thrust_lead_s = c.divert.thrust_lead_s;
  l.tracker.max_tilt_rad = c.divert.tracker_max_tilt_rad;
  l.com_height_m = v.com_height_above_base_m;
  l.gate_height_m = c.divert.gate_height_m;
  l.gate_radius_m = c.divert.gate_radius_m;
  l.gate_speed_mps = c.divert.gate_speed_mps;
  l.gate_timeout_s = c.divert.gate_timeout_s;
  l.descent_speed_mps = c.guidance.descent_speed_mps;
  l.descent_gain_per_s = c.guidance.descent_gain_per_s;
  l.touchdown_speed_mps = c.guidance.touchdown_speed_mps;
  l.descent_accel_mps2 = c.guidance.descent_accel_mps2;
  // The plan ends at the gate, so its final mass must still pay for the terminal descent:
  // reserve + hover flow x (the profile's time from the gate + margin), with the hover flow
  // m / Isp at the final mass m.
  const double terminal_s =
      guidance::descent_profile_time_s(l, c.divert.gate_height_m, 0.0) + kTerminalMarginS;
  lim.min_final_mass_kg =
      (v.dry_mass_kg + v.propellant_reserve_kg) / (1.0 - (terminal_s / v.isp_s));
  return l;
}

bool FlightComputer::start_planner_thread() noexcept {
  constexpr std::size_t kKiB = 1024;
  return land_at_.start_planner_thread(
      static_cast<std::size_t>(config_.divert.planner_stack_kib) * kKiB,
      config_.divert.planner_nice);
}

FlightComputer::FlightComputer(const VehicleConfig& vehicle, const FswConfig& config,
                               const nav::Params& nav, std::span<const SequenceEntry> sequence,
                               SiteConfig site)
    : vehicle_(vehicle),
      config_(config),
      estimator_(vehicle, config.estimator, nav),
      sequence_(sequence),
      modes_(mode_timings(config)),
      faults_(config.faults,
              vehicle.ignition_delay_s + (kSettleTimeConstants * vehicle.throttle_time_constant_s)),
      guidance_(config.guidance, config.abort),
      touchdown_(config.touchdown),
      stall_(config.touchdown),
      arrest_(config.abort),
      height_rule_(config.abort),
      impact_(config.touchdown, vehicle),
      legs_(config.legs, vehicle.leg_count),
      judge_(config.touchdown, config.legs),
      horizontal_(config.horizontal),
      vertical_(config.vertical, vehicle.g0_mps2, vehicle.max_thrust_n, vehicle.throttle_min,
                vehicle.throttle_max),
      attitude_(config.attitude, vehicle),
      site_(std::move(site)),
      land_at_(land_at_config(vehicle, config), vehicle.max_thrust_n, vehicle.throttle_min,
               vehicle.throttle_max),
      mass_kg_(vehicle.wet_mass_kg()) {
  output_.mode = FlightMode::kBoot;
}

double FlightComputer::propellant_needed_kg(FlightMode mode, double met_s, double height_m,
                                            double vz_mps) const noexcept {
  const double hover_flow_kgps = mass_kg_ / vehicle_.isp_s;  // m g / (Isp g0) with g = g0
  const guidance::LandAtConfig& lc = land_at_.config();
  double plan_kg = 0.0;
  if (mode == FlightMode::kDivert && land_at_.plan_propellant_left_kg(met_s, plan_kg)) {
    // DIVERT with a plan: the rest of the plan, then the terminal descent from the gate. The
    // plan's final-mass floor holds kTerminalMarginS of hover flow beyond the profile; this
    // check counts kLandAtCheckMarginS of it, so burning more than the difference above the
    // plan (between re-plans, or after rejected ones) raises the fault.
    return vehicle_.propellant_reserve_kg + plan_kg +
           (hover_flow_kgps * (land_at_.terminal_duration_s() + kLandAtCheckMarginS));
  }
  if (mode == FlightMode::kTerminalDescent) {
    // The profile's own time to go from here: the requirement falls as the descent burns, so
    // it agrees with the floor the plan ended at (no fault on a landing that keeps the reserve).
    return vehicle_.propellant_reserve_kg +
           (hover_flow_kgps *
            (guidance::descent_profile_time_s(lc, std::max(height_m, 0.0), vz_mps) +
             kLandAtCheckMarginS));
  }
  // ASCENT, HOVER, and DIVERT while the first plan is computed: the stage-1 requirement,
  // descending from here (in DIVERT the hover is held meanwhile).
  const double descent_s = std::max(height_m, 0.0) / config_.guidance.descent_speed_mps;
  const double margin_s = mode == FlightMode::kDivert ? kDivertHoldMarginS : kDescentMarginS;
  return vehicle_.propellant_reserve_kg + (hover_flow_kgps * (descent_s + margin_s));
}

double FlightComputer::payable_offset_m(FlightMode mode, double flown_m,
                                        double vz_mps) const noexcept {
  // Each metre of offset adds about 1 / touchdown_speed_mps seconds at the hover flow: the
  // vehicle believes itself lower and finishes at the floor sink. What the propellant above the
  // reserve and the normal profile from the flown height (with the DESCENT check's margin)
  // leaves, converted back into metres at the floor sink.
  const double hover_flow_kgps = mass_kg_ / vehicle_.isp_s;
  guidance::LandAtConfig profile = land_at_.config();
  profile.descent_speed_mps = mode == FlightMode::kAbort ? config_.guidance.abort_descent_speed_mps
                                                         : config_.guidance.descent_speed_mps;
  const double needed_kg =
      vehicle_.propellant_reserve_kg +
      (hover_flow_kgps *
       (guidance::descent_profile_time_s(profile, std::max(flown_m, 0.0), vz_mps) +
        kDescentMarginS));
  const double spare_kg = (mass_kg_ - vehicle_.dry_mass_kg) - needed_kg;
  return std::max(spare_kg, 0.0) / hover_flow_kgps * config_.guidance.touchdown_speed_mps;
}

double FlightComputer::height_m() const noexcept {
  const NavState& nav = estimator_.state();
  // Height of the landing-gear base: CoM height minus the CoM offset along the body axis.
  return nav.position_m.z - (vehicle_.com_height_above_base_m * body_z_in_world(nav.attitude).z);
}

void FlightComputer::enqueue_uplink(const msgs::Command& cmd) noexcept {
  commands_.enqueue(cmd, msgs::CommandSource::kUplink, events_);
}

void FlightComputer::nack_unknown_opcode(std::uint32_t cmd_seq, std::uint8_t raw_opcode) noexcept {
  events_.command_result(cmd_seq, static_cast<msgs::CommandOpcode>(raw_opcode),
                         msgs::CommandSource::kUplink, NackReason::kUnknownOpcode);
}

void FlightComputer::channel_isolated(std::uint8_t mask) noexcept {
  // Raised once; a later isolation (a second channel) reports the new mask in its own event.
  if (faults_.active(msgs::FaultCode::kChannelIsolated)) {
    events_.fault(msgs::FaultCode::kChannelIsolated, true, msgs::Severity::kWarning,
                  static_cast<float>(mask));
  } else {
    faults_.set(msgs::FaultCode::kChannelIsolated, true, static_cast<float>(mask), events_,
                msgs::Severity::kWarning);
  }
}

void FlightComputer::set_fault(msgs::FaultCode code, bool active, float value) noexcept {
  faults_.set(code, active, value, events_);
}

msgs::NavStatus FlightComputer::nav_status() const noexcept {
  if (nav_status_override_.has_value()) {
    return *nav_status_override_;
  }
  return estimator_.status();
}

bool FlightComputer::on_a_pad(double& distance_m) const noexcept {
  const Vec3& p = estimator_.state().position_m;
  bool on_pad = false;
  distance_m = std::numeric_limits<double>::infinity();
  for (const Pad& pad : site_.pads) {
    const double d = hypot2(p.x - pad.position_m.x, p.y - pad.position_m.y);
    distance_m = std::min(distance_m, d);
    on_pad = on_pad || d <= pad.landing_zone_radius_m + config_.divert.launch_pad_margin_m;
  }
  return on_pad;
}

CommandOutcome FlightComputer::execute_command(const msgs::Command& cmd, double met_s) noexcept {
  const bool launch = cmd.opcode == msgs::CommandOpcode::kLaunch;
  const bool land_at = cmd.opcode == msgs::CommandOpcode::kLandAt;
  if (!modes_.valid_in_mode(cmd.opcode)) {
    return {.reason = NackReason::kInvalidInMode, .value = 0.0F};
  }
  const NavState& nav = estimator_.state();
  const Pad* pad = nullptr;
  if (launch || land_at) {
    // docs/icd.md section 7.1: FAULT_ACTIVE, then NAV_NOT_READY for LAUNCH; UNKNOWN_PAD,
    // NAV_NOT_READY and TARGET_UNREACHABLE for LAND_AT.
    // NAV_MONITOR refuses LAND_AT only (docs/fdir.md section 3.7).
    if (land_at ? faults_.blocks_land_at() : faults_.blocks_flight_commands()) {
      const auto mask = static_cast<float>(faults_.active_mask());
      return {.reason = NackReason::kFaultActive, .value = mask};
    }
    if (land_at) {
      pad = site_.pad(cmd.pad_id);
      if (pad == nullptr) {
        return {.reason = NackReason::kUnknownPad, .value = 0.0F};
      }
    }
    if (nav_status() != msgs::NavStatus::kNominal) {
      return {.reason = NackReason::kNavNotReady, .value = 0.0F};
    }
    if (launch) {
      // A GNSS offset already present on the pad is invisible to the filter (docs/nav.md
      // section 7.4); a position estimate off every pad is the symptom.
      double distance = 0.0;
      if (!on_a_pad(distance)) {
        return {.reason = NackReason::kNavNotReady, .value = static_cast<float>(distance)};
      }
      const int not_ready = sensors_not_ready();
      if (not_ready != 0) {
        return {.reason = NackReason::kSensorsNotReady, .value = static_cast<float>(not_ready)};
      }
    }
    if (land_at) {
      const std::uint8_t reasons =
          land_at_.check_target(nav.position_m, nav.velocity_mps, mass_kg_, pad->position_m);
      if (reasons != 0) {
        return {.reason = NackReason::kTargetUnreachable, .value = static_cast<float>(reasons)};
      }
    }
  }
  const NackReason reason = modes_.execute(cmd, met_s, events_);
  if (reason == NackReason::kNone && launch) {
    target_pad_id_ = 0;
  }
  if (reason == NackReason::kNone && land_at && pad != nullptr) {
    target_pad_id_ = cmd.pad_id;
    land_cmd_ = guidance::LandAtCommand{};
    const Vec3 hover_accel = body_z_in_world(nav.attitude) * (thrust_est_n_ / mass_kg_);
    land_at_.begin(cmd.pad_id, pad->position_m, nav.position_m, mass_kg_, met_s, hover_accel);
  }
  return {.reason = reason, .value = 0.0F};
}

void FlightComputer::process_commands(std::uint64_t met_us, double met_s) noexcept {
  // Sequence entries go through the same queue and handler as uplink commands. Push them
  // one at a time so a long burst can never overflow the queue. An entry marked
  // wait_nav_nominal waits for the status of the last cycle to be NOMINAL and, with
  // measurement management on, for the receivers' calibration on the pad to be complete
  // (docs/icd.md section 8.3), which LAUNCH needs (docs/fdir.md section 3.7), as long as it
  // can complete: with a receiver out the LAUNCH goes, and is refused SENSORS_NOT_READY.
  const bool nav_nominal = estimator_.status() == msgs::NavStatus::kNominal && sensors_settled();
  for (auto due = sequence_.next_due(met_us, nav_nominal); due.has_value();
       due = sequence_.next_due(met_us, nav_nominal)) {
    if (commands_.queued() == CommandHandler::kQueueCapacity) {
      commands_.process([&](const msgs::Command& c) { return execute_command(c, met_s); }, events_);
    }
    commands_.enqueue(*due, msgs::CommandSource::kSequence, events_);
  }
  commands_.process([&](const msgs::Command& c) { return execute_command(c, met_s); }, events_);
}

msgs::ActuatorCommand FlightComputer::step(const msgs::SensorFrame& packet,
                                           const msgs::PacketMeta& meta) noexcept {
  // The chamber pressure, the gimbal resolvers and the leg switches are not managed sensors;
  // unit A's view carries them. The IMU, GNSS and altimeter checks below read the estimator's
  // sample instead (step 2).
  const SensorSample frame = unit_view(packet);
  const double met_s = static_cast<double>(meta.met_us) * 1e-6;
  double dt = kNominalDtS;
  if (cycles_ > 0) {
    dt = std::clamp(met_s - met_s_, 1e-4, kMaxDtS);
  }
  met_s_ = met_s;

  if (cycles_ == 0) {
    modes_.complete_boot(met_s, events_);
    events_.info(msgs::InfoCode::kBootComplete, msgs::Severity::kInfo,
                 static_cast<float>(sequence_.size()));
  }

  // Thrust and mass from the measured chamber pressure (thrust is proportional to it).
  const double measured_throttle =
      frame.engine_chamber_pressure_pa / vehicle_.chamber_pressure_max_pa;
  thrust_est_n_ = std::isfinite(measured_throttle)
                      ? std::clamp(measured_throttle, 0.0, 1.5) * vehicle_.max_thrust_n
                      : expected_throttle_ * vehicle_.max_thrust_n;
  // Propellant flows only while the engine burns: commanded on (last cycle), past the
  // ignition delay, and producing real pressure. Integrating clamped sensor noise with the
  // engine off would drain the estimate on the pad (about 0.5 kg per minute).
  const bool burning = output_.engine_on && engine_on_time_s_ > vehicle_.ignition_delay_s &&
                       std::isfinite(measured_throttle) && measured_throttle > kMinBurnThrottle;
  if (burning) {
    mass_kg_ = std::max(vehicle_.dry_mass_kg,
                        mass_kg_ - (thrust_est_n_ / (vehicle_.isp_s * vehicle_.g0_mps2) * dt));
  }

  // 1. Commands.
  process_commands(meta.met_us, met_s);

  // 2. Estimation. The navigation filter and the stage-1 backup both step on the frame. The
  // filter is the source unless it is not usable (aligning, INVALID) or backup_required()
  // (docs/icd.md section 9.1).
  leg_contact_ = frame.leg_contact;
  legs_.update(frame.leg_contact);
  // Actuator model for the backup, used while the IMU is out, and its gates, off once the IMU
  // is declared lost: IMU_INVALID as of the last cycle (FDIR runs after the estimators), so a
  // dropout shorter than the persistence keeps them.
  estimator_.set_thrust_estimate(burning ? thrust_est_n_ : 0.0, mass_kg_);
  estimator_.set_imu_lost(faults_.active(msgs::FaultCode::kImuInvalid));
  // The trim cancels an angle bias beta = -trim; the IMU-free model starts from its torque.
  const std::array<double, 2>& trim = attitude_.trim_rad();
  estimator_.set_gimbal_bias({-std::get<0>(trim), -std::get<1>(trim)});
  estimator_.update(packet, meta, dt);
  // The flight computer's own checks (FDIR, the tip-over fixes) read the sample the backup
  // read: unit A with management off, as in stage 2; with it on, the fused frame, never an
  // isolated or implausible unit's sample (docs/fdir.md section 3.3).
  const SensorSample& sensed = estimator_.backup_input();
  const bool new_fix = sensed.gnss_valid && sensed.gnss_fix_count != last_fix_count_;
  if (sensed.gnss_valid) {
    last_fix_count_ = sensed.gnss_fix_count;
  }
  const bool on_backup_before = estimator_.on_backup();
  estimator_.select(backup_required());
  report_nav_resets(met_s);
  report_management_events();

  // 3. Fault detection.
  FaultInputs fi;
  fi.dt_s = dt;
  fi.airborne = FlightModeMachine::is_airborne(modes_.mode());
  const FlightMode now_mode = modes_.mode();
  fi.propellant_check = now_mode == FlightMode::kAscent || now_mode == FlightMode::kHover ||
                        is_land_at_mode(now_mode);
  fi.imu_ok = sensed.imu_valid && is_finite(Vec3::from(sensed.imu_specific_force_mps2)) &&
              is_finite(Vec3::from(sensed.imu_angular_rate_radps));
  fi.new_gnss_fix = new_fix;
  fi.altimeter_valid = sensed.altimeter_valid;
  fi.height_m = height_m();
  fi.management = management_inputs();
  fi.altimeter_expected = !fi.airborne || fi.height_m < config_.faults.altimeter_check_below_m;
  fi.tilt_rad = tilt_angle(estimator_.state().attitude);
  fi.nav_invalid = estimator_.status() == msgs::NavStatus::kInvalid;
  fi.engine_on_cmd = output_.engine_on;
  fi.engine_on_time_s = engine_on_time_s_;
  fi.expected_throttle = expected_throttle_;
  fi.measured_throttle = measured_throttle;
  fi.propellant_kg = mass_kg_ - vehicle_.dry_mass_kg;
  fi.propellant_needed_kg =
      propellant_needed_kg(now_mode, met_s, fi.height_m, estimator_.state().velocity_mps.z);
  fi.overrun = static_cast<double>(timing_.last_us) > config_.executive.cycle_budget_s * 1e6;
  fi.planner_overrun = land_cmd_.planner_overrun;  // last cycle's handoff
  faults_.update(fi, events_);
  judge_leg_sensors(now_mode, met_s, fi.height_m);

  // 4. Mode transitions.
  const FlightMode before = modes_.mode();
  const bool descending = before == FlightMode::kDescent || before == FlightMode::kAbort ||
                          before == FlightMode::kTerminalDescent;
  const bool airborne = FlightModeMachine::is_airborne(before);

  // IMU lost in flight: the fallback descent on the backup's IMU-free estimate (see control()).
  const bool imu_invalid = faults_.active(msgs::FaultCode::kImuInvalid);
  if (imu_invalid && !imu_degraded_ && airborne) {
    events_.info(msgs::InfoCode::kImuDegraded, msgs::Severity::kCritical,
                 static_cast<float>(fi.height_m));
  }
  imu_degraded_ = imu_invalid && (airborne || imu_degraded_);

  // From here on, the source for the rest of the cycle. A change in flight restarts the ABORT
  // references from the new estimate (5. Guidance).
  estimator_.select(backup_required());
  const bool source_changed = estimator_.on_backup() != on_backup_before;
  const NavState& nav = estimator_.state();
  const double height = height_m();
  const double vz = nav.velocity_mps.z;
  const double tilt = tilt_angle(nav.attitude);

  // Touchdown assessment: an out-of-limits impact is never reported as LANDED. The vehicle
  // stays in ABORT with the engine off and a HARD_IMPACT event.
  // The cuts a closed leg starts (a sink past the limit, leaning on the legs) take a second
  // piece of evidence: legs_required legs closed, or the estimate's lowest foot at the
  // contact height. One switch closing in the air (stuck, or a glitch) during an arrest
  // tilted up to arrest_max_tilt_rad, or a descent at 2 m/s, cuts nothing (issue #18 review).
  const bool foot_down =
      impact_.lowest_foot_m(height, imu_degraded_ ? Quat{} : nav.attitude) <
      config_.touchdown.height_m;
  track_legs(descending, height, tilt, foot_down);
  track_impact(sensed, new_fix, descending, height, source_changed);
  // The engine is never cut on the height estimate alone (FDIR-11, docs/fdir.md section 3.8):
  // the stage-2 confirmation and the stalled-descent confirmation count with the legs
  // (TouchdownJudge).
  const bool estimate_down = touchdown_.update(descending && !crashed_, height, vz);
  // A descent the ground has stopped under an estimate biased high (GroundStallDetector),
  // against the reference the descent flies: in TERMINAL_DESCENT, LAND_AT guidance's profile.
  const double stall_ref_m = before == FlightMode::kTerminalDescent
                                 ? land_at_.terminal_height_ref_m(guidance_out_.height_ref_m)
                                 : guidance_out_.height_ref_m;
  const bool stalled = stall_.update(descending && !crashed_, height, vz, stall_ref_m,
                                     thrust_est_n_, mass_kg_, vehicle_.g0_mps2, dt);
  const TouchdownBasis basis = judge_.update(descending && !crashed_, estimate_down, stalled,
                                             height, vz, legs_, dt);
  if (judge_.disagree_raised()) {
    faults_.set(msgs::FaultCode::kTouchdownDisagree, true, static_cast<float>(height), events_,
                msgs::Severity::kWarning);
  }
  bool touchdown = basis != TouchdownBasis::kNone;
  const bool fast_ground_contact =
      descending &&
      (height < config_.touchdown.height_m ||
       (legs_.closed() > 0 && (foot_down || legs_.down()))) &&
      impact_.sink_mps() > vehicle_.max_touchdown_speed_mps;
  const bool tipped_over = descending && tipped_fixes_ >= kTipOverFixes;
  const bool leaning_on_legs = descending && tilted_on_legs_ >= kTiltedOnLegsCycles;
  if (!crashed_ && (fast_ground_contact || tipped_over || leaning_on_legs || touchdown)) {
    unsigned causes = touchdown ? impact_causes(tilt) : 0U;
    causes |= (fast_ground_contact ? kCauseSink : 0U) | (tipped_over ? kCauseTipOver : 0U) |
              (leaning_on_legs ? kCauseTilt : 0U);
    if (causes != 0U) {
      crashed_ = true;
      touchdown = false;
      report_hard_impact(causes, tilt);
    }
  }

  ModeConditions mc;
  mc.met_s = met_s;
  mc.height_m = height;
  mc.vertical_speed_mps = vz;
  mc.touchdown = touchdown;
  mc.abort_fault = faults_.abort_required() || crashed_;
  mc.propellant_low = faults_.active(msgs::FaultCode::kPropellantLow);
  const msgs::NavStatus nav_st = nav_status();
  mc.nav_invalid = nav_st == msgs::NavStatus::kInvalid;
  mc.nav_degraded = nav_st == msgs::NavStatus::kDegraded;
  // The IMU or GNSS down to one usable unit or none abandons a running divert (docs/fdir.md
  // section 3.6, reason 6); one altimeter left does not: the terminal descent has the legs.
  const bool redundancy_abandon = faults_.navigation_redundancy_low();
  mc.divert_abandon = land_cmd_.abandon != guidance::AbandonReason::kNone || redundancy_abandon;
  mc.at_gate = land_cmd_.at_gate;
  modes_.update(mc, events_);

  const bool entered = modes_.transition_count() != seen_transitions_;
  seen_transitions_ = modes_.transition_count();
  const FlightMode mode = modes_.mode();
  // The fallback latch (backup_required()): set from the first ABORT cycle on the backup,
  // released when the ABORT ends at touchdown.
  fallback_latched_ = mode == FlightMode::kAbort && (fallback_latched_ || estimator_.on_backup());
  if (entered) {
    if (mode == FlightMode::kLanded) {
      events_.info(msgs::InfoCode::kTouchdown, msgs::Severity::kInfo, static_cast<float>(vz));
      events_.info(msgs::InfoCode::kEngineCutoff, msgs::Severity::kInfo,
                   static_cast<float>(height));
    }
    if (mode == FlightMode::kHover) {
      events_.info(msgs::InfoCode::kHoverStart, msgs::Severity::kInfo,
                   static_cast<float>(modes_.hover_duration_s()));
    }
    if (mode == FlightMode::kDescent && mc.propellant_low) {
      events_.info(msgs::InfoCode::kPropellantDescent, msgs::Severity::kWarning,
                   static_cast<float>(fi.propellant_kg));
    } else if (mode == FlightMode::kDescent && before == FlightMode::kDivert) {
      guidance::AbandonReason why = land_cmd_.abandon;
      if (mc.nav_degraded) {
        why = guidance::AbandonReason::kNavDegraded;
      } else if (why == guidance::AbandonReason::kNone && redundancy_abandon) {
        why = guidance::AbandonReason::kSensorRedundancy;
      }
      events_.info(msgs::InfoCode::kDivertAbandoned, msgs::Severity::kWarning,
                   static_cast<float>(why));
    }
    if (!is_land_at_mode(mode) && land_at_.active()) {
      land_at_.cancel();  // the plan is dropped; target_pad_id stays until the next LAUNCH
      land_cmd_ = guidance::LandAtCommand{};
    }
    if (mode == FlightMode::kAscent) {
      vertical_.reset();
      attitude_.reset_trim();  // each flight learns its own trim
      legs_.start_flight();
      judge_.start_flight();
      liftoff_met_s_ = met_s;
      leg_contact_reported_ = false;
      faults_.set(msgs::FaultCode::kTouchdownDisagree, false, 0.0F, events_,
                  msgs::Severity::kWarning);
    }
    touchdown_.reset();
    stall_.reset();
    judge_.reset();
  }

  // 5. Guidance. When the source changes in ABORT (the fallback descent starts in an ABORT
  // already flying the filter; it never ends before touchdown, and the faults behind it abort,
  // so no other airborne mode can see a change once the filter has flown), the ABORT profile
  // restarts from the new estimate as on entry: bumplessly, holding the horizontal position
  // where it changed (docs/icd.md section 9.1).
  const bool restart = entered || (source_changed && mode == FlightMode::kAbort);
  // Every descent to land where the vehicle is, entered from a moving state (an abort-class
  // fault or the ABORT command in any airborne mode, a divert abandoned, PROPELLANT_LOW),
  // arrests the horizontal velocity first (AbortArrest; control() flies it).
  // Limited to the stage-1 demands (the hover hold's tilt, the stage-1 descent rate limit)
  // without the IMU and after ENGINE_PRESSURE or ATTITUDE_LIMIT (AbortArrest).
  // The lower-height rule (docs/fdir.md section 4.3): DESCENT and ABORT fly the lower of the
  // GNSS and altimeter heights once they disagree beyond the gate, above the commit height.
  // Every change of its offset re-bases the guidance reference, so it moves the target and not
  // the sink rate. A new descent starts it afresh; other modes fly the estimate.
  // Reset in every other mode, so a descent entered from one starts afresh. The only entry from
  // one landing-here mode into the other, an ABORT from DESCENT, carries the rule over (its
  // offset, engagement, commit and bound): the ABORT restarts from the flown height, and the
  // source never changes below the commit height (FDIR-14). The offset is bounded by what the
  // propellant above the reserve pays for.
  const bool land_here = mode == FlightMode::kAbort || mode == FlightMode::kDescent;
  if (!land_here || crashed_) {
    height_rule_.reset();
  }
  double flown = height;
  if (land_here && !crashed_) {
    const double offset_before = height_rule_.offset();
    const std::optional<double> gnss_h =
        new_fix ? gnss_base_height_m(sensed, nav.attitude, vehicle_) : std::nullopt;
    const double payable = height_rule_.committed()
                               ? AbortHeightRule::kNoBoundM
                               : payable_offset_m(mode, height + offset_before, vz);
    const double offset = height_rule_.update(
        gnss_h, altimeter_base_height_m(sensed, nav.attitude, vehicle_), height, payable);
    guidance_.rebase(offset - offset_before);
    flown = height + offset;
  }
  const bool arrest_limit = imu_degraded_ || faults_.active(msgs::FaultCode::kEnginePressure) ||
                            faults_.active(msgs::FaultCode::kAttitudeLimit);
  const bool arresting =
      arrest_.update(mode == FlightMode::kAbort || mode == FlightMode::kDescent,
                     restart && !crashed_, hypot2(nav.velocity_mps.x, nav.velocity_mps.y), met_s,
                     arrest_limit);
  guidance_.set_arrest(arresting, arrest_.limited());
  guidance_out_ = guidance_.update(mode, restart, met_s - modes_.mode_entry_met_s(),
                                   modes_.target_altitude_m(), flown, vz, nav.position_m, dt);
  if (is_land_at_mode(mode)) {
    land_cmd_ =
        land_at_.update(mode == FlightMode::kTerminalDescent, met_s, nav.position_m,
                        nav.velocity_mps, mass_kg_, height, body_z_in_world(nav.attitude), dt);
  }

  // 6. Control.
  control(dt);

  // 7. Expected-thrust model for the chamber-pressure monitor.
  update_engine_model(dt);
  ++cycles_;
  return output_;
}

void FlightComputer::track_impact(const SensorSample& frame, bool new_fix, bool descending,
                                  double height, bool source_changed) noexcept {
  const NavState& nav = estimator_.state();
  // Without the IMU the attitude is not observable: contact is then judged with the feet at
  // the base height (later on one leg, so the conservative side). On a cycle whose estimate
  // source changed, the height and the vertical speed step: no contact is latched on it.
  impact_.update(descending, height, imu_degraded_ ? Quat{} : nav.attitude, nav.velocity_mps.z,
                 hypot2(nav.velocity_mps.x, nav.velocity_mps.y), !source_changed);
  // Tip-over from the raw GNSS antenna height, independent of the estimator, but never on that
  // one sensor alone: a fix counts only while the altimeter has no return (it has none beyond
  // its 30 deg incidence limit, so a vehicle lying over has none) and the IMU shows the
  // vehicle tilted beyond the touchdown limit, or is lost. An upright vehicle in the air with
  // a receiver offset downwards meets neither, and its engine is not cut (docs/fsw/README.md,
  // "Touchdown assessment"). While the legs are in use, only after contact as well: a low
  // antenna before any leg has closed is not a vehicle on its side (docs/fdir.md section 3.8).
  const bool after_contact = !legs_.in_use() || leg_contact_seen_ || judge_.disagree();
  if (!after_contact) {
    tipped_fixes_ = 0;
  } else if (new_fix && frame.gnss_valid) {
    const double upright_m = vehicle_.com_height_above_base_m + vehicle_.gnss_antenna_body_m.z;
    const double antenna_z = std::get<2>(frame.gnss_position_m);
    const bool low = std::isfinite(antenna_z) && antenna_z < upright_m - kTipOverMarginM;
    const bool lying =
        !frame.altimeter_valid &&
        (imu_degraded_ || tilt_angle(nav.attitude) > vehicle_.max_touchdown_tilt_rad);
    tipped_fixes_ = low && lying ? tipped_fixes_ + 1 : 0;
  }
}

ManagementInputs FlightComputer::management_inputs() const noexcept {
  ManagementInputs in;
  in.enabled = estimator_.managed();
  if (!in.enabled) {
    return in;
  }
  const nav::ManagementRecord& m = estimator_.management();
  in.set_status = m.set_status;
  for (std::size_t kind = 0; kind < 3; ++kind) {
    const auto& reasons = element(m.isolation, kind);
    element(in.any_isolated, kind) = std::ranges::any_of(
        reasons, [](msgs::IsolationReason r) { return r != msgs::IsolationReason::kNone; });
    const auto& stats = element(m.statistic, kind);
    element(in.statistic, kind) = *std::ranges::max_element(stats);
  }
  in.monitor_flags = m.monitor_flags;
  const nav::ManagementParams& p = estimator_.filter().params().management;
  in.gnss_disagree_raise_s =
      tie_break_decision_s(p.gnss_window, p.gnss_isolate, vehicle_.gnss_rate_hz);
  in.altimeter_disagree_raise_s =
      tie_break_decision_s(p.altimeter_window, p.altimeter_isolate, vehicle_.altimeter_rate_hz);
  return in;
}

int FlightComputer::sensors_not_ready() const noexcept {
  // docs/fdir.md section 3.7: only with management on; with it off, as in stage 2.
  if (!estimator_.managed()) {
    return 0;
  }
  const nav::ManagementRecord& m = estimator_.management();
  if (!std::ranges::all_of(m.set_status, [](msgs::SensorSetStatus s) {
        return s == msgs::SensorSetStatus::kTriplex;
      })) {
    return kNotReadyRedundancy;
  }
  if (!m.gnss_calibrated) {
    return kNotReadyCalibration;
  }
  // Every leg sensor reads closed (debounced) and none is disqualified (OPEN_ON_PAD).
  const std::uint32_t legs = (1U << static_cast<unsigned>(vehicle_.leg_count)) - 1U;
  if ((legs_.debounced() & legs) != legs || legs_.disqualified() != 0U) {
    return kNotReadyLegs;
  }
  return 0;
}

bool FlightComputer::sensors_settled() const noexcept {
  if (!estimator_.managed()) {
    return true;
  }
  const nav::ManagementRecord& m = estimator_.management();
  return m.gnss_calibrated ||
         element(m.set_status, kGnssKind) != msgs::SensorSetStatus::kTriplex;
}

void FlightComputer::report_management_events() noexcept {
  // SENSOR_ISOLATED, GNSS_CALIBRATED and NAV_MONITOR_CHANGE of this frame, in management's
  // order (docs/icd.md section 7.1). Management off raises none.
  if (!estimator_.managed()) {
    return;
  }
  for (const nav::ManagementEvent& e : estimator_.management().frame_events()) {
    msgs::Severity severity = msgs::Severity::kInfo;
    if (e.code == msgs::InfoCode::kSensorIsolated ||
        (e.code == msgs::InfoCode::kNavMonitorChange && e.value != 0.0)) {
      severity = msgs::Severity::kWarning;
    }
    events_.info(e.code, severity, static_cast<float>(e.value));
  }
}

void FlightComputer::judge_leg_sensors(FlightMode mode, double met_s, double height) noexcept {
  // Disqualified for the rest of the flight (docs/fdir.md section 3.8): a switch open on the pad
  // before LAUNCH (once the switches have had a debounce to read closed), or closed (debounced)
  // in an airborne mode above stuck_closed_height_m more than stuck_closed_after_liftoff_s
  // after liftoff. Before the touchdown judgement of the same cycle. With management off it is
  // skipped, as the launch checks are: the stage-2 flight (FDIR-1).
  if (!estimator_.managed()) {
    return;
  }
  const std::uint32_t legs = (1U << static_cast<unsigned>(vehicle_.leg_count)) - 1U;
  const std::uint32_t debounced = legs_.debounced() & legs;
  std::uint32_t open_on_pad = 0U;
  std::uint32_t stuck_closed = 0U;
  const bool on_pad = mode == FlightMode::kIdle || mode == FlightMode::kArmed;
  if (on_pad && std::cmp_greater_equal(cycles_, config_.legs.debounce_cycles)) {
    open_on_pad = legs & ~debounced;
  }
  if (FlightModeMachine::is_airborne(mode) &&
      met_s - liftoff_met_s_ > config_.legs.stuck_closed_after_liftoff_s &&
      height > config_.legs.stuck_closed_height_m) {
    stuck_closed = debounced;
  }
  const std::uint32_t fresh = (open_on_pad | stuck_closed) & ~legs_.disqualified();
  if (fresh == 0U) {
    return;
  }
  legs_.disqualify(fresh);
  const auto all = static_cast<float>(legs_.disqualified());
  // Raised once; a later disqualification reports the new mask in its own event.
  if (faults_.active(msgs::FaultCode::kLegSensorFault)) {
    events_.fault(msgs::FaultCode::kLegSensorFault, true, msgs::Severity::kWarning, all);
  } else {
    faults_.set(msgs::FaultCode::kLegSensorFault, true, all, events_, msgs::Severity::kWarning);
  }
  constexpr std::uint32_t kLegKind = 4;  // SENSOR_ISOLATED's kind for a leg (icd.md 7.1)
  for (std::uint32_t leg = 0; std::cmp_less(leg, vehicle_.leg_count); ++leg) {
    const std::uint32_t bit = 1U << leg;
    if ((fresh & bit) == 0U) {
      continue;
    }
    const msgs::IsolationReason reason = (open_on_pad & bit) != 0U
                                             ? msgs::IsolationReason::kOpenOnPad
                                             : msgs::IsolationReason::kStuckClosed;
    const std::uint32_t value = (static_cast<std::uint32_t>(reason) * 100U) + (kLegKind * 10U) + leg;
    events_.info(msgs::InfoCode::kSensorIsolated, msgs::Severity::kWarning,
                 static_cast<float>(value));
  }
}

void FlightComputer::track_legs(bool descending, double height, double tilt,
                                bool foot_down) noexcept {
  // A switch closed above the touchdown zone is a stuck switch or an estimate biased high:
  // excluded until it reads open (LegSensors::set_above_zone()).
  legs_.set_above_zone(height >= config_.legs.stuck_closed_height_m);
  const int closed = legs_.closed();
  leg_contact_seen_ = descending && (leg_contact_seen_ || closed > 0);
  if (leg_contact_seen_ && !leg_contact_reported_ && height < ImpactMonitor::kZoneM) {
    leg_contact_reported_ = true;
    events_.info(msgs::InfoCode::kLegContact, msgs::Severity::kInfo, static_cast<float>(closed));
  }
  // Leaning past the touchdown limit on the legs: the IMU attitude after contact (not observable
  // without the IMU; the GNSS check remains), on the ground by the estimate's lowest foot or
  // legs_required legs closed.
  const bool tilted = leg_contact_seen_ && legs_.in_use() && !imu_degraded_ &&
                      (foot_down || legs_.down()) && tilt > vehicle_.max_touchdown_tilt_rad;
  tilted_on_legs_ = tilted ? std::min(tilted_on_legs_ + 1, kTiltedOnLegsCycles) : 0;
}

bool FlightComputer::backup_required() const noexcept {
  // An ABORT that has started on the backup (NAV_INVALID, the IMU lost) stays on it until
  // touchdown, even if the filter recovers: one switch per ABORT, not one per INVALID episode
  // of a filter that confirms a drifting receiver again and again.
  if (imu_degraded_ || fallback_latched_) {
    return true;
  }
  // A descent on the backup does not return to the filter in the touchdown zone. Below the
  // altimeter's minimum range nothing but GNSS can refuse a reset of the filter (docs/nav.md
  // section 7.4), so a receiver that stays offset is confirmed there, and switching to it
  // would put the vehicle on the ground metres above it with the engine running.
  const FlightMode m = modes_.mode();
  const bool descending =
      m == FlightMode::kDescent || m == FlightMode::kAbort || m == FlightMode::kTerminalDescent;
  return descending && estimator_.on_backup() && height_m() < ImpactMonitor::kZoneM;
}

unsigned FlightComputer::impact_causes(double tilt_rad) const noexcept {
  unsigned causes = 0U;
  if (impact_.sink_mps() > vehicle_.max_touchdown_speed_mps) {
    causes |= kCauseSink;
  }
  if (impact_.horizontal_mps() > vehicle_.max_touchdown_lateral_mps) {
    causes |= kCauseHorizontal;
  }
  // Without the IMU the tilt is not observable; the speeds and the GNSS tip-over check remain.
  if (!imu_degraded_ && tilt_rad > vehicle_.max_touchdown_tilt_rad) {
    causes |= kCauseTilt;
  }
  if (tipped_fixes_ >= kTipOverFixes) {
    causes |= kCauseTipOver;
  }
  return causes;
}

void FlightComputer::report_hard_impact(unsigned causes, double tilt_rad) noexcept {
  events_.info(msgs::InfoCode::kHardImpact, msgs::Severity::kCritical,
               static_cast<float>(impact_.sink_mps()));
  if ((causes & kCauseSink) != 0U) {
    events_.info(msgs::InfoCode::kImpactSinkRate, msgs::Severity::kCritical,
                 static_cast<float>(impact_.sink_mps()));
  }
  if ((causes & kCauseHorizontal) != 0U) {
    events_.info(msgs::InfoCode::kImpactHorizontalSpeed, msgs::Severity::kCritical,
                 static_cast<float>(impact_.horizontal_mps()));
  }
  if ((causes & kCauseTilt) != 0U) {
    events_.info(msgs::InfoCode::kImpactTilt, msgs::Severity::kCritical,
                 static_cast<float>(tilt_rad));
  }
  if ((causes & kCauseTipOver) != 0U) {
    events_.info(msgs::InfoCode::kImpactTipOver, msgs::Severity::kCritical,
                 static_cast<float>(tipped_fixes_));
  }
}

void FlightComputer::control(double dt) noexcept {
  output_.mode = modes_.mode();
  if (!guidance_out_.control_active || crashed_) {
    output_.engine_on = false;
    output_.throttle = 0.0;
    output_.gimbal_angle_cmd_rad = {0.0, 0.0};
    vertical_.reset();
    attitude_.reset_trim();
    return;
  }
  const NavState& nav = estimator_.state();
  // The gimbal trim learns only in flight: off the pad (no ground reaction torque), with the
  // engine thrusting and the attitude observable. Otherwise it is held (and still applied).
  // guidance_out_.integrate is guidance's off-pad test (base above 0.2 m) in every mode.
  attitude_.set_trim_integration(guidance_out_.integrate && guidance_out_.engine_on &&
                                 !imu_degraded_ && thrust_est_n_ >= config_.attitude.min_thrust_n);
  if (is_land_at_mode(output_.mode)) {
    // LAND_AT guidance: the tracker gives throttle and thrust direction together.
    output_.engine_on = guidance_out_.engine_on;
    output_.throttle = land_cmd_.throttle;
    if (nav.imu_outage_cycles > 0) {
      output_.gimbal_angle_cmd_rad = attitude_.hold_trim(dt);  // short dropout: as below
      return;
    }
    const AttitudeOutput a =
        attitude_.update(land_cmd_.thrust_dir_world, nav.attitude, nav.body_rate_radps,
                         thrust_est_n_, vehicle_.inertia_at(mass_kg_), dt, land_cmd_.max_tilt_rad);
    output_.gimbal_angle_cmd_rad = a.gimbal_rad;
    return;
  }
  // Vertical channel: always flown. While the IMU is out the height and sink rate come from
  // the altimeter and GNSS (with the thrust model as the estimator's prediction input).
  const double cos_tilt = std::max(body_z_in_world(nav.attitude).z, 0.5);
  const VerticalOutput v = vertical_.update(
      guidance_out_.height_ref_m, guidance_out_.vz_ref_mps, guidance_out_.az_ref_mps2,
      flown_height_m(),
      nav.velocity_mps.z, mass_kg_, cos_tilt, guidance_out_.integrate, dt);
  output_.engine_on = guidance_out_.engine_on;
  output_.throttle = v.throttle;

  if (!imu_degraded_ && nav.imu_outage_cycles > 0) {
    // Short dropout (below the IMU_INVALID persistence): command the held trim, the gimbal
    // angle at which the thrust passes through the (estimated) CoM and makes no torque, so
    // the vehicle keeps its attitude and rate. With no offset learned that is the centred
    // gimbal. Holding the last command instead would keep applying the torque the loop asked
    // for (0.1 s of a 0.2 deg command already leaves 0.003 rad/s of rate).
    output_.gimbal_angle_cmd_rad = attitude_.hold_trim(dt);
    return;
  }
  Vec3 lateral =
      horizontal_.update(guidance_out_.hold_position_m, Vec3{}, nav.position_m, nav.velocity_mps);
  double max_tilt_rad = config_.attitude.max_tilt_cmd_rad;
  if (arrest_.limited()) {
    // The limited arrest (no IMU, ENGINE_PRESSURE, ATTITUDE_LIMIT): the velocity null within
    // the hover hold's tilt and the lateral acceleration that tilt gives.
    lateral = arrest_.lateral_accel(nav.velocity_mps,
                                    vehicle_.g0_mps2 * std::tan(config_.attitude.max_tilt_cmd_rad));
  } else if (arrest_.active()) {
    // The arrest: a pure velocity null with the tracker's tilt.
    lateral = arrest_.lateral_accel(nav.velocity_mps);
    max_tilt_rad = config_.abort.arrest_max_tilt_rad;
  }
  const Vec3 thrust_dir{lateral.x, lateral.y, vehicle_.g0_mps2 + v.accel_cmd_mps2};
  const AttitudeOutput a =
      attitude_.update(thrust_dir, nav.attitude, nav.body_rate_radps, thrust_est_n_,
                       vehicle_.inertia_at(mass_kg_), dt, max_tilt_rad);
  output_.gimbal_angle_cmd_rad = a.gimbal_rad;
}

void FlightComputer::report_nav_resets(double met_s) noexcept {
  const std::uint32_t resets =
      element(estimator_.record().counts, static_cast<std::size_t>(nav::Counter::kNavResets));
  const bool reset = resets != nav_resets_;  // at most one per frame (docs/nav.md 4.2, 7.4)
  nav_resets_ = resets;
  if (reset && (!reset_reported_ || met_s - reset_event_met_s_ >= kNavResetEventPeriodS)) {
    events_.info(msgs::InfoCode::kNavReset, msgs::Severity::kWarning,
                 static_cast<float>(estimator_.filter().last_reset_shift_m()));
    reset_reported_ = true;
    reset_event_met_s_ = met_s;
  }
  // A reset leaves the filter INVALID until it is confirmed: the episode ends with INVALID.
  if (estimator_.status() != msgs::NavStatus::kInvalid) {
    reset_reported_ = false;
  }
}

void FlightComputer::update_engine_model(double dt) noexcept {
  if (!output_.engine_on) {
    engine_on_time_s_ = 0.0;
    expected_throttle_ = 0.0;
    return;
  }
  engine_on_time_s_ += dt;
  if (engine_on_time_s_ > vehicle_.ignition_delay_s) {
    const double tau = vehicle_.throttle_time_constant_s;
    expected_throttle_ += (output_.throttle - expected_throttle_) * (dt / (tau + dt));
  }
}

msgs::ActuatorCommand FlightComputer::safe_command() const noexcept {
  msgs::ActuatorCommand cmd{};
  cmd.engine_on = false;
  cmd.throttle = 0.0;
  cmd.gimbal_angle_cmd_rad = {0.0, 0.0};
  cmd.mode = modes_.mode();
  return cmd;
}

msgs::TelemetryState FlightComputer::telemetry() const noexcept {
  // The state fsw flies on (the filter's output, or the backup's in the fallback descent and
  // before alignment), and the filter's status, uncertainty, biases and counters.
  const NavState& nav = estimator_.state();
  const nav::Record& rec = estimator_.record();
  msgs::TelemetryState t{};
  t.mode = modes_.mode();
  t.active_faults = faults_.active_mask();
  t.position_est_m = nav.position_m.to_float_array();
  t.velocity_est_mps = nav.velocity_mps.to_float_array();
  t.attitude_est_q = nav.attitude.to_float_array();
  t.body_rate_est_radps = nav.body_rate_radps.to_float_array();
  t.engine_on_cmd = output_.engine_on;
  t.throttle_cmd = static_cast<float>(output_.throttle);
  t.gimbal_angle_cmd_rad = {
      static_cast<float>(std::get<0>(output_.gimbal_angle_cmd_rad)),
      static_cast<float>(std::get<1>(output_.gimbal_angle_cmd_rad)),
  };
  t.mass_est_kg = static_cast<float>(mass_kg_);
  t.target_altitude_m = FlightModeMachine::is_airborne(modes_.mode())
                            ? static_cast<float>(modes_.target_altitude_m())
                            : 0.0F;
  t.cycle_count = cycles_;
  t.exec_time_last_us = timing_.last_us;
  t.exec_time_max_us = timing_.max_us;
  t.overruns = timing_.overruns;
  t.last_cmd_seq = commands_.last_uplink_seq();
  t.events_dropped = events_.dropped();
  // Navigation fields (docs/icd.md section 7, docs/nav.md section 2): the filter's status
  // (INVALID while its estimate is not finite, docs/icd.md section 9.1; or a test's injected
  // one) and its uncertainty, biases and counters, cast to f32. Zero until the filter has
  // aligned.
  t.nav_status = nav_status();
  const auto sigma = [&rec](std::size_t k) {
    return static_cast<float>(std::sqrt(rec.covariance(k, k)));
  };
  for (std::size_t i = 0; i < 3; ++i) {
    element(t.position_sigma_m, i) = sigma(nav::kPos + i);
    element(t.velocity_sigma_mps, i) = sigma(nav::kVel + i);
    element(t.attitude_sigma_rad, i) = sigma(nav::kAtt + i);
    element(t.accel_bias_est_mps2, i) = static_cast<float>(element(rec.state.ba, i));
    element(t.gyro_bias_est_radps, i) = static_cast<float>(element(rec.state.bg, i));
  }
  const auto count = [&rec](nav::Counter c) {
    return element(rec.counts, static_cast<std::size_t>(c));
  };
  t.gnss_pos_accepted = count(nav::Counter::kGnssPosAccepted);
  t.gnss_pos_rejected = count(nav::Counter::kGnssPosRejected);
  t.gnss_vel_accepted = count(nav::Counter::kGnssVelAccepted);
  t.gnss_vel_rejected = count(nav::Counter::kGnssVelRejected);
  t.altimeter_accepted = count(nav::Counter::kAltimeterAccepted);
  t.altimeter_rejected = count(nav::Counter::kAltimeterRejected);
  t.gnss_late = count(nav::Counter::kGnssLate);
  t.altimeter_late = count(nav::Counter::kAltimeterLate);
  t.zupt_accepted = count(nav::Counter::kZuptAccepted);
  t.zupt_rejected = count(nav::Counter::kZuptRejected);
  t.nav_resets = count(nav::Counter::kNavResets);
  // Guidance fields (docs/icd.md section 7).
  t.target_pad_id = target_pad_id_;
  t.guidance_status = land_at_.status();
  t.guidance_plan_id = land_at_.plan_id();
  // 0 while there is no plan (status NONE, docs/icd.md section 7).
  t.time_to_go_s = t.guidance_status != msgs::GuidanceStatus::kNone
                       ? static_cast<float>(land_at_.time_to_go_s())
                       : 0.0F;
  Vec3 touchdown;
  t.predicted_touchdown_valid = land_at_.predicted_touchdown(touchdown);
  if (t.predicted_touchdown_valid) {
    t.predicted_touchdown_m = {static_cast<float>(touchdown.x), static_cast<float>(touchdown.y)};
  }
  return t;
}

msgs::SensorHealth FlightComputer::sensor_health() const noexcept {
  const nav::Record& rec = estimator_.record();
  msgs::SensorHealth h{};
  // Management off: unit A only, nothing managed (the zero values NOT_MANAGED, NONE, 0).
  h.management_enabled = estimator_.managed();
  if (h.management_enabled) {
    // Field for field the management record of the last frame (docs/icd.md section 7).
    const nav::ManagementRecord& m = estimator_.management();
    h.set_status = m.set_status;
    h.imu_health = element(m.health, kImuKind);
    h.gnss_health = element(m.health, kGnssKind);
    h.altimeter_health = element(m.health, kAltimeterKind);
    h.imu_isolation = element(m.isolation, kImuKind);
    h.gnss_isolation = element(m.isolation, kGnssKind);
    h.altimeter_isolation = element(m.isolation, kAltimeterKind);
    const auto to_f32 = [](const std::array<double, nav::kManagedUnits>& v) {
      return std::array<float, 3>{static_cast<float>(std::get<0>(v)),
                                  static_cast<float>(std::get<1>(v)),
                                  static_cast<float>(std::get<2>(v))};
    };
    h.imu_test_statistic = to_f32(element(m.statistic, kImuKind));
    h.gnss_test_statistic = to_f32(element(m.statistic, kGnssKind));
    h.altimeter_test_statistic = to_f32(element(m.statistic, kAltimeterKind));
    h.imu_excluded = element(m.excluded, kImuKind);
    h.gnss_excluded = element(m.excluded, kGnssKind);
    h.altimeter_excluded = element(m.excluded, kAltimeterKind);
    h.gnss_calibrated = m.gnss_calibrated;
    for (std::size_t u = 0; u < nav::kManagedUnits; ++u) {
      for (std::size_t i = 0; i < 3; ++i) {
        element(h.gnss_calibration_m, (3 * u) + i) =
            static_cast<float>(element(element(m.gnss_calibration_m, u), i));
      }
    }
    h.monitor_flags = m.monitor_flags;
  }
  h.leg_contact = leg_contact_;
  for (std::size_t i = 0; i < h.leg_disqualified.size(); ++i) {
    h.leg_disqualified.at(i) = (legs_.disqualified() & (1U << i)) != 0U;
  }
  // Debounced closed among the legs not disqualified (docs/messages.md SensorHealth).
  h.legs_closed = static_cast<std::uint8_t>(
      std::popcount(legs_.debounced() & ~legs_.disqualified() &
                    ((1U << static_cast<unsigned>(vehicle_.leg_count)) - 1U)));
  // The filter's GNSS and altimeter biases, zero until it has aligned (as in TelemetryState).
  for (std::size_t i = 0; i < 3; ++i) {
    element(h.gnss_bias_est_m, i) = static_cast<float>(element(rec.state.bp, i));
    element(h.gnss_bias_sigma_m, i) =
        static_cast<float>(std::sqrt(rec.covariance(nav::kGnssBias + i, nav::kGnssBias + i)));
  }
  h.altimeter_bias_est_m = static_cast<float>(rec.state.bh);
  h.altimeter_bias_sigma_m =
      static_cast<float>(std::sqrt(rec.covariance(nav::kAltBias, nav::kAltBias)));
  const std::array<double, 2>& trim = attitude_.trim_rad();
  h.gimbal_trim_rad = {static_cast<float>(std::get<0>(trim)),
                       static_cast<float>(std::get<1>(trim))};
  return h;
}

bool FlightComputer::guidance_plan(msgs::GuidancePlan& out) const noexcept {
  guidance::PlanPoints points;
  if (!land_at_.plan_points(points)) {
    return false;
  }
  out = msgs::GuidancePlan{};
  out.plan_id = land_at_.plan_id();
  out.target_pad_id = target_pad_id_;
  out.status = land_at_.divert().active_plan().converged ? msgs::GuidanceStatus::kSolved
                                                         : msgs::GuidanceStatus::kSuboptimal;
  out.plan_met_us = static_cast<std::uint64_t>(std::llround(land_at_.plan_t0_s() * 1e6));
  out.point_count = static_cast<std::uint8_t>(points.count);
  for (std::size_t i = 0; i < points.count; ++i) {
    const Vec3& p = element(points.base_position_m, i);
    element(out.time_s, i) = static_cast<float>(element(points.time_s, i));
    element(out.position_e_m, i) = static_cast<float>(p.x);
    element(out.position_n_m, i) = static_cast<float>(p.y);
    element(out.position_u_m, i) = static_cast<float>(p.z);
  }
  return true;
}

}  // namespace hoverslam
