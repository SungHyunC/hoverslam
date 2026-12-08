#include "hoverslam/flight_computer.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <span>

#include "hoverslam/command_sequence.hpp"
#include "hoverslam/config.hpp"
#include "hoverslam/estimator.hpp"
#include "hoverslam/event_queue.hpp"
#include "hoverslam/flight_mode_machine.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"

namespace hoverslam {
namespace {

using msgs::FlightMode;

/// Nominal cycle period, used for the first cycle and to bound dt on gaps.
constexpr double kNominalDtS = 0.01;
constexpr double kMaxDtS = 0.1;
/// Time added to the height-based descent-time estimate for the flare and touchdown.
constexpr double kDescentMarginS = 6.0;
/// Number of engine time constants after ignition before the pressure check applies.
constexpr double kSettleTimeConstants = 5.0;
/// Below this measured throttle the engine is not burning (the minimum running throttle is
/// 0.4; chamber-pressure noise is 0.0025 of full scale).
constexpr double kMinBurnThrottle = 0.1;
/// Touchdown assessment: sink rate and horizontal speed are tracked below this base height.
constexpr double kTouchdownZoneM = 1.0;
/// Tip-over: the GNSS antenna this far below its upright height on the pad, for
/// kTipOverFixes consecutive fixes (4 sigma of the averaged vertical GNSS noise), means the
/// vehicle is lying over by more than about 60 degrees.
constexpr double kTipOverMarginM = 2.5;
constexpr int kTipOverFixes = 3;

ModeTimings mode_timings(const FswConfig& c) noexcept {
  ModeTimings t;
  t.hover_capture_altitude_m = c.guidance.hover_capture_altitude_m;
  t.hover_capture_speed_mps = c.guidance.hover_capture_speed_mps;
  t.landed_settle_s = c.touchdown.landed_settle_s;
  return t;
}

}  // namespace

FlightComputer::FlightComputer(const VehicleConfig& vehicle, const FswConfig& config,
                               StateEstimator& estimator,
                               std::span<const SequenceEntry> sequence) noexcept
    : vehicle_(vehicle),
      config_(config),
      estimator_(&estimator),
      sequence_(sequence),
      modes_(mode_timings(config)),
      faults_(config.faults,
              vehicle.ignition_delay_s + (kSettleTimeConstants * vehicle.throttle_time_constant_s)),
      guidance_(config.guidance),
      touchdown_(config.touchdown),
      horizontal_(config.horizontal),
      vertical_(config.vertical, vehicle.g0_mps2, vehicle.max_thrust_n, vehicle.throttle_min,
                vehicle.throttle_max),
      attitude_(config.attitude, vehicle),
      mass_kg_(vehicle.wet_mass_kg()) {
  output_.mode = FlightMode::kBoot;
}

double FlightComputer::height_m() const noexcept {
  const NavState& nav = estimator_->state();
  // Height of the landing-gear base: CoM height minus the CoM offset along the body axis.
  return nav.position_m.z - (vehicle_.com_height_above_base_m * body_z_in_world(nav.attitude).z);
}

void FlightComputer::enqueue_uplink(const msgs::Command& cmd) noexcept {
  commands_.enqueue(cmd, msgs::CommandSource::kUplink, events_);
}

void FlightComputer::set_fault(msgs::FaultCode code, bool active, float value) noexcept {
  faults_.set(code, active, value, events_);
}

void FlightComputer::process_commands(std::uint64_t met_us, double met_s) noexcept {
  // Sequence entries go through the same queue and handler as uplink commands. Push them
  // one at a time so a long burst can never overflow the queue.
  for (auto due = sequence_.next_due(met_us); due.has_value(); due = sequence_.next_due(met_us)) {
    if (commands_.queued() == CommandHandler::kQueueCapacity) {
      commands_.process([&](const msgs::Command& c) { return modes_.execute(c, met_s, events_); },
                        events_);
    }
    commands_.enqueue(*due, msgs::CommandSource::kSequence, events_);
  }
  commands_.process([&](const msgs::Command& c) { return modes_.execute(c, met_s, events_); },
                    events_);
}

msgs::ActuatorCommand FlightComputer::step(const msgs::SensorFrame& frame,
                                           const msgs::PacketMeta& meta) noexcept {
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

  // 2. Estimation.
  const bool new_fix = frame.gnss_valid && frame.gnss_fix_count != last_fix_count_;
  if (frame.gnss_valid) {
    last_fix_count_ = frame.gnss_fix_count;
  }
  // Actuator model for the estimator, used while the IMU is out.
  estimator_->set_thrust_estimate(burning ? thrust_est_n_ : 0.0, mass_kg_);
  estimator_->update(frame, dt);
  const NavState& nav = estimator_->state();
  const double height = height_m();
  const double vz = nav.velocity_mps.z;

  // 3. Fault detection.
  FaultInputs fi;
  fi.dt_s = dt;
  fi.airborne = FlightModeMachine::is_airborne(modes_.mode());
  fi.climbing_or_hovering =
      modes_.mode() == FlightMode::kAscent || modes_.mode() == FlightMode::kHover;
  fi.imu_ok = frame.imu_valid && is_finite(Vec3::from(frame.imu_specific_force_mps2)) &&
              is_finite(Vec3::from(frame.imu_angular_rate_radps));
  fi.new_gnss_fix = new_fix;
  fi.altimeter_valid = frame.altimeter_valid;
  fi.height_m = height;
  fi.tilt_rad = tilt_angle(nav.attitude);
  fi.engine_on_cmd = output_.engine_on;
  fi.engine_on_time_s = engine_on_time_s_;
  fi.expected_throttle = expected_throttle_;
  fi.measured_throttle = measured_throttle;
  fi.propellant_kg = mass_kg_ - vehicle_.dry_mass_kg;
  const double hover_flow_kgps = mass_kg_ / vehicle_.isp_s;  // m g / (Isp g0) with g = g0
  fi.propellant_needed_kg =
      vehicle_.propellant_reserve_kg +
      (hover_flow_kgps *
       ((std::max(height, 0.0) / config_.guidance.descent_speed_mps) + kDescentMarginS));
  fi.overrun = static_cast<double>(timing_.last_us) > config_.executive.cycle_budget_s * 1e6;
  faults_.update(fi, events_);

  // 4. Mode transitions.
  const FlightMode before = modes_.mode();
  const bool descending = before == FlightMode::kDescent || before == FlightMode::kAbort ||
                          before == FlightMode::kTerminalDescent;
  const bool airborne = FlightModeMachine::is_airborne(before);

  // IMU lost in flight: from now on the gimbal stays centred (see control()).
  const bool imu_invalid = faults_.active(msgs::FaultCode::kImuInvalid);
  if (imu_invalid && !imu_degraded_ && airborne) {
    events_.info(msgs::InfoCode::kImuDegraded, msgs::Severity::kCritical,
                 static_cast<float>(height));
  }
  imu_degraded_ = imu_invalid && (airborne || imu_degraded_);

  // Touchdown assessment: an out-of-limits impact is never reported as LANDED. The vehicle
  // stays in ABORT with the engine off and a HARD_IMPACT event.
  track_impact(frame, new_fix, descending, height);
  bool touchdown = touchdown_.update(descending && !crashed_, height, vz);
  const bool fast_ground_contact = descending && height < config_.touchdown.height_m &&
                                   approach_vz_max_ > vehicle_.max_touchdown_speed_mps;
  const bool tipped_over = descending && tipped_fixes_ >= kTipOverFixes;
  if (!crashed_ &&
      (fast_ground_contact || tipped_over || (touchdown && !touchdown_in_limits(fi.tilt_rad)))) {
    crashed_ = true;
    touchdown = false;
    events_.info(msgs::InfoCode::kHardImpact, msgs::Severity::kCritical,
                 static_cast<float>(approach_vz_max_));
  }

  ModeConditions mc;
  mc.met_s = met_s;
  mc.height_m = height;
  mc.vertical_speed_mps = vz;
  mc.touchdown = touchdown;
  mc.abort_fault = faults_.abort_required() || crashed_;
  mc.propellant_low = faults_.active(msgs::FaultCode::kPropellantLow);
  modes_.update(mc, events_);

  const bool entered = modes_.transition_count() != seen_transitions_;
  seen_transitions_ = modes_.transition_count();
  const FlightMode mode = modes_.mode();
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
    }
    if (mode == FlightMode::kAscent) {
      vertical_.reset();
      attitude_.reset();
    }
    touchdown_.reset();
  }

  // 5. Guidance.
  guidance_out_ = guidance_.update(mode, entered, met_s - modes_.mode_entry_met_s(),
                                   modes_.target_altitude_m(), height, vz, nav.position_m, dt);

  // 6. Control.
  control(dt);

  // 7. Expected-thrust model for the chamber-pressure monitor.
  update_engine_model(dt);
  ++cycles_;
  return output_;
}

void FlightComputer::track_impact(const msgs::SensorFrame& frame, bool new_fix, bool descending,
                                  double height) noexcept {
  const NavState& nav = estimator_->state();
  if (!descending) {
    approach_vz_max_ = 0.0;
    approach_lateral_max_ = 0.0;
  } else if (height < kTouchdownZoneM) {
    approach_vz_max_ = std::max(approach_vz_max_, -nav.velocity_mps.z);
    approach_lateral_max_ =
        std::max(approach_lateral_max_, std::hypot(nav.velocity_mps.x, nav.velocity_mps.y));
  }
  // Tip-over from the raw GNSS antenna height, independent of the IMU and the estimator.
  if (new_fix && frame.gnss_valid) {
    const double upright_m = vehicle_.com_height_above_base_m + vehicle_.gnss_antenna_body_m.z;
    const double antenna_z = std::get<2>(frame.gnss_position_m);
    tipped_fixes_ =
        std::isfinite(antenna_z) && antenna_z < upright_m - kTipOverMarginM ? tipped_fixes_ + 1 : 0;
  }
}

bool FlightComputer::touchdown_in_limits(double tilt_rad) const noexcept {
  const bool speed_ok = approach_vz_max_ <= vehicle_.max_touchdown_speed_mps &&
                        approach_lateral_max_ <= vehicle_.max_touchdown_lateral_mps;
  // Without the IMU the tilt is not observable; the speeds and the GNSS tip-over check remain.
  const bool tilt_ok = imu_degraded_ || tilt_rad <= vehicle_.max_touchdown_tilt_rad;
  return speed_ok && tilt_ok && tipped_fixes_ < kTipOverFixes;
}

void FlightComputer::control(double dt) noexcept {
  output_.mode = modes_.mode();
  if (!guidance_out_.control_active || crashed_) {
    output_.engine_on = false;
    output_.throttle = 0.0;
    output_.gimbal_angle_cmd_rad = {0.0, 0.0};
    vertical_.reset();
    attitude_.reset();
    return;
  }
  const NavState& nav = estimator_->state();
  // Vertical channel: always flown. While the IMU is out the height and sink rate come from
  // the altimeter and GNSS (with the thrust model as the estimator's prediction input).
  const double cos_tilt = std::max(body_z_in_world(nav.attitude).z, 0.5);
  const VerticalOutput v = vertical_.update(
      guidance_out_.height_ref_m, guidance_out_.vz_ref_mps, guidance_out_.az_ref_mps2, height_m(),
      nav.velocity_mps.z, mass_kg_, cos_tilt, guidance_out_.integrate, dt);
  output_.engine_on = guidance_out_.engine_on;
  output_.throttle = v.throttle;

  if (!imu_degraded_ && nav.imu_outage_cycles > 0) {
    // Short dropout (below the IMU_INVALID persistence): centre the gimbal. The thrust then
    // passes through the CoM and makes no torque, so the vehicle keeps its attitude and rate.
    // Holding the last command instead would keep applying the torque the loop asked for
    // (0.1 s of a 0.2 deg command already leaves 0.003 rad/s of rate).
    output_.gimbal_angle_cmd_rad = {0.0, 0.0};
    attitude_.reset();
    return;
  }
  const Vec3 lateral =
      horizontal_.update(guidance_out_.hold_position_m, Vec3{}, nav.position_m, nav.velocity_mps);
  const Vec3 thrust_dir{lateral.x, lateral.y, vehicle_.g0_mps2 + v.accel_cmd_mps2};
  const AttitudeOutput a = attitude_.update(thrust_dir, nav.attitude, nav.body_rate_radps,
                                            thrust_est_n_, vehicle_.inertia_at(mass_kg_), dt);
  output_.gimbal_angle_cmd_rad = a.gimbal_rad;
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
  const NavState& nav = estimator_->state();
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
  // Stage-2 navigation and guidance fields (docs/icd.md section 7). The stage-1 estimator has
  // no covariance, bias states or measurement gating, so the sigmas, biases and counts stay at
  // their "not provided" value of zero and no plan exists (guidance_status NONE, pad 0).
  if (modes_.mode() == FlightMode::kBoot) {
    t.nav_status = msgs::NavStatus::kUninitialized;
  } else {
    t.nav_status = imu_degraded_ ? msgs::NavStatus::kDegraded : msgs::NavStatus::kNominal;
  }
  t.target_pad_id = 0;
  t.guidance_status = msgs::GuidanceStatus::kNone;
  t.predicted_touchdown_valid = false;
  return t;
}

}  // namespace hoverslam
