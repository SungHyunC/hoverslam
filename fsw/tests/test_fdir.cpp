// The stage-3 FDIR of the flight computer with measurement management on (docs/fdir.md
// sections 3.6 and 3.7, FDIR-6, FDIR-8, FDIR-9): launch readiness, the management events and
// SensorHealth, the DISAGREE faults, SENSOR_REDUNDANCY_LOW and the divert abandoned on it.
//
// The plant gives units B and C unit A's sample (as the stage-3 sim stub did); each test
// injects its unit fault into the frame.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "hoverslam/config.hpp"
#include "hoverslam/fault_monitor.hpp"
#include "hoverslam/flight_computer.hpp"
#include "hoverslam/guidance/land_at.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/nav/management.hpp"
#include "hoverslam/nav/nav_filter.hpp"
#include "support/plant.hpp"
#include "support/repo_config.hpp"

namespace hoverslam {
namespace {

using msgs::FaultCode;
using msgs::FlightMode;
using msgs::NackReason;
using testing::Plant;
using testing::PlantOptions;

constexpr std::uint8_t kTargetPad = 2;  // TP-1 of config/site.toml

msgs::Command command(std::uint32_t seq, msgs::CommandOpcode op) {
  msgs::Command c{};
  c.cmd_seq = seq;
  c.opcode = op;
  return c;
}

msgs::Command launch(std::uint32_t seq) {
  msgs::Command c = command(seq, msgs::CommandOpcode::kLaunch);
  c.target_altitude_m = 20.0F;
  c.hover_duration_s = 60.0F;
  return c;
}

msgs::Command land_at(std::uint32_t seq) {
  msgs::Command c = command(seq, msgs::CommandOpcode::kLandAt);
  c.pad_id = kTargetPad;
  return c;
}

using FrameFault = std::function<void(msgs::SensorFrame&)>;

/// A flight computer with measurement management on (or off) and the plant, on the heap.
struct Rig {
  VehicleConfig vehicle = testing::repo_vehicle();
  FswConfig config = testing::repo_fsw_config();
  std::vector<SequenceEntry> sequence;  ///< Outlives fc, which reads it.
  std::unique_ptr<Plant> plant;
  std::unique_ptr<FlightComputer> fc;
  msgs::SensorFrame frame{};
  std::vector<msgs::TelemetryEvent> events;
  std::uint32_t seq = 0;
  FrameFault fault;  ///< Applied to every frame before fsw steps on it.
  msgs::ActuatorCommand last_cmd{};  ///< fsw's command of the last cycle.

  explicit Rig(bool managed = true, std::vector<SequenceEntry> entries = {},
               const std::function<void(FswConfig&)>& tune = {},
               const std::function<void(PlantOptions&)>& plant_tune = {},
               const std::function<void(VehicleConfig&)>& vehicle_tune = {})
      : sequence(std::move(entries)) {
    if (vehicle_tune) {
      vehicle_tune(vehicle);
    }
    if (tune) {
      tune(config);
    }
    PlantOptions options;
    options.noise = true;
    if (plant_tune) {
      plant_tune(options);
    }
    plant = std::make_unique<Plant>(vehicle, options);
    nav::Params p = testing::repo_nav_params(vehicle);
    p.management.enabled = managed;
    fc = std::make_unique<FlightComputer>(vehicle, config, p, sequence, testing::repo_site());
    frame = plant->sense();
  }

  [[nodiscard]] double t() const { return plant->time_s(); }

  void cycle() {
    if (fault) {
      fault(frame);
    }
    const msgs::ActuatorCommand cmd = fc->step(frame, plant->meta());
    last_cmd = cmd;
    while (const std::optional<msgs::TelemetryEvent> e = fc->events().pop()) {
      events.push_back(*e);
    }
    plant->advance(cmd);
    frame = plant->sense();
  }

  /// Runs until `done` or `limit_s` seconds; false on the limit.
  bool run_until(const std::function<bool()>& done, double limit_s) {
    const double until = t() + limit_s;
    while (!done()) {
      if (t() >= until) {
        return false;
      }
      cycle();
    }
    return true;
  }

  void run_for(double s) {
    const double until = t() + s;
    run_until([&] { return t() >= until - 1e-9; }, s + 1.0);
  }

  msgs::TelemetryEvent send(const msgs::Command& c) {
    const std::size_t before = events.size();
    fc->enqueue_uplink(c);
    cycle();
    for (std::size_t i = before; i < events.size(); ++i) {
      const msgs::TelemetryEvent& e = events[i];
      if ((e.kind == msgs::EventKind::kCmdAck || e.kind == msgs::EventKind::kCmdNack) &&
          e.cmd_seq == c.cmd_seq) {
        return e;
      }
    }
    ADD_FAILURE() << "no ack or nack for cmd_seq " << c.cmd_seq;
    return {};
  }

  [[nodiscard]] bool nominal() const { return fc->nav_status() == msgs::NavStatus::kNominal; }
  [[nodiscard]] bool calibrated() const {
    return fc->estimator().management().gnss_calibrated;
  }

  /// ARM, wait for NOMINAL and (management on) the calibration, LAUNCH to 20 m, then
  /// `hover_s` in HOVER.
  void climb_and_hover(double hover_s = 3.0) {
    run_for(1.0);
    ASSERT_EQ(send(command(++seq, msgs::CommandOpcode::kArm)).kind, msgs::EventKind::kCmdAck);
    ASSERT_TRUE(run_until(
        [&] { return nominal() && (calibrated() || !fc->estimator().managed()); }, 30.0));
    ASSERT_EQ(send(launch(++seq)).kind, msgs::EventKind::kCmdAck);
    ASSERT_TRUE(run_until([&] { return fc->mode() == FlightMode::kHover; }, 30.0));
    run_for(hover_s);
  }

  [[nodiscard]] std::vector<msgs::TelemetryEvent> infos(msgs::InfoCode code) const {
    std::vector<msgs::TelemetryEvent> out;
    std::copy_if(events.begin(), events.end(), std::back_inserter(out),
                 [&](const msgs::TelemetryEvent& e) {
                   return e.kind == msgs::EventKind::kInfo && e.code == code;
                 });
    return out;
  }

  [[nodiscard]] std::vector<msgs::TelemetryEvent> raised(FaultCode code) const {
    std::vector<msgs::TelemetryEvent> out;
    std::copy_if(events.begin(), events.end(), std::back_inserter(out),
                 [&](const msgs::TelemetryEvent& e) {
                   return e.kind == msgs::EventKind::kFaultRaised && e.fault == code;
                 });
    return out;
  }

  /// Every fault 11 to 18 ever raised.
  [[nodiscard]] int stage3_faults_raised() const {
    return static_cast<int>(std::count_if(events.begin(), events.end(), [](const auto& e) {
      return e.kind == msgs::EventKind::kFaultRaised && static_cast<int>(e.fault) >= 11;
    }));
  }

  /// Flies on to touchdown; true if LANDED with no HARD_IMPACT.
  bool lands(double limit_s = 120.0) {
    const bool landed = run_until([&] { return fc->mode() == FlightMode::kLanded; }, limit_s);
    return landed && infos(msgs::InfoCode::kHardImpact).empty() && plant->touched_down();
  }
};

[[nodiscard]] double off_pad_m(const Rig& rig, std::uint8_t pad_id) {
  const SiteConfig site = testing::repo_site();  // outlives the pad it hands out
  const Pad* pad = site.pad(pad_id);
  return std::hypot(rig.plant->position().x - pad->position_m.x,
                    rig.plant->position().y - pad->position_m.y);
}

[[nodiscard]] std::uint32_t isolated_value(msgs::IsolationReason reason, nav::SensorKind kind,
                                           std::size_t unit) {
  return (static_cast<std::uint32_t>(reason) * 100U) + (static_cast<std::uint32_t>(kind) * 10U) +
         static_cast<std::uint32_t>(unit);
}

// --- Launch readiness (FDIR-9, docs/fdir.md section 3.7) -----------------------------------

TEST(Readiness, LaunchWaitsForTheGnssCalibration) {
  Rig rig;
  rig.run_for(0.5);
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kArm)).kind,
            msgs::EventKind::kCmdAck);
  ASSERT_TRUE(rig.run_until([&] { return rig.nominal(); }, 30.0));
  // The calibration needs 20 stationary epochs after the filter has aligned.
  ASSERT_FALSE(rig.calibrated());
  const msgs::TelemetryEvent early = rig.send(launch(++rig.seq));
  EXPECT_EQ(early.nack_reason, NackReason::kSensorsNotReady);
  EXPECT_EQ(static_cast<int>(early.value), kNotReadyCalibration);
  EXPECT_EQ(rig.fc->mode(), FlightMode::kArmed);
  ASSERT_TRUE(rig.run_until([&] { return rig.calibrated(); }, 10.0));
  const auto calibrated = rig.infos(msgs::InfoCode::kGnssCalibrated);
  ASSERT_EQ(calibrated.size(), 1U);
  EXPECT_EQ(calibrated[0].severity, msgs::Severity::kInfo);
  // The plant's receivers carry unit A's sample: the calibration takes out the antennas'
  // lever arms (B and C 0.4 m off the axis, 0.2 m lower), well inside its limits.
  EXPECT_LT(calibrated[0].value, 0.5F);
  EXPECT_TRUE(rig.fc->sensor_health().gnss_calibrated);
  EXPECT_EQ(rig.send(launch(++rig.seq)).kind, msgs::EventKind::kCmdAck);
  EXPECT_EQ(rig.fc->mode(), FlightMode::kAscent);
  EXPECT_EQ(rig.stage3_faults_raised(), 0);
}

// Receiver B 3 m east of unit A's sample from power-on. Referred to antenna A, B reads 2.6 m
// east of A and 2.4 m east of C (the plant gives B and C antenna A's position, so their lever
// arms come out as -0.4 m and +0.2 m east): inside the cross-comparison threshold (3 m),
// beyond the calibration limit (2 m). The calibration isolates it (CALIBRATION), and LAUNCH
// is refused with the first failed check: the GNSS set is not TRIPLEX.
TEST(Readiness, AReceiverIsolatedByTheCalibrationRefusesLaunch) {
  Rig rig;
  rig.fault = [](msgs::SensorFrame& f) { f.gnss_position_m.at(3) += 3.0; };
  rig.run_for(0.5);
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kArm)).kind,
            msgs::EventKind::kCmdAck);
  ASSERT_TRUE(rig.run_until([&] { return rig.nominal() && rig.calibrated(); }, 30.0));
  const auto isolated = rig.infos(msgs::InfoCode::kSensorIsolated);
  ASSERT_EQ(isolated.size(), 1U);
  EXPECT_EQ(isolated[0].severity, msgs::Severity::kWarning);
  EXPECT_EQ(static_cast<std::uint32_t>(isolated[0].value),
            isolated_value(msgs::IsolationReason::kCalibration, nav::SensorKind::kGnss, 1));
  // GNSS_CALIBRATED first, in the same cycle (docs/nav.md section 12.5).
  const auto calibrated = rig.infos(msgs::InfoCode::kGnssCalibrated);
  ASSERT_EQ(calibrated.size(), 1U);
  EXPECT_LT(calibrated[0].event_id, isolated[0].event_id);
  EXPECT_GT(calibrated[0].value, 2.0F);  // B's east offset from the median
  const msgs::SensorHealth h = rig.fc->sensor_health();
  EXPECT_EQ(h.gnss_isolation.at(1), msgs::IsolationReason::kCalibration);
  EXPECT_EQ(h.gnss_health.at(1), msgs::UnitHealth::kIsolated);
  EXPECT_EQ(h.set_status.at(kGnssKind), msgs::SensorSetStatus::kDuplex);
  // Two receivers left is not SENSOR_REDUNDANCY_LOW: the refusal is SENSORS_NOT_READY.
  EXPECT_FALSE(rig.fc->faults().active(FaultCode::kSensorRedundancyLow));
  const msgs::TelemetryEvent e = rig.send(launch(++rig.seq));
  EXPECT_EQ(e.nack_reason, NackReason::kSensorsNotReady);
  EXPECT_EQ(static_cast<int>(e.value), kNotReadyRedundancy);
  EXPECT_EQ(rig.fc->mode(), FlightMode::kArmed);
}

// S9 (docs/fdir.md section 6.1) with the sequence: receiver B 4 m east from power-on is
// isolated on the pad (beyond the cross-comparison threshold, before the calibration can
// complete). The sequence's LAUNCH (wait_nav_nominal) does not wait for a calibration that
// can no longer complete: it runs and is refused SENSORS_NOT_READY, value 1.
TEST(Readiness, TheSequencedLaunchIsRefusedNotWaitedFor) {
  Rig rig(true, testing::hover_demo_sequence());
  rig.fault = [](msgs::SensorFrame& f) { f.gnss_position_m.at(3) += 4.0; };
  ASSERT_TRUE(rig.run_until(
      [&] {
        return std::ranges::any_of(rig.events, [](const msgs::TelemetryEvent& e) {
          return e.kind == msgs::EventKind::kCmdNack || (e.kind == msgs::EventKind::kCmdAck &&
                                                         e.cmd_opcode ==
                                                             msgs::CommandOpcode::kLaunch);
        });
      },
      30.0));
  const auto nack = std::ranges::find_if(
      rig.events, [](const msgs::TelemetryEvent& e) { return e.kind == msgs::EventKind::kCmdNack; });
  ASSERT_NE(nack, rig.events.end());
  EXPECT_EQ(nack->cmd_opcode, msgs::CommandOpcode::kLaunch);
  EXPECT_EQ(nack->cmd_source, msgs::CommandSource::kSequence);
  EXPECT_EQ(nack->nack_reason, NackReason::kSensorsNotReady);
  EXPECT_EQ(static_cast<int>(nack->value), kNotReadyRedundancy);
  EXPECT_EQ(rig.fc->sensor_health().gnss_health.at(1), msgs::UnitHealth::kIsolated);
  EXPECT_NE(rig.fc->mode(), FlightMode::kAscent);
}

// Readiness is checked only with management on (docs/fdir.md section 3.7): the stage-2 LAUNCH
// goes once the filter is NOMINAL, and SensorHealth reads NOT_MANAGED.
TEST(Readiness, ManagementOffSkipsTheChecks) {
  Rig rig(false);
  rig.fault = [](msgs::SensorFrame& f) { f.gnss_position_m.at(3) += 4.0; };  // unit B: unread
  rig.run_for(0.5);
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kArm)).kind,
            msgs::EventKind::kCmdAck);
  ASSERT_TRUE(rig.run_until([&] { return rig.nominal(); }, 30.0));
  EXPECT_EQ(rig.send(launch(++rig.seq)).kind, msgs::EventKind::kCmdAck);
  const msgs::SensorHealth h = rig.fc->sensor_health();
  EXPECT_FALSE(h.management_enabled);
  EXPECT_EQ(h.set_status, (std::array<msgs::SensorSetStatus, 3>{}));
  EXPECT_FALSE(h.gnss_calibrated);
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kGnssCalibrated).empty());
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kSensorIsolated).empty());
}

// One receiver left on the pad: SENSOR_REDUNDANCY_LOW, which refuses LAUNCH with
// FAULT_ACTIVE before the readiness checks (docs/icd.md section 7.1, order).
TEST(Readiness, OneReceiverLeftOnThePadIsRedundancyLow) {
  Rig rig;
  rig.run_for(0.5);
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kArm)).kind,
            msgs::EventKind::kCmdAck);
  ASSERT_TRUE(rig.run_until([&] { return rig.nominal() && rig.calibrated(); }, 30.0));
  rig.fault = [](msgs::SensorFrame& f) {
    f.gnss_valid.at(1) = false;
    f.gnss_valid.at(2) = false;
  };
  ASSERT_TRUE(rig.run_until(
      [&] { return rig.fc->faults().active(FaultCode::kSensorRedundancyLow); }, 2.0));
  const auto low = rig.raised(FaultCode::kSensorRedundancyLow);
  ASSERT_EQ(low.size(), 1U);
  EXPECT_EQ(low[0].severity, msgs::Severity::kWarning);
  EXPECT_EQ(static_cast<int>(low[0].value), static_cast<int>(msgs::SensorSetStatus::kSimplex));
  const msgs::TelemetryEvent e = rig.send(launch(++rig.seq));
  EXPECT_EQ(e.nack_reason, NackReason::kFaultActive);
  EXPECT_NE(static_cast<std::uint32_t>(e.value) & fault_bit(FaultCode::kSensorRedundancyLow), 0U);
  // The receivers come back: usable again after a window, and the fault clears.
  rig.fault = {};
  ASSERT_TRUE(rig.run_until(
      [&] { return !rig.fc->faults().active(FaultCode::kSensorRedundancyLow); }, 3.0));
  EXPECT_EQ(rig.send(launch(++rig.seq)).kind, msgs::EventKind::kCmdAck);
}

// --- SensorHealth (FDIR-6, docs/icd.md section 7) --------------------------------------------

TEST(SensorHealthValues, AreTheManagementRecordFieldForField) {
  Rig rig;
  // Receiver C 15 m off from 1 s after alignment (S5 on the pad): isolated by cross-comparison.
  rig.run_for(0.5);
  ASSERT_TRUE(rig.run_until([&] { return rig.nominal() && rig.calibrated(); }, 30.0));
  rig.fault = [](msgs::SensorFrame& f) { f.gnss_position_m.at(6) += 15.0; };
  ASSERT_TRUE(rig.run_until(
      [&] {
        return rig.fc->estimator().management().isolation.at(kGnssKind).at(2) !=
               msgs::IsolationReason::kNone;
      },
      2.0));
  rig.run_for(0.33);
  const nav::ManagementRecord& m = rig.fc->estimator().management();
  const msgs::SensorHealth h = rig.fc->sensor_health();
  EXPECT_TRUE(h.management_enabled);
  EXPECT_EQ(h.set_status, m.set_status);
  EXPECT_EQ(h.imu_health, m.health.at(kImuKind));
  EXPECT_EQ(h.gnss_health, m.health.at(kGnssKind));
  EXPECT_EQ(h.altimeter_health, m.health.at(kAltimeterKind));
  EXPECT_EQ(h.imu_isolation, m.isolation.at(kImuKind));
  EXPECT_EQ(h.gnss_isolation, m.isolation.at(kGnssKind));
  EXPECT_EQ(h.altimeter_isolation, m.isolation.at(kAltimeterKind));
  for (std::size_t kind = 0; kind < 3; ++kind) {
    const std::array<float, 3>& stat = kind == kImuKind    ? h.imu_test_statistic
                                       : kind == kGnssKind ? h.gnss_test_statistic
                                                           : h.altimeter_test_statistic;
    const std::array<std::uint32_t, 3>& excluded = kind == kImuKind    ? h.imu_excluded
                                                   : kind == kGnssKind ? h.gnss_excluded
                                                                       : h.altimeter_excluded;
    for (std::size_t u = 0; u < 3; ++u) {
      EXPECT_EQ(stat.at(u), static_cast<float>(m.statistic.at(kind).at(u)));
      EXPECT_EQ(excluded.at(u), m.excluded.at(kind).at(u));
    }
  }
  EXPECT_EQ(h.gnss_calibrated, m.gnss_calibrated);
  for (std::size_t u = 0; u < 3; ++u) {
    for (std::size_t i = 0; i < 3; ++i) {
      EXPECT_EQ(h.gnss_calibration_m.at((3 * u) + i),
                static_cast<float>(m.gnss_calibration_m.at(u).at(i)));
    }
  }
  EXPECT_EQ(h.monitor_flags, m.monitor_flags);
  EXPECT_EQ(h.gnss_isolation.at(2), msgs::IsolationReason::kCrossCompare);
  EXPECT_EQ(h.set_status.at(kGnssKind), msgs::SensorSetStatus::kDuplex);
  EXPECT_EQ(rig.infos(msgs::InfoCode::kSensorIsolated).size(), 1U);
  EXPECT_EQ(static_cast<std::uint32_t>(rig.infos(msgs::InfoCode::kSensorIsolated)[0].value),
            isolated_value(msgs::IsolationReason::kCrossCompare, nav::SensorKind::kGnss, 2));
}

/// Every SensorHealth field that management fills against the record of the last frame.
void expect_health_is_the_record(const Rig& rig) {
  const nav::ManagementRecord& m = rig.fc->estimator().management();
  const msgs::SensorHealth h = rig.fc->sensor_health();
  EXPECT_EQ(h.set_status, m.set_status);
  EXPECT_EQ(h.imu_excluded, m.excluded.at(kImuKind));
  EXPECT_EQ(h.gnss_excluded, m.excluded.at(kGnssKind));
  EXPECT_EQ(h.altimeter_excluded, m.excluded.at(kAltimeterKind));
  EXPECT_EQ(h.monitor_flags, m.monitor_flags);
}

// The excluded counts and the monitor flags, both non-zero: receiver A without a fix for 1 s
// in HOVER (excluded from its epochs), then a common 1.5 m east step of all three receivers,
// which passes every cross-comparison and sets the GNSS innovation monitor (bit 2).
TEST(SensorHealthValues, CarryTheExcludedCountsAndTheMonitorFlags) {
  Rig rig;
  rig.climb_and_hover(1.0);
  rig.fault = [](msgs::SensorFrame& f) { f.gnss_valid.at(0) = false; };
  rig.run_for(1.0);
  rig.fault = [](msgs::SensorFrame& f) {
    for (std::size_t u = 0; u < 3; ++u) {
      f.gnss_position_m.at(3 * u) += 1.5;
    }
  };
  ASSERT_TRUE(
      rig.run_until([&] { return rig.fc->estimator().management().monitor_flags != 0U; }, 5.0));
  const msgs::SensorHealth h = rig.fc->sensor_health();
  EXPECT_GT(h.gnss_excluded.at(0), 5U);
  EXPECT_EQ(h.gnss_excluded.at(1), 0U);
  EXPECT_NE(h.monitor_flags, 0U);
  expect_health_is_the_record(rig);
}

// --- Faults in flight ----------------------------------------------------------------------

// FDIR-4 at the flight computer: a fault-free managed LAND_AT flight lands on the target pad,
// isolates nothing and raises no stage-3 fault.
TEST(Fdir, AFaultFreeManagedLandAtRaisesNothing) {
  Rig rig;
  rig.climb_and_hover();
  ASSERT_EQ(rig.send(land_at(++rig.seq)).kind, msgs::EventKind::kCmdAck);
  EXPECT_TRUE(rig.lands());
  EXPECT_LT(off_pad_m(rig, kTargetPad), 1.0);
  EXPECT_EQ(rig.stage3_faults_raised(), 0);
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kSensorIsolated).empty());
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kDivertAbandoned).empty());
  EXPECT_EQ(rig.infos(msgs::InfoCode::kGnssCalibrated).size(), 1U);
}

// S5 in HOVER, then LAND_AT (docs/fdir.md section 6.1): receiver C 15 m off is isolated by
// cross-comparison; two receivers are no redundancy loss, and the divert lands on target.
TEST(Fdir, AReceiverIsolatedInHoverLeavesTheDivertOnTarget) {
  Rig rig;
  rig.climb_and_hover(2.0);
  rig.fault = [](msgs::SensorFrame& f) {
    f.gnss_position_m.at(6) += 15.0;
    f.gnss_position_m.at(8) += 8.0;
  };
  rig.run_for(2.0);
  ASSERT_EQ(rig.infos(msgs::InfoCode::kSensorIsolated).size(), 1U);
  ASSERT_EQ(rig.send(land_at(++rig.seq)).kind, msgs::EventKind::kCmdAck);
  EXPECT_TRUE(rig.lands());
  EXPECT_LT(off_pad_m(rig, kTargetPad), 1.0);
  EXPECT_EQ(rig.stage3_faults_raised(), 0);
}

// FDIR-8: receivers B and C lost in DIVERT leave one usable: SENSOR_REDUNDANCY_LOW, and the
// divert is abandoned with reason 6; the vehicle lands where it is.
TEST(Fdir, OneReceiverLeftInDivertAbandonsIt) {
  Rig rig;
  rig.climb_and_hover();
  ASSERT_EQ(rig.send(land_at(++rig.seq)).kind, msgs::EventKind::kCmdAck);
  rig.run_for(3.0);
  ASSERT_EQ(rig.fc->mode(), FlightMode::kDivert);
  rig.fault = [](msgs::SensorFrame& f) {
    f.gnss_valid.at(1) = false;
    f.gnss_valid.at(2) = false;
  };
  ASSERT_TRUE(rig.run_until([&] { return rig.fc->mode() != FlightMode::kDivert; }, 2.0));
  EXPECT_EQ(rig.fc->mode(), FlightMode::kDescent);
  ASSERT_EQ(rig.raised(FaultCode::kSensorRedundancyLow).size(), 1U);
  const auto abandoned = rig.infos(msgs::InfoCode::kDivertAbandoned);
  ASSERT_EQ(abandoned.size(), 1U);
  EXPECT_EQ(static_cast<int>(abandoned[0].value),
            static_cast<int>(guidance::AbandonReason::kSensorRedundancy));
  EXPECT_FALSE(rig.fc->faults().abort_required());
  EXPECT_TRUE(rig.lands());
}

// FDIR-8: one altimeter left in DIVERT is SENSOR_REDUNDANCY_LOW too, but the divert goes on
// (the terminal descent has the legs) and lands on the target pad.
TEST(Fdir, OneAltimeterLeftInDivertContinues) {
  Rig rig;
  rig.climb_and_hover();
  ASSERT_EQ(rig.send(land_at(++rig.seq)).kind, msgs::EventKind::kCmdAck);
  rig.run_for(3.0);
  ASSERT_EQ(rig.fc->mode(), FlightMode::kDivert);
  rig.fault = [](msgs::SensorFrame& f) {
    f.altimeter_valid.at(0) = false;
    f.altimeter_valid.at(2) = false;
  };
  EXPECT_TRUE(rig.lands());
  ASSERT_EQ(rig.raised(FaultCode::kSensorRedundancyLow).size(), 1U);
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kDivertAbandoned).empty());
  EXPECT_LT(off_pad_m(rig, kTargetPad), 1.0);
}

// FDIR-8: IMUs B and C lost in DIVERT leave one usable: the divert is abandoned with reason 6,
// as for the receivers.
TEST(Fdir, OneImuLeftInDivertAbandonsIt) {
  Rig rig;
  rig.climb_and_hover();
  ASSERT_EQ(rig.send(land_at(++rig.seq)).kind, msgs::EventKind::kCmdAck);
  rig.run_for(3.0);
  ASSERT_EQ(rig.fc->mode(), FlightMode::kDivert);
  rig.fault = [](msgs::SensorFrame& f) {
    f.imu_valid.at(1) = false;
    f.imu_valid.at(2) = false;
  };
  ASSERT_TRUE(rig.run_until([&] { return rig.fc->mode() != FlightMode::kDivert; }, 2.0));
  EXPECT_EQ(rig.fc->mode(), FlightMode::kDescent);
  const auto low = rig.raised(FaultCode::kSensorRedundancyLow);
  ASSERT_EQ(low.size(), 1U);
  EXPECT_EQ(static_cast<int>(low[0].value), static_cast<int>(msgs::SensorSetStatus::kSimplex));
  const auto abandoned = rig.infos(msgs::InfoCode::kDivertAbandoned);
  ASSERT_EQ(abandoned.size(), 1U);
  EXPECT_EQ(static_cast<int>(abandoned[0].value),
            static_cast<int>(guidance::AbandonReason::kSensorRedundancy));
  EXPECT_TRUE(rig.raised(FaultCode::kImuInvalid).empty());
  EXPECT_TRUE(rig.lands());
}

/// The altimeter check height lowered to 10 m, so that a 20 m hover is above it.
void check_below_10_m(FswConfig& c) { c.faults.altimeter_check_below_m = 10.0; }

// The altimeter check height gates the altimeters' redundancy only (docs/fdir.md section
// 3.6): above it two altimeters lost are no SENSOR_REDUNDANCY_LOW; below it, on the way down,
// they are.
TEST(Fdir, TheAltimetersCountOnlyBelowTheirCheckHeight) {
  Rig rig(true, {}, check_below_10_m);
  rig.climb_and_hover(1.0);
  rig.fault = [](msgs::SensorFrame& f) {
    f.altimeter_valid.at(1) = false;
    f.altimeter_valid.at(2) = false;
  };
  rig.run_for(2.0);
  ASSERT_EQ(rig.fc->estimator().management().set_status.at(kAltimeterKind),
            msgs::SensorSetStatus::kSimplex);
  EXPECT_FALSE(rig.fc->faults().active(FaultCode::kSensorRedundancyLow));
  ASSERT_EQ(rig.send(land_at(++rig.seq)).kind, msgs::EventKind::kCmdAck);
  ASSERT_TRUE(rig.run_until(
      [&] { return rig.fc->faults().active(FaultCode::kSensorRedundancyLow); }, 60.0));
  EXPECT_LT(rig.fc->height_m(), 10.0);
  EXPECT_TRUE(rig.lands());
}

// The IMUs and the receivers count at every height: two receivers lost above the altimeter
// check height are SENSOR_REDUNDANCY_LOW.
TEST(Fdir, TheReceiversCountAboveTheAltimeterCheckHeight) {
  Rig rig(true, {}, check_below_10_m);
  rig.climb_and_hover(1.0);
  rig.fault = [](msgs::SensorFrame& f) {
    f.gnss_valid.at(1) = false;
    f.gnss_valid.at(2) = false;
  };
  ASSERT_TRUE(rig.run_until(
      [&] { return rig.fc->faults().active(FaultCode::kSensorRedundancyLow); }, 2.0));
  EXPECT_GT(rig.fc->height_m(), 10.0);
}

// NAV_MONITOR_CHANGE is a WARNING when a flag sets and INFO when the flags clear (docs/icd.md
// section 7.1). A common 1.5 m east step of every receiver in HOVER sets the GNSS innovation
// monitor and clears it once the filter has taken the step; NAV_MONITOR follows the flags and
// clears 0.5 s after them.
TEST(Fdir, NavMonitorChangeWarnsOnSetAndInformsOnClear) {
  Rig rig;
  rig.climb_and_hover(1.0);
  rig.fault = [](msgs::SensorFrame& f) {
    for (std::size_t u = 0; u < 3; ++u) {
      f.gnss_position_m.at(3 * u) += 1.5;
    }
  };
  ASSERT_TRUE(rig.run_until([&] { return rig.fc->faults().active(FaultCode::kNavMonitor); }, 5.0));
  ASSERT_TRUE(
      rig.run_until([&] { return rig.fc->estimator().management().monitor_flags == 0U; }, 10.0));
  const double cleared = rig.t();
  ASSERT_TRUE(
      rig.run_until([&] { return !rig.fc->faults().active(FaultCode::kNavMonitor); }, 2.0));
  EXPECT_NEAR(rig.t() - cleared, 0.5, 0.02);
  const auto changes = rig.infos(msgs::InfoCode::kNavMonitorChange);
  ASSERT_EQ(changes.size(), 2U);
  EXPECT_NE(changes[0].value, 0.0F);
  EXPECT_EQ(changes[0].severity, msgs::Severity::kWarning);
  EXPECT_EQ(changes[1].value, 0.0F);
  EXPECT_EQ(changes[1].severity, msgs::Severity::kInfo);
  EXPECT_EQ(rig.fc->mode(), FlightMode::kHover);
}

// S14 in HOVER (docs/fdir.md section 6.1): IMU C is isolated on a gyro bias, then IMU B takes
// an accelerometer bias. Two IMUs disagree and nothing can tell which: IMU_DISAGREE, an
// abort-class fault, within about 60 ms; the abort lands.
TEST(Fdir, TwoImusDisagreeingAbort) {
  Rig rig;
  rig.climb_and_hover(1.0);
  rig.fault = [](msgs::SensorFrame& f) { f.imu_angular_rate_radps.at(6) += 0.05; };
  ASSERT_TRUE(rig.run_until(
      [&] {
        return rig.fc->estimator().management().set_status.at(kImuKind) ==
               msgs::SensorSetStatus::kDuplex;
      },
      1.0));
  rig.run_for(1.0);
  const double onset = rig.t();
  rig.fault = [](msgs::SensorFrame& f) {
    f.imu_angular_rate_radps.at(6) += 0.05;
    f.imu_specific_force_mps2.at(3) += 0.5;
  };
  ASSERT_TRUE(
      rig.run_until([&] { return rig.fc->faults().active(FaultCode::kImuDisagree); }, 1.0));
  EXPECT_LT(rig.t() - onset, 0.2);
  const auto disagree = rig.raised(FaultCode::kImuDisagree);
  ASSERT_EQ(disagree.size(), 1U);
  EXPECT_EQ(disagree[0].severity, msgs::Severity::kCritical);
  EXPECT_GT(disagree[0].value, 1.0F);  // the pair's statistic, beyond its threshold
  EXPECT_TRUE(rig.fc->faults().abort_required());
  rig.cycle();
  EXPECT_EQ(rig.fc->mode(), FlightMode::kAbort);
  EXPECT_TRUE(rig.lands());
}

// Two receivers left and disagreeing with the filter unable to decide is GNSS_DISAGREE, an
// abort (docs/fdir.md section 3.6). A common offset of B and C after A's isolation cannot be
// decided either way: the filter follows neither. The fault waits the tie-break's decision
// time (0.7 s of DUPLEX_DISAGREE, FDIR-7) and comes before GNSS_LOST on the fused frame.
TEST(Fdir, TwoReceiversDisagreeingAbort) {
  Rig rig;
  rig.climb_and_hover(1.0);
  rig.fault = [](msgs::SensorFrame& f) { f.gnss_position_m.at(0) += 15.0; };
  ASSERT_TRUE(rig.run_until(
      [&] {
        return rig.fc->estimator().management().set_status.at(kGnssKind) ==
               msgs::SensorSetStatus::kDuplex;
      },
      2.0));
  rig.run_for(1.0);
  // B and C split symmetrically about the truth: each 2 m off the filter, 4 m apart.
  rig.fault = [](msgs::SensorFrame& f) {
    f.gnss_position_m.at(0) += 15.0;
    f.gnss_position_m.at(3) += 2.0;
    f.gnss_position_m.at(6) -= 2.0;
  };
  ASSERT_TRUE(rig.run_until(
      [&] {
        return rig.fc->estimator().management().set_status.at(kGnssKind) ==
               msgs::SensorSetStatus::kDuplexDisagree;
      },
      3.0));
  const double onset = rig.t();
  ASSERT_TRUE(rig.run_until(
      [&] {
        EXPECT_EQ(rig.fc->estimator().management().set_status.at(kGnssKind),
                  msgs::SensorSetStatus::kDuplexDisagree);
        return rig.fc->faults().active(FaultCode::kGnssDisagree);
      },
      3.0));
  // Raised on the 70th or 71st frame of DUPLEX_DISAGREE (the persistence sums 0.01 s steps).
  EXPECT_GE(rig.t() - onset, 0.68);
  EXPECT_LE(rig.t() - onset, 0.71);
  EXPECT_FALSE(rig.fc->faults().active(FaultCode::kGnssLost));
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kSensorIsolated).size() == 1U);
  EXPECT_EQ(rig.raised(FaultCode::kGnssDisagree).at(0).severity, msgs::Severity::kCritical);
  EXPECT_EQ(rig.fc->sensor_health().set_status.at(kGnssKind),
            msgs::SensorSetStatus::kDuplexDisagree);
  rig.cycle();
  EXPECT_EQ(rig.fc->mode(), FlightMode::kAbort);
  EXPECT_TRUE(rig.lands());
}


// --- The tie-break decides before the DISAGREE faults (FDIR-7) -----------------------------

/// Receiver C 15 m off: isolated by cross-comparison, two receivers left.
void receiver_c_off(msgs::SensorFrame& f) { f.gnss_position_m.at(6) += 15.0; }

/// Flies until LANDED or `limit_s`, recording every mode it passes through.
std::vector<FlightMode> fly_recording_modes(Rig& rig, double limit_s = 120.0) {
  std::vector<FlightMode> modes{rig.fc->mode()};
  rig.run_until(
      [&] {
        if (modes.back() != rig.fc->mode()) {
          modes.push_back(rig.fc->mode());
        }
        return rig.fc->mode() == FlightMode::kLanded;
      },
      limit_s);
  return modes;
}

/// The second fault on receiver B, from `t0`: a 6 m east step, or a 0.5 m/s east ramp.
FrameFault receiver_b_fault(const Rig& rig, bool ramp) {
  const double t0 = rig.t();
  return [&rig, t0, ramp](msgs::SensorFrame& f) {
    receiver_c_off(f);
    f.gnss_position_m.at(3) += ramp ? 0.5 * (rig.t() - t0) : 6.0;
  };
}

/// The review's DIVERT case: C isolated in HOVER, LAND_AT, then B's fault 3 s into DIVERT. The
/// tie-break isolates B (the filter agrees with A) before GNSS_DISAGREE could raise; one
/// receiver left abandons the divert (reason 6) and the vehicle lands where it is, with no
/// abort.
void second_receiver_fault_in_divert(bool ramp) {
  Rig rig;
  rig.climb_and_hover(2.0);
  rig.fault = receiver_c_off;
  rig.run_for(2.0);
  ASSERT_EQ(rig.infos(msgs::InfoCode::kSensorIsolated).size(), 1U);
  ASSERT_EQ(rig.send(land_at(++rig.seq)).kind, msgs::EventKind::kCmdAck);
  rig.run_for(3.0);
  ASSERT_EQ(rig.fc->mode(), FlightMode::kDivert);
  rig.fault = receiver_b_fault(rig, ramp);
  const std::vector<FlightMode> modes = fly_recording_modes(rig);
  const auto isolated = rig.infos(msgs::InfoCode::kSensorIsolated);
  ASSERT_EQ(isolated.size(), 2U);
  EXPECT_EQ(static_cast<std::uint32_t>(isolated[1].value),
            isolated_value(msgs::IsolationReason::kTieBreak, nav::SensorKind::kGnss, 1));
  EXPECT_TRUE(rig.raised(FaultCode::kGnssDisagree).empty());
  const auto abandoned = rig.infos(msgs::InfoCode::kDivertAbandoned);
  ASSERT_EQ(abandoned.size(), 1U);
  EXPECT_EQ(static_cast<int>(abandoned[0].value),
            static_cast<int>(guidance::AbandonReason::kSensorRedundancy));
  EXPECT_LT(isolated[1].event_id, abandoned[0].event_id);
  EXPECT_EQ(std::ranges::count(modes, FlightMode::kAbort), 0);
  EXPECT_EQ(rig.fc->mode(), FlightMode::kLanded);
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kHardImpact).empty());
}

TEST(TieBreakFirst, AReceiverSteppedInDivertIsIsolatedAndTheDivertAbandoned) {
  second_receiver_fault_in_divert(false);
}

TEST(TieBreakFirst, AReceiverRampingInDivertIsIsolatedAndTheDivertAbandoned) {
  second_receiver_fault_in_divert(true);
}

// The same second fault in TERMINAL_DESCENT: the tie-break isolates B, no GNSS_DISAGREE, and
// the terminal descent lands on the target pad.
TEST(TieBreakFirst, AReceiverSteppedInTerminalDescentLandsOnTarget) {
  Rig rig;
  rig.climb_and_hover(2.0);
  rig.fault = receiver_c_off;
  rig.run_for(2.0);
  ASSERT_EQ(rig.send(land_at(++rig.seq)).kind, msgs::EventKind::kCmdAck);
  ASSERT_TRUE(rig.run_until([&] { return rig.fc->mode() == FlightMode::kTerminalDescent; }, 60.0));
  rig.fault = receiver_b_fault(rig, false);
  const std::vector<FlightMode> modes = fly_recording_modes(rig);
  const auto isolated = rig.infos(msgs::InfoCode::kSensorIsolated);
  ASSERT_EQ(isolated.size(), 2U);
  EXPECT_EQ(static_cast<std::uint32_t>(isolated[1].value),
            isolated_value(msgs::IsolationReason::kTieBreak, nav::SensorKind::kGnss, 1));
  EXPECT_TRUE(rig.raised(FaultCode::kGnssDisagree).empty());
  EXPECT_EQ(std::ranges::count(modes, FlightMode::kAbort), 0);
  EXPECT_EQ(rig.fc->mode(), FlightMode::kLanded);
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kHardImpact).empty());
  EXPECT_LT(off_pad_m(rig, kTargetPad), 1.0);
}

// The altimeters likewise: C 5 m long is isolated by cross-comparison in HOVER at 20 m; then B
// 1 m long. The tie-break isolates B before ALTIMETER_DISAGREE could raise.
TEST(TieBreakFirst, AnAltimeterSteppedInHoverIsIsolatedWithoutDisagree) {
  Rig rig;
  rig.climb_and_hover(1.0);
  rig.fault = [](msgs::SensorFrame& f) { f.altimeter_range_m.at(2) += 5.0; };
  ASSERT_TRUE(rig.run_until(
      [&] {
        return rig.fc->estimator().management().set_status.at(kAltimeterKind) ==
               msgs::SensorSetStatus::kDuplex;
      },
      2.0));
  rig.run_for(1.0);
  rig.fault = [](msgs::SensorFrame& f) {
    f.altimeter_range_m.at(2) += 5.0;
    f.altimeter_range_m.at(1) += 1.0;
  };
  rig.run_for(2.0);
  const auto isolated = rig.infos(msgs::InfoCode::kSensorIsolated);
  ASSERT_EQ(isolated.size(), 2U);
  EXPECT_EQ(static_cast<std::uint32_t>(isolated[1].value),
            isolated_value(msgs::IsolationReason::kTieBreak, nav::SensorKind::kAltimeter, 1));
  EXPECT_TRUE(rig.raised(FaultCode::kAltimeterDisagree).empty());
  EXPECT_EQ(rig.fc->mode(), FlightMode::kHover);
}


// --- The flight computer's checks read the fused frame (docs/fdir.md section 3.3) ----------

/// A managed LAND_AT flight with `fault` applied from `onset` (a mode) on; the stage-2 fault of
/// the faulty unit's kind must not be raised, and the flight lands on the target pad.
void lands_on_target_despite(const FrameFault& fault, FlightMode onset, FaultCode stage2) {
  Rig rig;
  rig.climb_and_hover(2.0);
  ASSERT_EQ(rig.send(land_at(++rig.seq)).kind, msgs::EventKind::kCmdAck);
  ASSERT_TRUE(rig.run_until([&] { return rig.fc->mode() == onset; }, 60.0));
  rig.fault = fault;
  const std::vector<FlightMode> modes = fly_recording_modes(rig);
  EXPECT_TRUE(rig.raised(stage2).empty()) << msgs::to_string(stage2);
  EXPECT_EQ(std::ranges::count(modes, FlightMode::kAbort), 0);
  EXPECT_EQ(rig.fc->mode(), FlightMode::kLanded);
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kHardImpact).empty());
  EXPECT_TRUE(rig.plant->touched_down());
  EXPECT_LT(off_pad_m(rig, kTargetPad), 1.0);
}

// IMU A NaN for good in DIVERT: management isolates it (IMPLAUSIBLE) and fuses B and C; the
// IMU check reads the fused sample, so no IMU_INVALID and no fallback descent.
TEST(FusedFrame, UnitAImuNanRaisesNoImuInvalid) {
  lands_on_target_despite(
      [](msgs::SensorFrame& f) {
        f.imu_specific_force_mps2.at(0) = std::numeric_limits<double>::quiet_NaN();
      },
      FlightMode::kDivert, FaultCode::kImuInvalid);
}

// Receiver A without a fix from DIVERT on: B and C deliver the fused fixes, so the GNSS
// timeout never runs out (no GNSS_LOST).
TEST(FusedFrame, ReceiverAWithoutAFixRaisesNoGnssLost) {
  lands_on_target_despite([](msgs::SensorFrame& f) { f.gnss_valid.at(0) = false; },
                          FlightMode::kDivert, FaultCode::kGnssLost);
}

// Altimeter A without a return (NaN, not valid) low in the terminal descent, below the altimeter check height: B and C
// carry the fused height, so no ALTIMETER_INVALID.
TEST(FusedFrame, AltimeterANanLowInTheDescentRaisesNoAltimeterInvalid) {
  lands_on_target_despite(
      [](msgs::SensorFrame& f) {
        f.altimeter_range_m.at(0) = std::numeric_limits<double>::quiet_NaN();
        f.altimeter_valid.at(0) = false;
      },
      FlightMode::kTerminalDescent, FaultCode::kAltimeterInvalid);
}


// The tip-over check reads the fused fix and altimeter too. An abort out of DIVERT arrests the
// horizontal velocity at more than 10 deg of tilt, as a vehicle lying over would show. Unit
// A's antenna reads 60 m low there (the divert flies at about 34 m) and altimeter A has no
// return: unit A's view alone would meet the tip-over conditions and cut the engine in the
// air. The fused frame (A's receiver isolated, altimeters B and C) does not, and the abort
// lands.
TEST(FusedFrame, UnitAReadingLyingOverInTheArrestCutsNothing) {
  Rig rig;
  rig.climb_and_hover(2.0);
  ASSERT_EQ(rig.send(land_at(++rig.seq)).kind, msgs::EventKind::kCmdAck);
  rig.run_for(4.0);
  ASSERT_EQ(rig.fc->mode(), FlightMode::kDivert);
  rig.fault = [](msgs::SensorFrame& f) {
    f.engine_chamber_pressure_pa = 0.0;  // ENGINE_PRESSURE: an abort
    f.gnss_position_m.at(2) -= 60.0;
    f.altimeter_valid.at(0) = false;
  };
  double max_tilt = 0.0;
  ASSERT_TRUE(rig.run_until(
      [&] {
        if (rig.fc->mode() == FlightMode::kAbort) {
          max_tilt = std::max(max_tilt, tilt_angle(rig.plant->attitude()));
        }
        return rig.fc->mode() == FlightMode::kLanded || !rig.infos(msgs::InfoCode::kHardImpact).empty();
      },
      120.0));
  EXPECT_FALSE(rig.raised(FaultCode::kEnginePressure).empty());
  EXPECT_GT(max_tilt, rig.vehicle.max_touchdown_tilt_rad);
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kImpactTipOver).empty());
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kHardImpact).empty());
  EXPECT_EQ(rig.fc->mode(), FlightMode::kLanded);
}




// --- Leg sensors (FDIR-12, docs/fdir.md section 3.8) ---------------------------------------

// A switch open on the pad before LAUNCH (L5) is disqualified (OPEN_ON_PAD): LEG_SENSOR_FAULT
// with the leg's bit, SENSOR_ISOLATED with kind 4, and LAUNCH refused SENSORS_NOT_READY 3.
TEST(LegSensors, OpenOnThePadIsDisqualifiedAndRefusesLaunch) {
  Rig rig;
  rig.fault = [](msgs::SensorFrame& f) { f.leg_contact.at(2) = false; };
  rig.run_for(0.5);
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kArm)).kind,
            msgs::EventKind::kCmdAck);
  ASSERT_TRUE(rig.run_until([&] { return rig.nominal() && rig.calibrated(); }, 30.0));
  const auto fault = rig.raised(FaultCode::kLegSensorFault);
  ASSERT_EQ(fault.size(), 1U);
  EXPECT_EQ(fault[0].severity, msgs::Severity::kWarning);
  EXPECT_EQ(static_cast<int>(fault[0].value), 1 << 2);
  const auto isolated = rig.infos(msgs::InfoCode::kSensorIsolated);
  ASSERT_EQ(isolated.size(), 1U);
  EXPECT_EQ(static_cast<int>(isolated[0].value), 642);  // OPEN_ON_PAD, kind 4, leg 2
  EXPECT_LT(fault[0].event_id, isolated[0].event_id);
  const msgs::SensorHealth h = rig.fc->sensor_health();
  EXPECT_TRUE(h.leg_disqualified.at(2));
  EXPECT_FALSE(h.leg_disqualified.at(0));
  EXPECT_EQ(h.legs_closed, 3);
  const msgs::TelemetryEvent e = rig.send(launch(++rig.seq));
  EXPECT_EQ(e.nack_reason, NackReason::kSensorsNotReady);
  EXPECT_EQ(static_cast<int>(e.value), kNotReadyLegs);
  EXPECT_EQ(rig.fc->mode(), FlightMode::kArmed);
}

// A fault-free pad: every leg reads closed, none is disqualified, LAUNCH goes.
TEST(LegSensors, AFaultFreePadReadsEveryLegClosed) {
  Rig rig;
  rig.run_for(0.5);
  EXPECT_EQ(rig.fc->sensor_health().legs_closed, rig.vehicle.leg_count);
  rig.climb_and_hover(0.5);
  EXPECT_TRUE(rig.raised(FaultCode::kLegSensorFault).empty());
}

// A switch stuck closed from liftoff on (L1) is disqualified in the climb, once 2 s after
// liftoff and above 1 m (STUCK_CLOSED); the LAND_AT flight lands on target on the other legs.
TEST(LegSensors, StuckClosedInFlightIsDisqualifiedAndTheFlightLands) {
  Rig rig;
  rig.climb_and_hover(0.0);
  rig.fault = [](msgs::SensorFrame& f) { f.leg_contact.at(1) = true; };
  rig.run_for(1.0);
  ASSERT_EQ(rig.raised(FaultCode::kLegSensorFault).size(), 1U);
  EXPECT_EQ(static_cast<int>(rig.raised(FaultCode::kLegSensorFault)[0].value), 1 << 1);
  const auto isolated = rig.infos(msgs::InfoCode::kSensorIsolated);
  ASSERT_EQ(isolated.size(), 1U);
  EXPECT_EQ(static_cast<int>(isolated[0].value), 541);  // STUCK_CLOSED, kind 4, leg 1
  EXPECT_TRUE(rig.fc->sensor_health().leg_disqualified.at(1));
  ASSERT_EQ(rig.send(land_at(++rig.seq)).kind, msgs::EventKind::kCmdAck);
  EXPECT_TRUE(rig.lands());
  EXPECT_LT(off_pad_m(rig, kTargetPad), 1.0);
}

// With management off the leg FDIR is skipped, as the launch checks are (the stage-2 flight):
// a switch open on the pad is not disqualified and LAUNCH goes.
TEST(LegSensors, ManagementOffDisqualifiesNothing) {
  Rig rig(false);
  rig.fault = [](msgs::SensorFrame& f) { f.leg_contact.at(2) = false; };
  rig.climb_and_hover(0.5);
  EXPECT_TRUE(rig.raised(FaultCode::kLegSensorFault).empty());
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kSensorIsolated).empty());
  EXPECT_EQ(rig.fc->mode(), FlightMode::kHover);
}

// A closure shorter than the debounce (40 ms of the 50 ms) in HOVER changes nothing.
TEST(LegSensors, AClosureShorterThanTheDebounceChangesNothing) {
  Rig rig;
  rig.climb_and_hover(1.0);
  const double t0 = rig.t();
  rig.fault = [&rig, t0](msgs::SensorFrame& f) {
    if (rig.t() < t0 + 0.04) {
      f.leg_contact.at(3) = true;
    }
  };
  rig.run_for(1.0);
  EXPECT_TRUE(rig.raised(FaultCode::kLegSensorFault).empty());
  EXPECT_EQ(rig.fc->sensor_health().leg_disqualified, (std::array<bool, 8>{}));
  EXPECT_EQ(rig.fc->mode(), FlightMode::kHover);
}

// The thresholds of STUCK_CLOSED, one at a time. A switch stuck closed from the pad on is
// disqualified on the first cycle that is both stuck_closed_after_liftoff_s (2 s) after the
// ASCENT entry and above stuck_closed_height_m. The climb passes 1 m only about 2.2 s after
// the ASCENT entry, so here the zone is lowered to 0.2 m, which it passes well before 2 s, and
// the delay decides. A delay of 0 or of 10 s, or a liftoff time never set (MET 0, long before
// the LAUNCH), moves the disqualification off 2 s.
TEST(LegSensors, StuckClosedWaitsTheDelayAfterLiftoff) {
  Rig rig(true, {}, [](FswConfig& c) { c.legs.stuck_closed_height_m = 0.2; });
  rig.fault = [](msgs::SensorFrame& f) { f.leg_contact.at(1) = true; };
  rig.run_for(1.0);
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kArm)).kind,
            msgs::EventKind::kCmdAck);
  ASSERT_TRUE(rig.run_until([&] { return rig.nominal() && rig.calibrated(); }, 30.0));
  rig.run_for(2.0);
  ASSERT_GT(rig.t(), 4.0);  // the LAUNCH comes long after MET 0
  ASSERT_EQ(rig.send(launch(++rig.seq)).kind, msgs::EventKind::kCmdAck);
  double liftoff = -1.0;
  double above = -1.0;
  ASSERT_TRUE(rig.run_until(
      [&] {
        if (liftoff < 0.0 && rig.fc->mode() == FlightMode::kAscent) {
          liftoff = rig.t();
        }
        if (above < 0.0 && rig.fc->height_m() > rig.config.legs.stuck_closed_height_m) {
          above = rig.t();
        }
        return !rig.raised(FaultCode::kLegSensorFault).empty();
      },
      20.0));
  ASSERT_GE(liftoff, 0.0);
  EXPECT_LT(above - liftoff, 1.5);
  EXPECT_NEAR(rig.t() - liftoff, rig.config.legs.stuck_closed_after_liftoff_s, 0.03);
  EXPECT_EQ(static_cast<int>(rig.raised(FaultCode::kLegSensorFault)[0].value), 1 << 1);
}

// A switch that closes at 2 m in the descent is disqualified (STUCK_CLOSED: above the 1 m
// stuck_closed_height_m), and the flight lands on the other legs. With the height at 3 m it
// would count as a touchdown leg instead.
TEST(LegSensors, AClosureAboveTheZoneIsStuckClosed) {
  Rig rig;
  rig.climb_and_hover(0.0);
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kAbort)).kind,
            msgs::EventKind::kCmdAck);
  bool closed = false;
  rig.fault = [&rig, &closed](msgs::SensorFrame& f) {
    closed = closed || rig.fc->height_m() < 2.0;
    if (closed) {
      f.leg_contact.at(0) = true;
    }
  };
  ASSERT_TRUE(rig.run_until([&] { return closed; }, 60.0));
  rig.run_for(0.2);
  EXPECT_GT(rig.fc->height_m(), rig.config.legs.stuck_closed_height_m);
  const auto fault = rig.raised(FaultCode::kLegSensorFault);
  ASSERT_EQ(fault.size(), 1U);
  EXPECT_EQ(static_cast<int>(fault[0].value), 1 << 0);
  EXPECT_TRUE(rig.lands());
}

// On the ground STUCK_CLOSED is not judged, whatever the estimate says: in IDLE, with every
// receiver and altimeter reading 4 m high (common mode, so the estimate is above 1 m) and
// every switch closed, nothing is disqualified. Without the airborne gate every leg would be.
TEST(LegSensors, StuckClosedIsJudgedOnlyAirborne) {
  Rig rig;
  rig.fault = [](msgs::SensorFrame& f) {
    for (std::size_t unit = 0; unit < 3; ++unit) {
      f.gnss_position_m.at((3 * unit) + 2) += 4.0;
      f.altimeter_range_m.at(unit) += 4.0;
    }
  };
  rig.run_for(5.0);
  ASSERT_EQ(rig.fc->mode(), FlightMode::kIdle);
  ASSERT_GT(rig.fc->height_m(), rig.config.legs.stuck_closed_height_m);
  EXPECT_TRUE(rig.raised(FaultCode::kLegSensorFault).empty());
  EXPECT_EQ(rig.fc->sensor_health().legs_closed, rig.vehicle.leg_count);
}

// OPEN_ON_PAD is judged in ARMED as in IDLE: a switch that opens after the ARM is
// disqualified (SENSOR_ISOLATED 643: OPEN_ON_PAD, kind 4, leg 3).
TEST(LegSensors, OpenOnThePadIsJudgedInArmed) {
  Rig rig;
  rig.run_for(1.0);
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kArm)).kind,
            msgs::EventKind::kCmdAck);
  rig.run_for(0.1);
  ASSERT_EQ(rig.fc->mode(), FlightMode::kArmed);
  ASSERT_TRUE(rig.raised(FaultCode::kLegSensorFault).empty());
  rig.fault = [](msgs::SensorFrame& f) { f.leg_contact.at(3) = false; };
  rig.run_for(0.1);
  const auto fault = rig.raised(FaultCode::kLegSensorFault);
  ASSERT_EQ(fault.size(), 1U);
  EXPECT_EQ(static_cast<int>(fault[0].value), 1 << 3);
  const auto isolated = rig.infos(msgs::InfoCode::kSensorIsolated);
  ASSERT_FALSE(isolated.empty());
  EXPECT_EQ(static_cast<int>(isolated.back().value), 643);
}

// A switch open for 0.1 s on the pad and closed again: every switch reads closed, yet the leg
// stays disqualified, so LAUNCH is refused SENSORS_NOT_READY 3 on the disqualification alone,
// and SensorHealth.legs_closed counts the three legs not disqualified.
TEST(LegSensors, ADisqualifiedLegRefusesLaunchOnceClosedAgain) {
  Rig rig;
  rig.run_for(0.5);
  const double t0 = rig.t();
  rig.fault = [&rig, t0](msgs::SensorFrame& f) {
    if (rig.t() < t0 + 0.1) {
      f.leg_contact.at(2) = false;
    }
  };
  rig.run_for(0.5);
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kArm)).kind,
            msgs::EventKind::kCmdAck);
  ASSERT_TRUE(rig.run_until([&] { return rig.nominal() && rig.calibrated(); }, 30.0));
  ASSERT_EQ(rig.raised(FaultCode::kLegSensorFault).size(), 1U);
  const msgs::SensorHealth h = rig.fc->sensor_health();
  EXPECT_TRUE(h.leg_disqualified.at(2));
  EXPECT_EQ(h.legs_closed, rig.vehicle.leg_count - 1);
  const msgs::TelemetryEvent e = rig.send(launch(++rig.seq));
  EXPECT_EQ(e.nack_reason, NackReason::kSensorsNotReady);
  EXPECT_EQ(static_cast<int>(e.value), kNotReadyLegs);
}

// The disqualification outlives the flight (docs/fdir.md section 3.8): a leg disqualified
// STUCK_CLOSED in one flight refuses the next LAUNCH, after LANDED and IDLE, with value 3.
TEST(LegSensors, TheDisqualificationOutlivesTheFlight) {
  Rig rig;
  rig.climb_and_hover(0.0);
  rig.fault = [](msgs::SensorFrame& f) { f.leg_contact.at(1) = true; };
  rig.run_for(1.0);
  ASSERT_EQ(rig.raised(FaultCode::kLegSensorFault).size(), 1U);
  EXPECT_EQ(rig.fc->sensor_health().legs_closed, 0);  // the stuck leg is not counted
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kAbort)).kind,
            msgs::EventKind::kCmdAck);
  ASSERT_TRUE(rig.lands());
  ASSERT_TRUE(rig.run_until([&] { return rig.fc->mode() == FlightMode::kIdle; }, 30.0));
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kArm)).kind,
            msgs::EventKind::kCmdAck);
  ASSERT_TRUE(rig.run_until([&] { return rig.nominal() && rig.calibrated(); }, 30.0));
  EXPECT_TRUE(rig.fc->sensor_health().leg_disqualified.at(1));
  const msgs::TelemetryEvent e = rig.send(launch(++rig.seq));
  EXPECT_EQ(e.nack_reason, NackReason::kSensorsNotReady);
  EXPECT_EQ(static_cast<int>(e.value), kNotReadyLegs);
}


// --- The lower-height rule in closed loop (docs/fdir.md section 4.4, option A) ---------------

// Every altimeter reads 8 m long (common mode: management sees three agreeing units) from the
// ABORT on. The 10-fix mean of GNSS minus altimeter crosses the 4 m gate within a second and the
// rule engages. The filter already flies GNSS level (its innovation gate holds the altimeters
// off), so the lower height is within half a metre of the estimate: the rule never raises the
// flown height, and its re-base keeps the descent smooth to the ground.
TEST(AbortHeight, AltimetersReadingLongInAbortEngageTheRuleAndLand) {
  Rig rig;
  rig.climb_and_hover(1.0);
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kAbort)).kind,
            msgs::EventKind::kCmdAck);
  ASSERT_EQ(rig.fc->mode(), FlightMode::kAbort);
  rig.fault = [](msgs::SensorFrame& f) {
    for (double& r : f.altimeter_range_m) {
      r += 8.0;
    }
  };
  ASSERT_TRUE(rig.run_until([&] { return rig.fc->height_rule().engaged(); }, 2.0));
  EXPECT_LT(rig.fc->height_rule().disagreement_m(), -4.0);
  double lowest = 0.0;
  double highest = -1.0;
  const bool landed = rig.run_until(
      [&] {
        lowest = std::min(lowest, rig.fc->height_rule().offset());
        highest = std::max(highest, rig.fc->height_rule().offset());
        return rig.fc->mode() == FlightMode::kLanded;
      },
      60.0);
  EXPECT_LE(highest, 0.0);
  EXPECT_GT(lowest, -1.0);
  EXPECT_TRUE(landed);
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kHardImpact).empty());
  EXPECT_TRUE(rig.plant->touched_down());
}

// Every receiver reads 8 m high: the rule engages, but the lower height is the altimeters',
// which the estimate already flies, so the flown height is never raised above the estimate.
TEST(AbortHeight, ReceiversReadingHighInAbortNeverRaiseTheFlownHeight) {
  Rig rig;
  rig.climb_and_hover(1.0);
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kAbort)).kind,
            msgs::EventKind::kCmdAck);
  rig.fault = [](msgs::SensorFrame& f) {
    for (std::size_t u = 0; u < 3; ++u) {
      f.gnss_position_m.at((3 * u) + 2) += 8.0;
    }
  };
  ASSERT_TRUE(rig.run_until([&] { return rig.fc->height_rule().engaged(); }, 2.0));
  EXPECT_GT(rig.fc->height_rule().disagreement_m(), 4.0);
  bool raised = false;
  const bool landed = rig.run_until(
      [&] {
        raised = raised || rig.fc->height_rule().offset() > 0.0;
        return rig.fc->mode() == FlightMode::kLanded;
      },
      60.0);
  EXPECT_FALSE(raised);
  EXPECT_TRUE(landed);
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kHardImpact).empty());
}

// The same receivers reading high, from below the commit height (8 m) on: the rule is
// committed before it could engage, the flown height stays the estimate, and the vehicle
// touches down on the legs.
TEST(AbortHeight, BelowTheCommitHeightADisagreementLeavesTheHeightSource) {
  Rig rig;
  rig.climb_and_hover(1.0);
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kAbort)).kind,
            msgs::EventKind::kCmdAck);
  ASSERT_TRUE(rig.run_until([&] { return rig.fc->height_m() < 7.0; }, 60.0));
  ASSERT_EQ(rig.fc->mode(), FlightMode::kAbort);
  rig.fault = [](msgs::SensorFrame& f) {
    for (std::size_t u = 0; u < 3; ++u) {
      f.gnss_position_m.at((3 * u) + 2) += 8.0;
    }
  };
  bool moved = false;
  const bool landed = rig.run_until(
      [&] {
        moved = moved || rig.fc->height_rule().offset() != 0.0;
        return rig.fc->mode() == FlightMode::kLanded;
      },
      60.0);
  EXPECT_FALSE(moved);
  EXPECT_FALSE(rig.fc->height_rule().engaged());
  EXPECT_TRUE(landed);
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kHardImpact).empty());
}


// The rule's offset is bounded by what the propellant above the reserve pays for at the floor
// sink (docs/fdir.md section 4.3). Management off: receiver A reads 20 m low from an ABORT out
// of the 20 m hover with about 150 kg left. Unbounded, the rule flies GNSS's height, 20 m
// lower: about 40 s more at the floor sink, some 176 kg, and the propellant runs out in the
// air. Bounded, the offset is the few metres the spare propellant pays for, and the vehicle
// lands with the reserve.
TEST(AbortHeight, TheOffsetIsBoundedByThePropellantAboveTheReserve) {
  Rig rig(false, {}, {}, {}, [](VehicleConfig& v) { v.propellant_kg = 210.0; });
  rig.climb_and_hover(0.0);
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kAbort)).kind,
            msgs::EventKind::kCmdAck);
  rig.fault = [](msgs::SensorFrame& f) { f.gnss_position_m.at(2) -= 20.0; };
  ASSERT_TRUE(rig.run_until([&] { return rig.fc->height_rule().engaged(); }, 5.0));
  double largest = 0.0;
  const bool landed = rig.run_until(
      [&] {
        largest = std::max(largest, -rig.fc->height_rule().offset());
        EXPECT_LE(-rig.fc->height_rule().offset(), rig.fc->height_rule().bound_m() + 1e-9);
        return rig.fc->mode() == FlightMode::kLanded;
      },
      120.0);
  EXPECT_TRUE(landed);
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kHardImpact).empty());
  EXPECT_LT(largest, 10.0);
  EXPECT_GE(rig.plant->mass() - rig.vehicle.dry_mass_kg, rig.vehicle.propellant_reserve_kg);
}


// --- The lower-height rule's wiring (should-fix 2) -------------------------------------------

/// Receiver A (the one fsw reads with management off) drifting down at 0.25 m/s from `t0`, as
/// the undetected 60 s ramp does: the filter takes it into its receiver bias and keeps the
/// altimeter's height, so GNSS becomes the lower source and the rule, once it runs, moves the
/// flown height down by the drift in one step.
FrameFault receiver_a_drifting_down(const Rig& rig, double t0) {
  return [&rig, t0](msgs::SensorFrame& f) {
    f.gnss_position_m.at(2) -= 0.25 * std::max(rig.t() - t0, 0.0);
  };
}

/// ARM, LAUNCH to 20 m with a `hover_s` hover (the DESCENT follows it), wait for HOVER.
void climb_with_hover(Rig& rig, double hover_s) {
  rig.run_for(1.0);
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kArm)).kind,
            msgs::EventKind::kCmdAck);
  ASSERT_TRUE(rig.run_until([&] { return rig.nominal(); }, 30.0));
  msgs::Command c = launch(++rig.seq);
  c.hover_duration_s = static_cast<float>(hover_s);
  ASSERT_EQ(rig.send(c).kind, msgs::EventKind::kCmdAck);
  ASSERT_TRUE(rig.run_until([&] { return rig.fc->mode() == FlightMode::kHover; }, 30.0));
}

/// One cycle's view of the rule's wiring.
struct Wiring {
  double offset = 0.0;
  double flown = 0.0;
  double error = 0.0;  ///< guidance's height reference minus the flown height
  double throttle = 0.0;
  FlightMode mode = FlightMode::kBoot;
  bool committed = false;
};

Wiring wiring(const Rig& rig) {
  Wiring w;
  w.offset = rig.fc->height_rule().offset();
  w.flown = rig.fc->flown_height_m();
  w.error = rig.fc->guidance_output().height_ref_m - w.flown;
  w.throttle = rig.last_cmd.throttle;
  w.mode = rig.fc->mode();
  w.committed = rig.fc->height_rule().committed();
  return w;
}

// A switch that keeps the flown height in one segment of the profile (about 6 m here, from
// 20 m to about 14 m, both above the floor zone) moves guidance's reference with the flown
// height and not the thrust: at the cycle of the largest step of the offset, the reference
// minus the flown height and the throttle do not step. Removing the re-base (or flipping it),
// guidance flying the estimate, or the vertical loop flying the estimate makes both step by
// the offset. A switch into the floor zone steps the thrust once
// (ASwitchIntoTheFloorZoneStepsTheThrustOnceAndBounded).
TEST(AbortHeight, ASwitchWithinOneProfileSegmentStepsNeitherReferenceNorThrust) {
  Rig rig(false);
  rig.climb_and_hover(0.0);
  rig.fault = receiver_a_drifting_down(rig, rig.t());
  rig.run_for(24.0);  // in HOVER: about 6 m of drift
  ASSERT_EQ(rig.fc->mode(), FlightMode::kHover);
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kAbort)).kind,
            msgs::EventKind::kCmdAck);
  Wiring last = wiring(rig);
  double largest = 0.0;
  double error_step = 0.0;
  double throttle_step = 0.0;
  const bool landed = rig.run_until(
      [&] {
        const Wiring now = wiring(rig);
        const double step = std::abs(now.offset - last.offset);
        if (step > largest) {
          largest = step;
          error_step = std::abs(now.error - last.error);
          throttle_step = std::abs(now.throttle - last.throttle);
        }
        last = now;
        return rig.fc->mode() == FlightMode::kLanded;
      },
      120.0);
  EXPECT_GT(largest, 2.0);  // the rule did switch, in one step
  EXPECT_LT(error_step, 0.05);
  EXPECT_LT(throttle_step, 0.02);
  EXPECT_TRUE(landed);
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kHardImpact).empty());
}

// The rule runs in DESCENT and ABORT and in no other mode: the same receiver fault engages
// nothing in HOVER, and engages the rule once the hover ends in DESCENT.
TEST(AbortHeight, TheRuleRunsInDescentAndAbortOnly) {
  Rig rig(false);
  climb_with_hover(rig, 26.0);
  rig.fault = receiver_a_drifting_down(rig, rig.t());
  ASSERT_TRUE(rig.run_until(
      [&] {
        EXPECT_FALSE(rig.fc->height_rule().engaged());
        EXPECT_EQ(rig.fc->flown_height_m(), rig.fc->height_m());
        return rig.fc->mode() != FlightMode::kHover;
      },
      30.0));
  ASSERT_EQ(rig.fc->mode(), FlightMode::kDescent);
  ASSERT_TRUE(rig.run_until([&] { return rig.fc->height_rule().engaged(); }, 3.0));
  EXPECT_EQ(rig.fc->mode(), FlightMode::kDescent);
  EXPECT_LT(rig.fc->height_rule().offset(), -2.0);
  EXPECT_TRUE(rig.lands());
}

/// The rule engaged in DESCENT (receiver A drifting down since HOVER), then receiver A lost (GNSS_LOST, abort-class) once the flown
/// height is below `lose_below_m`: the ABORT carries the rule over. Returns the ABORT entry's
/// cycle and the one before it.
std::pair<Wiring, Wiring> abort_after_descent(Rig& rig, double lose_below_m) {
  climb_with_hover(rig, 26.0);
  const double t0 = rig.t();
  rig.fault = receiver_a_drifting_down(rig, t0);
  EXPECT_TRUE(rig.run_until([&] { return rig.fc->height_rule().engaged(); }, 40.0));
  EXPECT_EQ(rig.fc->mode(), FlightMode::kDescent);
  EXPECT_TRUE(rig.run_until([&] { return rig.fc->flown_height_m() < lose_below_m; }, 60.0));
  rig.fault = [drift = receiver_a_drifting_down(rig, t0)](msgs::SensorFrame& f) {
    drift(f);
    f.gnss_valid.at(0) = false;
  };
  Wiring before = wiring(rig);
  Wiring entry = before;
  EXPECT_TRUE(rig.run_until(
      [&] {
        const Wiring now = wiring(rig);
        if (now.mode == FlightMode::kAbort) {
          entry = now;
          return true;
        }
        before = now;
        return false;
      },
      5.0));
  return {before, entry};
}

// FDIR-14 (should-fix 4): an abort-class fault after the rule engaged in DESCENT carries the
// rule into the ABORT. Above the commit height and below it, the offset, the flown height,
// guidance's reference and the throttle carry over without a step, and the commit stays.
TEST(AbortHeight, AnAbortFromDescentCarriesTheRuleOver) {
  for (const double lose_below_m : {16.0, 6.0}) {
    SCOPED_TRACE(lose_below_m);
    Rig rig(false);
    const auto [before, entry] = abort_after_descent(rig, lose_below_m);
    EXPECT_EQ(entry.mode, FlightMode::kAbort);
    EXPECT_LT(before.offset, -2.0);
    // Above the commit height the offset follows the altimeter, as in any cycle; below it,
    // frozen.
    EXPECT_LT(std::abs(entry.offset - before.offset), 0.05);
    if (lose_below_m < 8.0) {
      EXPECT_EQ(entry.offset, before.offset);
    }
    EXPECT_EQ(entry.committed, before.committed);
    EXPECT_EQ(entry.committed, lose_below_m < 8.0);
    EXPECT_LT(std::abs(entry.flown - before.flown), 0.05);
    EXPECT_LT(std::abs(entry.error - before.error), 0.05);
    // The ABORT's own restart (its profile and the arrest) moves the throttle by about 0.05; a
    // reset of the 6 m offset would step it by several tenths.
    EXPECT_LT(std::abs(entry.throttle - before.throttle), 0.1);
    EXPECT_TRUE(rig.lands());
  }
}

// A switch that re-bases the flown height into the profile's floor zone (flown below about
// 2 m, where the profile asks for the 0.5 m/s floor sink and its feedforward turns from
// braking to holding) is bumpless in the reference but not in the thrust: the throttle steps
// once, by about 0.1, bounded by the descent's rate limit (docs/fdir.md section 4.3). Here
// receiver A reads 30 m low after an ABORT at 20 m: the offset steps by about 25 m and the
// flown height goes from about 20 m to about -5 m. The reference does not step, the throttle
// steps once (0.50 to 0.62 measured, asserted below 0.15), and the vehicle lands at the
// floor sink. From then the flown height stays below the off-pad height (0.2 m), so the
// vertical integrator holds to touchdown.
TEST(AbortHeight, ASwitchIntoTheFloorZoneStepsTheThrustOnceAndBounded) {
  Rig rig(false);
  rig.climb_and_hover(0.0);
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kAbort)).kind,
            msgs::EventKind::kCmdAck);
  rig.fault = [](msgs::SensorFrame& f) { f.gnss_position_m.at(2) -= 30.0; };
  Wiring last = wiring(rig);
  double largest = 0.0;
  Wiring before{};
  Wiring after{};
  bool switched = false;
  bool integrated_after = false;
  const bool landed = rig.run_until(
      [&] {
        const Wiring now = wiring(rig);
        const double step = std::abs(now.offset - last.offset);
        if (step > largest) {
          largest = step;
          before = last;
          after = now;
        }
        switched = switched || step > 10.0;
        if (switched && rig.fc->mode() != FlightMode::kLanded) {
          integrated_after = integrated_after || rig.fc->guidance_output().integrate;
        }
        last = now;
        return rig.fc->mode() == FlightMode::kLanded;
      },
      120.0);
  EXPECT_GT(largest, 10.0);       // one large switch
  EXPECT_LT(after.flown, 2.0);    // into the floor zone
  EXPECT_LT(std::abs(after.error - before.error), 0.05);  // no step in the reference
  EXPECT_LT(std::abs(after.throttle - before.throttle), 0.15);  // one bounded thrust step
  EXPECT_TRUE(landed);
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kHardImpact).empty());
  EXPECT_LT(rig.plant->touchdown_speed(), 0.6);
  EXPECT_FALSE(integrated_after);  // the integrator held from the switch to touchdown
}

/// The payable the propellant bound is built from (docs/fdir.md section 4.3), recomputed
/// outside fsw from the state of a cycle: the profile of `mode` (the descent speed in
/// DESCENT, the abort descent speed in ABORT) from `height_m`, the hover flow at the current
/// mass, the reserve and 6 s of margin (the DESCENT check's).
double payable_m(const Rig& rig, FlightMode mode, double height_m) {
  guidance::LandAtConfig profile = land_at_config(rig.vehicle, rig.config);
  profile.descent_speed_mps = mode == FlightMode::kAbort
                                  ? rig.config.guidance.abort_descent_speed_mps
                                  : rig.config.guidance.descent_speed_mps;
  const double mass = rig.fc->mass_kg();
  const double flow = mass / rig.vehicle.isp_s;
  const double vz = rig.fc->estimator().state().velocity_mps.z;
  const double needed =
      rig.vehicle.propellant_reserve_kg +
      (flow * (guidance::descent_profile_time_s(profile, std::max(height_m, 0.0), vz) + 6.0));
  return std::max(mass - rig.vehicle.dry_mass_kg - needed, 0.0) / flow *
         rig.config.guidance.touchdown_speed_mps;
}

/// Follows the bound through a landing-here descent: every cycle above the commit height it
/// must equal the smallest payable so far priced on the flown height (the estimate plus the
/// offset before the cycle) at the mode's speed. The same minimum at the other mode's speed is
/// followed too, to show the case tells the two apart.
struct BoundTrace {
  double priced = std::numeric_limits<double>::infinity();
  double other_speed = std::numeric_limits<double>::infinity();
  double offset_before = 0.0;
  double worst = 0.0;           ///< largest |bound - priced|
  double speed_gap = 0.0;       ///< largest |bound - other_speed|
  int cycles = 0;

  void step(const Rig& rig) {
    const FlightMode mode = rig.fc->mode();
    const AbortHeightRule& rule = rig.fc->height_rule();
    const bool land_here = mode == FlightMode::kAbort || mode == FlightMode::kDescent;
    if (land_here && !rule.committed()) {
      const FlightMode other =
          mode == FlightMode::kAbort ? FlightMode::kDescent : FlightMode::kAbort;
      priced = std::min(priced, payable_m(rig, mode, rig.fc->height_m() + offset_before));
      other_speed = std::min(other_speed, payable_m(rig, other, rig.fc->height_m() + offset_before));
      worst = std::max(worst, std::abs(rule.bound_m() - priced));
      speed_gap = std::max(speed_gap, std::abs(rule.bound_m() - other_speed));
      ++cycles;
    }
    offset_before = rule.offset();
  }
};

// The bound is priced at the descent speed (2 m/s) in DESCENT and at the abort descent speed
// (3 m/s) in ABORT. In DESCENT (receiver A drifting down, as in
// TheRuleRunsInDescentAndAbortOnly) the bound is 13.8 m; priced at 3 m/s it would be 1.1 m
// larger, more offset than the propellant pays for. In ABORT (receiver A 20 m low after an
// ABORT at 20 m, 210 kg loaded) the bound caps the offset at 7.6 m; priced at 2 m/s it would
// be 1.1 m smaller.
TEST(AbortHeight, TheBoundIsPricedAtTheModesSpeed) {
  {
    Rig rig(false);
    climb_with_hover(rig, 26.0);
    rig.fault = receiver_a_drifting_down(rig, rig.t());
    ASSERT_TRUE(rig.run_until([&] { return rig.fc->mode() == FlightMode::kDescent; }, 40.0));
    BoundTrace trace;
    ASSERT_TRUE(rig.run_until(
        [&] {
          trace.step(rig);
          return rig.fc->mode() != FlightMode::kDescent;
        },
        120.0));
    EXPECT_GT(trace.cycles, 100);
    EXPECT_LT(trace.worst, 0.05);
    EXPECT_GT(trace.speed_gap, 0.5);
  }
  {
    Rig rig(false, {}, {}, {}, [](VehicleConfig& v) { v.propellant_kg = 210.0; });
    rig.climb_and_hover(0.0);
    ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kAbort)).kind,
              msgs::EventKind::kCmdAck);
    rig.fault = [](msgs::SensorFrame& f) { f.gnss_position_m.at(2) -= 20.0; };
    BoundTrace trace;
    ASSERT_TRUE(rig.run_until(
        [&] {
          trace.step(rig);
          return rig.fc->mode() == FlightMode::kLanded;
        },
        120.0));
    EXPECT_GT(trace.cycles, 100);
    EXPECT_LT(trace.worst, 0.05);
    EXPECT_GT(trace.speed_gap, 0.5);
  }
}

}  // namespace
}  // namespace hoverslam
