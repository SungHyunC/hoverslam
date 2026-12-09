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

  explicit Rig(bool managed = true, std::vector<SequenceEntry> entries = {})
      : sequence(std::move(entries)) {
    PlantOptions options;
    options.noise = true;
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

  /// ARM, wait for NOMINAL and the calibration, LAUNCH to 20 m, then `hover_s` in HOVER.
  void climb_and_hover(double hover_s = 3.0) {
    run_for(1.0);
    ASSERT_EQ(send(command(++seq, msgs::CommandOpcode::kArm)).kind, msgs::EventKind::kCmdAck);
    ASSERT_TRUE(run_until([&] { return nominal() && calibrated(); }, 30.0));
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
// decided either way: the filter follows neither.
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
  ASSERT_TRUE(
      rig.run_until([&] { return rig.fc->faults().active(FaultCode::kGnssDisagree); }, 3.0));
  EXPECT_EQ(rig.raised(FaultCode::kGnssDisagree).at(0).severity, msgs::Severity::kCritical);
  EXPECT_EQ(rig.fc->sensor_health().set_status.at(kGnssKind),
            msgs::SensorSetStatus::kDuplexDisagree);
  rig.cycle();
  EXPECT_EQ(rig.fc->mode(), FlightMode::kAbort);
  EXPECT_TRUE(rig.lands());
}

}  // namespace
}  // namespace hoverslam
