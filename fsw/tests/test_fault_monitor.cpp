#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "hoverslam/config.hpp"
#include "hoverslam/cycle_stats.hpp"
#include "hoverslam/event_queue.hpp"
#include "hoverslam/fault_monitor.hpp"
#include "hoverslam/msgs/messages.hpp"

namespace hoverslam {
namespace {

using msgs::FaultCode;

class FaultMonitorTest : public ::testing::Test {
 protected:
  FaultConfig config;
  FaultMonitor monitor{config, 0.7};
  EventQueue events;

  /// Nominal inputs: airborne in hover, everything healthy, a fresh GNSS fix each call.
  static FaultInputs nominal() { return nominal_inputs(); }

 public:
  static FaultInputs nominal_inputs() {
    FaultInputs in;
    in.airborne = true;
    in.propellant_check = true;
    in.new_gnss_fix = true;
    in.height_m = 20.0;
    in.engine_on_cmd = true;
    in.engine_on_time_s = 10.0;
    in.expected_throttle = 0.6;
    in.measured_throttle = 0.6;
    in.propellant_kg = 300.0;
    in.propellant_needed_kg = 100.0;
    return in;
  }

  void run(const FaultInputs& in, int cycles) {
    for (int i = 0; i < cycles; ++i) {
      monitor.update(in, events);
    }
  }

  std::vector<msgs::TelemetryEvent> drain() {
    std::vector<msgs::TelemetryEvent> out;
    while (auto e = events.pop()) {
      out.push_back(*e);
    }
    return out;
  }
};

TEST_F(FaultMonitorTest, NominalRaisesNothing) {
  run(nominal(), 1000);
  EXPECT_EQ(monitor.active_mask(), 0U);
  EXPECT_FALSE(monitor.abort_required());
  EXPECT_TRUE(events.empty());
}

TEST_F(FaultMonitorTest, ImuDropoutsShorterThanThePersistenceAreRiddenThrough) {
  ASSERT_EQ(config.imu_persist_cycles, 10);
  FaultInputs bad = nominal();
  bad.imu_ok = false;
  // One below the threshold, many times over, separated by single good samples: the count
  // restarts on every good sample, so nothing is raised.
  for (int burst = 0; burst < 50; ++burst) {
    run(bad, config.imu_persist_cycles - 1);
    run(nominal(), 1);
  }
  run(bad, 1);  // single-frame dropout
  run(nominal(), 1);
  EXPECT_FALSE(monitor.active(FaultCode::kImuInvalid));
  EXPECT_FALSE(monitor.abort_required());
  EXPECT_TRUE(events.empty());
}

TEST_F(FaultMonitorTest, ImuInvalidRaisesAtThePersistenceThresholdAndClears) {
  FaultInputs in = nominal();
  in.imu_ok = false;
  run(in, config.imu_persist_cycles - 1);
  EXPECT_FALSE(monitor.active(FaultCode::kImuInvalid));
  run(in, 1);  // the 10th consecutive unusable sample
  EXPECT_TRUE(monitor.active(FaultCode::kImuInvalid));
  EXPECT_TRUE(monitor.abort_required());
  EXPECT_EQ(monitor.active_mask(), 1U << 0U);
  run(nominal(), 60);  // clears after 0.5 s healthy
  EXPECT_FALSE(monitor.active(FaultCode::kImuInvalid));
  const auto e = drain();
  ASSERT_EQ(e.size(), 2U);
  EXPECT_EQ(e[0].kind, msgs::EventKind::kFaultRaised);
  EXPECT_EQ(e[0].severity, msgs::Severity::kCritical);
  EXPECT_FLOAT_EQ(e[0].value, 10.0F);  // consecutive unusable samples
  EXPECT_EQ(e[1].kind, msgs::EventKind::kFaultCleared);
  EXPECT_EQ(e[1].fault, FaultCode::kImuInvalid);
}

// ICD 7.1: raised in the cycle nav_status becomes INVALID, cleared in the cycle it leaves it;
// airborne it aborts (ICD 9.1), and it refuses LAUNCH and LAND_AT (ICD 8.1).
TEST_F(FaultMonitorTest, NavInvalidFollowsTheFilterStatusAndAborts) {
  FaultInputs in = nominal();
  in.nav_invalid = true;
  run(in, 1);
  EXPECT_TRUE(monitor.active(FaultCode::kNavInvalid));
  EXPECT_TRUE(monitor.abort_required());
  EXPECT_TRUE(monitor.blocks_flight_commands());
  EXPECT_EQ(monitor.active_mask(), 1U << 8U);
  run(in, 4);
  run(nominal(), 1);
  EXPECT_FALSE(monitor.active(FaultCode::kNavInvalid));
  EXPECT_FALSE(monitor.abort_required());
  EXPECT_FALSE(monitor.blocks_flight_commands());
  run(in, 3);  // a second episode raises again
  EXPECT_TRUE(monitor.active(FaultCode::kNavInvalid));
  const auto e = drain();
  ASSERT_EQ(e.size(), 3U);
  EXPECT_EQ(e[0].kind, msgs::EventKind::kFaultRaised);
  EXPECT_EQ(e[0].fault, FaultCode::kNavInvalid);
  EXPECT_EQ(e[0].severity, msgs::Severity::kCritical);
  EXPECT_FLOAT_EQ(e[0].value, 1.0F);  // consecutive cycles INVALID
  EXPECT_EQ(e[1].kind, msgs::EventKind::kFaultCleared);
  EXPECT_EQ(e[1].fault, FaultCode::kNavInvalid);
  EXPECT_FLOAT_EQ(e[1].value, 0.0F);
  EXPECT_EQ(e[2].kind, msgs::EventKind::kFaultRaised);
}

TEST_F(FaultMonitorTest, PlannerOverrunIsAWarningRaisedAtOnceAndClearedAfterASecond) {
  FaultInputs in = nominal();
  in.planner_overrun = 2;  // a re-plan (1: the first plan)
  run(in, 1);
  EXPECT_TRUE(monitor.active(FaultCode::kPlannerOverrun));
  EXPECT_FALSE(monitor.abort_required());
  EXPECT_FALSE(monitor.blocks_flight_commands());
  run(nominal(), 99);  // 0.99 s without an overrun: still raised
  EXPECT_TRUE(monitor.active(FaultCode::kPlannerOverrun));
  run(nominal(), 2);
  EXPECT_FALSE(monitor.active(FaultCode::kPlannerOverrun));
  const auto e = drain();
  ASSERT_EQ(e.size(), 2U);
  EXPECT_EQ(e[0].kind, msgs::EventKind::kFaultRaised);
  EXPECT_EQ(e[0].fault, FaultCode::kPlannerOverrun);
  EXPECT_EQ(e[0].severity, msgs::Severity::kWarning);
  EXPECT_FLOAT_EQ(e[0].value, 2.0F);
  EXPECT_EQ(e[1].kind, msgs::EventKind::kFaultCleared);
}

TEST_F(FaultMonitorTest, NoneIsNeverActive) {
  run(nominal(), 1);
  EXPECT_FALSE(monitor.active(FaultCode::kNone));
}

TEST_F(FaultMonitorTest, GnssLostAfterTimeout) {
  FaultInputs in = nominal();
  in.new_gnss_fix = false;
  run(in, 99);  // 0.99 s: not yet
  EXPECT_FALSE(monitor.active(FaultCode::kGnssLost));
  run(in, 3);
  EXPECT_TRUE(monitor.active(FaultCode::kGnssLost));
  EXPECT_TRUE(monitor.abort_required());
  run(nominal(), 1);
  EXPECT_FALSE(monitor.active(FaultCode::kGnssLost));
}

TEST_F(FaultMonitorTest, AltimeterInvalidOnlyLowAndAirborneAndPersistent) {
  FaultInputs in = nominal();
  in.altimeter_valid = false;
  in.height_m = 90.0;  // above the check height: out of range is expected
  run(in, 200);
  EXPECT_FALSE(monitor.active(FaultCode::kAltimeterInvalid));
  in.height_m = 10.0;
  run(in, 49);
  EXPECT_FALSE(monitor.active(FaultCode::kAltimeterInvalid));
  run(in, 2);
  EXPECT_TRUE(monitor.active(FaultCode::kAltimeterInvalid));
  EXPECT_FALSE(monitor.abort_required());  // warning only: GNSS still covers height
}

TEST_F(FaultMonitorTest, EnginePressureMismatchAfterSettle) {
  FaultInputs in = nominal();
  in.measured_throttle = 0.1;
  in.engine_on_time_s = 0.5;  // still igniting: not checked
  run(in, 200);
  EXPECT_FALSE(monitor.active(FaultCode::kEnginePressure));
  in.engine_on_time_s = 5.0;
  run(in, 51);
  EXPECT_TRUE(monitor.active(FaultCode::kEnginePressure));
  EXPECT_TRUE(monitor.abort_required());
}

TEST_F(FaultMonitorTest, AttitudeLimitInFlightOnly) {
  FaultInputs in = nominal();
  in.tilt_rad = 0.5;
  in.airborne = false;
  run(in, 10);
  EXPECT_FALSE(monitor.active(FaultCode::kAttitudeLimit));
  in.airborne = true;
  run(in, 1);
  EXPECT_TRUE(monitor.active(FaultCode::kAttitudeLimit));
  EXPECT_FLOAT_EQ(drain().back().value, 0.5F);
}

TEST_F(FaultMonitorTest, OverrunWarningClearsAfterOneSecond) {
  FaultInputs in = nominal();
  in.overrun = true;
  run(in, 1);
  EXPECT_TRUE(monitor.active(FaultCode::kLoopOverrun));
  EXPECT_FALSE(monitor.abort_required());
  run(nominal(), 99);
  EXPECT_TRUE(monitor.active(FaultCode::kLoopOverrun));
  run(nominal(), 2);
  EXPECT_FALSE(monitor.active(FaultCode::kLoopOverrun));
}

TEST_F(FaultMonitorTest, PropellantLowLatches) {
  FaultInputs in = nominal();
  in.propellant_kg = 90.0;
  run(in, 1);
  EXPECT_TRUE(monitor.active(FaultCode::kPropellantLow));
  EXPECT_FALSE(monitor.abort_required());
  in.propellant_check = false;
  run(in, 10000);
  EXPECT_TRUE(monitor.active(FaultCode::kPropellantLow));
}

TEST_F(FaultMonitorTest, ExternalSetAndClear) {
  monitor.set(FaultCode::kLockstepLost, true, 2.0F, events);
  monitor.set(FaultCode::kLockstepLost, true, 2.0F, events);  // no duplicate event
  EXPECT_TRUE(monitor.active(FaultCode::kLockstepLost));
  EXPECT_EQ(monitor.active_mask(), 1U << 6U);
  monitor.set(FaultCode::kLockstepLost, false, 0.0F, events);
  monitor.set(FaultCode::kNone, true, 0.0F, events);  // ignored
  EXPECT_EQ(monitor.active_mask(), 0U);
  EXPECT_EQ(drain().size(), 2U);
}

// --- CycleStats ------------------------------------------------------------------------------

TEST(CycleStats, TracksLastMaxMeanOverrunsAndPercentiles) {
  CycleStats s(10'000'000);  // 10 ms budget
  EXPECT_EQ(s.percentile_us(0.5), 0U);
  for (int i = 1; i <= 100; ++i) {
    s.record(static_cast<std::uint64_t>(i) * 1000U);  // 1..100 us
  }
  s.record(12'000'000);  // one 12 ms overrun
  EXPECT_EQ(s.count(), 101U);
  EXPECT_EQ(s.last_ns(), 12'000'000U);
  EXPECT_EQ(s.max_ns(), 12'000'000U);
  EXPECT_EQ(s.overruns(), 1U);
  EXPECT_EQ(s.percentile_us(0.5), 52U);  // bin upper edge
  EXPECT_EQ(s.percentile_us(0.0), 2U);
  EXPECT_EQ(s.percentile_us(1.0), CycleStats::kBins);
  EXPECT_NEAR(s.mean_us(), (5050.0 + 12000.0) / 101.0, 1e-9);
  EXPECT_EQ(CycleStats::to_us(1), 1U);
  EXPECT_EQ(CycleStats::to_us(0), 0U);
  EXPECT_EQ(CycleStats::to_us(1500), 2U);
}

TEST(CycleStats, RemembersWhatTheSlowestCycleWasDoing) {
  CycleStats s(10'000'000);
  const auto divert = static_cast<std::uint8_t>(msgs::FlightMode::kDivert);
  const auto hover = static_cast<std::uint8_t>(msgs::FlightMode::kHover);
  s.record(800'000, 1'000'000, hover, 0);
  s.record(3'400'000, 16'020'000, divert, 12);  // a first-plan cycle
  s.record(900'000, 17'000'000, divert, 4);
  s.record(3'400'000, 18'000'000, divert, 4);  // as slow: the first one is kept
  EXPECT_EQ(s.max_ns(), 3'400'000U);
  EXPECT_EQ(s.max_met_us(), 16'020'000U);
  EXPECT_EQ(s.max_mode(), divert);
  EXPECT_EQ(s.max_planner_units(), 12);
}

// --- Stage-3 faults of measurement management (docs/fdir.md section 3) -----------------------

/// Management on, three units of each kind, nothing isolated.
FaultInputs managed() {
  FaultInputs in = FaultMonitorTest::nominal_inputs();
  in.management.enabled = true;
  in.management.set_status.fill(msgs::SensorSetStatus::kTriplex);
  return in;
}

TEST_F(FaultMonitorTest, ManagementOffRaisesNoStage3Fault) {
  FaultInputs in = nominal();
  // Whatever the record says, management off is the stage-2 path (FDIR-1).
  in.management.set_status.fill(msgs::SensorSetStatus::kDuplexDisagree);
  in.management.monitor_flags = 1;
  run(in, 100);
  EXPECT_EQ(monitor.active_mask(), 0U);
  in.management.set_status.fill(msgs::SensorSetStatus::kSimplex);
  run(in, 100);
  EXPECT_EQ(monitor.active_mask(), 0U);
  EXPECT_FALSE(monitor.navigation_redundancy_low());
}

TEST_F(FaultMonitorTest, TriplexAndDuplexRaiseNothing) {
  FaultInputs in = managed();
  run(in, 100);
  in.management.set_status = {msgs::SensorSetStatus::kDuplex, msgs::SensorSetStatus::kDuplex,
                              msgs::SensorSetStatus::kDuplex};
  in.management.any_isolated = {true, true, true};
  run(in, 100);
  EXPECT_EQ(monitor.active_mask(), 0U);
  EXPECT_TRUE(events.empty());
}

TEST_F(FaultMonitorTest, DisagreementsRaiseTheirKindsFault) {
  const std::array<std::pair<std::size_t, FaultCode>, 3> kinds{{
      {kImuKind, FaultCode::kImuDisagree},
      {kGnssKind, FaultCode::kGnssDisagree},
      {kAltimeterKind, FaultCode::kAltimeterDisagree},
  }};
  for (const auto& [kind, code] : kinds) {
    FaultMonitor m{config, 0.7};
    EventQueue q;
    FaultInputs in = managed();
    in.management.set_status.at(kind) = msgs::SensorSetStatus::kDuplexDisagree;
    in.management.statistic.at(kind) = 1.75;
    m.update(in, q);
    ASSERT_TRUE(m.active(code)) << msgs::to_string(code);
    const auto e = q.pop();
    ASSERT_TRUE(e.has_value());
    EXPECT_EQ(e->fault, code);
    EXPECT_EQ(e->value, 1.75F);
    // IMU and GNSS abort; the altimeters warn (docs/fdir.md section 3.6).
    const bool aborts = code != FaultCode::kAltimeterDisagree;
    EXPECT_EQ(m.abort_required(), aborts);
    EXPECT_EQ(e->severity, aborts ? msgs::Severity::kCritical : msgs::Severity::kWarning);
    // Agreeing again (DUPLEX) clears it after the default clear time.
    in.management.set_status.at(kind) = msgs::SensorSetStatus::kDuplex;
    for (int i = 0; i < 49; ++i) {
      m.update(in, q);
    }
    EXPECT_TRUE(m.active(code));
    m.update(in, q);
    EXPECT_FALSE(m.active(code));
  }
}

// GNSS_DISAGREE and ALTIMETER_DISAGREE wait the tie-break's decision time (FDIR-7); a pair the
// tie-break settles first (DUPLEX_DISAGREE, then SIMPLEX) raises nothing. IMU_DISAGREE does
// not wait: the IMUs have no tie-break.
TEST_F(FaultMonitorTest, ReceiverAndAltimeterDisagreementsWaitForTheTieBreak) {
  EXPECT_DOUBLE_EQ(tie_break_decision_s(5, 3, 10.0), 0.7);
  EXPECT_DOUBLE_EQ(tie_break_decision_s(10, 5, 100.0), 0.14);
  const std::array<std::pair<std::size_t, FaultCode>, 2> kinds{{
      {kGnssKind, FaultCode::kGnssDisagree},
      {kAltimeterKind, FaultCode::kAltimeterDisagree},
  }};
  for (const auto& [kind, code] : kinds) {
    FaultMonitor m{config, 0.7};
    EventQueue q;
    FaultInputs in = managed();
    in.management.gnss_disagree_raise_s = 0.7;
    in.management.altimeter_disagree_raise_s = 0.14;
    const int frames = kind == kGnssKind ? 70 : 14;
    in.management.set_status.at(kind) = msgs::SensorSetStatus::kDuplexDisagree;
    for (int i = 0; i < frames - 2; ++i) {
      m.update(in, q);
    }
    EXPECT_FALSE(m.active(code)) << msgs::to_string(code);
    // Settled: one unit isolated, the other left alone. No disagreement fault.
    in.management.set_status.at(kind) = msgs::SensorSetStatus::kSimplex;
    in.management.any_isolated.at(kind) = true;
    m.update(in, q);
    EXPECT_FALSE(m.active(code)) << msgs::to_string(code);
    // Not settled: raised once DUPLEX_DISAGREE has lasted the raise time (a frame of slack
    // for the summed 0.01 s steps).
    in.management.set_status.at(kind) = msgs::SensorSetStatus::kDuplexDisagree;
    in.management.any_isolated.at(kind) = false;
    for (int i = 0; i < frames - 2; ++i) {
      m.update(in, q);
    }
    EXPECT_FALSE(m.active(code)) << msgs::to_string(code);
    m.update(in, q);
    m.update(in, q);
    m.update(in, q);
    EXPECT_TRUE(m.active(code)) << msgs::to_string(code);
  }
  // The IMUs' raise time is not the receivers': one frame.
  FaultMonitor m{config, 0.7};
  EventQueue q;
  FaultInputs in = managed();
  in.management.gnss_disagree_raise_s = 0.7;
  in.management.altimeter_disagree_raise_s = 0.14;
  in.management.set_status.at(kImuKind) = msgs::SensorSetStatus::kDuplexDisagree;
  m.update(in, q);
  EXPECT_TRUE(m.active(FaultCode::kImuDisagree));
}

TEST_F(FaultMonitorTest, RedundancyLowOnOneUnitOrNoneWithAnIsolation) {
  FaultInputs in = managed();
  in.management.set_status.at(kGnssKind) = msgs::SensorSetStatus::kSimplex;
  monitor.update(in, events);
  EXPECT_TRUE(monitor.active(FaultCode::kSensorRedundancyLow));
  EXPECT_TRUE(monitor.navigation_redundancy_low());
  EXPECT_FALSE(monitor.abort_required());
  EXPECT_TRUE(monitor.blocks_flight_commands());
  const auto e = events.pop();
  ASSERT_TRUE(e.has_value());
  EXPECT_EQ(e->severity, msgs::Severity::kWarning);
  EXPECT_EQ(e->value, static_cast<float>(msgs::SensorSetStatus::kSimplex));
  // The worst kind's status is the value.
  FaultMonitor m{config, 0.7};
  EventQueue q;
  in.management.set_status.at(kImuKind) = msgs::SensorSetStatus::kNone;
  in.management.any_isolated.at(kImuKind) = true;
  m.update(in, q);
  EXPECT_EQ(q.pop()->value, static_cast<float>(msgs::SensorSetStatus::kNone));
}

TEST_F(FaultMonitorTest, RedundancyLowClearsAfterTheDefaultClearTime) {
  FaultInputs in = managed();
  in.management.set_status.at(kGnssKind) = msgs::SensorSetStatus::kSimplex;
  monitor.update(in, events);
  ASSERT_TRUE(monitor.active(FaultCode::kSensorRedundancyLow));
  in.management.set_status.at(kGnssKind) = msgs::SensorSetStatus::kDuplex;
  run(in, 49);
  EXPECT_TRUE(monitor.active(FaultCode::kSensorRedundancyLow));
  // The divert's abandon reads the condition, not the filtered fault.
  EXPECT_FALSE(monitor.navigation_redundancy_low());
  monitor.update(in, events);
  EXPECT_FALSE(monitor.active(FaultCode::kSensorRedundancyLow));
}

TEST_F(FaultMonitorTest, ImusAndReceiversCountAtEveryHeight) {
  // Above altimeter_check_below_m (altimeter_expected false) only the altimeters stop
  // counting (docs/fdir.md section 3.6).
  for (const std::size_t kind : {kImuKind, kGnssKind}) {
    FaultMonitor m{config, 0.7};
    EventQueue q;
    FaultInputs in = managed();
    in.altimeter_expected = false;
    in.management.set_status.at(kind) = msgs::SensorSetStatus::kSimplex;
    m.update(in, q);
    EXPECT_TRUE(m.active(FaultCode::kSensorRedundancyLow)) << kind;
    EXPECT_TRUE(m.navigation_redundancy_low()) << kind;
  }
}

TEST_F(FaultMonitorTest, EveryUnitSilentTogetherIsNoRedundancyLoss) {
  // No usable unit and none isolated: the samples stopped together (a GNSS outage, the
  // altimeters out of range). The kind's stage-2 fault covers it.
  FaultInputs in = managed();
  in.management.set_status.fill(msgs::SensorSetStatus::kNone);
  run(in, 10);
  EXPECT_FALSE(monitor.active(FaultCode::kSensorRedundancyLow));
}

TEST_F(FaultMonitorTest, OneAltimeterLeftCountsOnlyWhereTheyReturn) {
  FaultInputs in = managed();
  in.management.set_status.at(kAltimeterKind) = msgs::SensorSetStatus::kSimplex;
  in.altimeter_expected = false;
  run(in, 10);
  EXPECT_FALSE(monitor.active(FaultCode::kSensorRedundancyLow));
  in.altimeter_expected = true;
  monitor.update(in, events);
  EXPECT_TRUE(monitor.active(FaultCode::kSensorRedundancyLow));
  // An altimeter alone does not abandon a divert (docs/fdir.md section 3.6).
  EXPECT_FALSE(monitor.navigation_redundancy_low());
}

TEST_F(FaultMonitorTest, NavMonitorFollowsTheFlagsAndBlocksLandAtOnly) {
  FaultInputs in = managed();
  in.management.monitor_flags = 0x5;
  monitor.update(in, events);
  EXPECT_TRUE(monitor.active(FaultCode::kNavMonitor));
  EXPECT_EQ(events.pop()->value, 5.0F);
  EXPECT_FALSE(monitor.abort_required());
  EXPECT_FALSE(monitor.blocks_flight_commands());
  EXPECT_TRUE(monitor.blocks_land_at());
  // Cleared after the flags have stayed clear for the default clear time: a flag flickering at
  // its limit neither chatters nor opens LAND_AT for a frame.
  in.management.monitor_flags = 0;
  run(in, 49);
  EXPECT_TRUE(monitor.active(FaultCode::kNavMonitor));
  in.management.monitor_flags = 0x1;
  monitor.update(in, events);
  in.management.monitor_flags = 0;
  run(in, 49);
  EXPECT_TRUE(monitor.active(FaultCode::kNavMonitor));
  monitor.update(in, events);
  EXPECT_FALSE(monitor.active(FaultCode::kNavMonitor));
}

}  // namespace
}  // namespace hoverslam
