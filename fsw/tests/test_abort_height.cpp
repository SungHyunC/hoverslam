// The abort's lower-height rule (docs/fdir.md section 4.3, AbortHeightRule) and the heights it
// compares.

#include <optional>

#include <gtest/gtest.h>

#include "hoverslam/abort_height.hpp"
#include "hoverslam/config.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/sensor_units.hpp"
#include "support/repo_config.hpp"

namespace hoverslam {
namespace {

AbortConfig config() {
  AbortConfig c;
  c.height_disagree_fixes = 10;
  c.height_disagree_gate_m = 4.0;
  c.commit_height_m = 8.0;
  return c;
}

/// Feeds `fixes` cycles with a new fix each: GNSS, altimeter and estimate heights as given.
double feed(AbortHeightRule& rule, int fixes, double gnss, double altimeter, double estimate) {
  double offset = 0.0;
  for (int i = 0; i < fixes; ++i) {
    offset = rule.update(gnss, altimeter, estimate);
  }
  return offset;
}

TEST(AbortHeightRule, NothingBeforeAFullWindowNorWithinTheGate) {
  AbortHeightRule rule(config());
  // A 9 m disagreement over nine fixes: the window is not full yet.
  EXPECT_EQ(feed(rule, 9, 29.0, 20.0, 29.0), 0.0);
  EXPECT_FALSE(rule.engaged());
  // A fault-free spread: fixes alternating 3.5 m above and below the altimeter, mean 0.
  AbortHeightRule quiet(config());
  for (int i = 0; i < 40; ++i) {
    EXPECT_EQ(quiet.update(20.0 + ((i % 2 == 0) ? 3.5 : -3.5), 20.0, 20.0), 0.0);
  }
  EXPECT_FALSE(quiet.engaged());
}

TEST(AbortHeightRule, GnssReadingHighFliesTheAltimeter) {
  // GNSS 8 m high and the estimate with it: the altimeter is the lower source.
  AbortHeightRule rule(config());
  EXPECT_DOUBLE_EQ(feed(rule, 10, 28.0, 20.0, 28.0), -8.0);
  EXPECT_TRUE(rule.engaged());
  EXPECT_DOUBLE_EQ(rule.disagreement_m(), 8.0);
  // Between fixes the altimeter sample alone moves it, through the held mean.
  EXPECT_DOUBLE_EQ(rule.update(std::nullopt, 19.0, 27.5), -8.5);
}

TEST(AbortHeightRule, AnAltimeterReadingLongFliesGnssLevel) {
  // The altimeter 8 m long (R3): GNSS is the lower source, at the altimeter's level minus the
  // mean difference. An estimate that gated the altimeter (at the GNSS level) is not moved; one
  // halfway up is brought down to the GNSS level.
  AbortHeightRule rule(config());
  EXPECT_DOUBLE_EQ(feed(rule, 10, 20.0, 28.0, 20.0), 0.0);
  EXPECT_TRUE(rule.engaged());
  EXPECT_DOUBLE_EQ(rule.update(std::nullopt, 28.0, 24.0), -4.0);
}

TEST(AbortHeightRule, NeverRaisesTheFlownHeight) {
  // The estimate already below both sources: the rule never lifts it (an under-read only costs
  // time).
  AbortHeightRule rule(config());
  EXPECT_DOUBLE_EQ(feed(rule, 10, 28.0, 20.0, 15.0), 0.0);
  EXPECT_TRUE(rule.engaged());
}

TEST(AbortHeightRule, WithoutAnAltimeterTheOffsetHolds) {
  AbortHeightRule rule(config());
  ASSERT_DOUBLE_EQ(feed(rule, 10, 28.0, 20.0, 28.0), -8.0);
  EXPECT_DOUBLE_EQ(rule.update(28.0, std::nullopt, 27.0), -8.0);
  EXPECT_DOUBLE_EQ(rule.update(std::nullopt, std::nullopt, 26.0), -8.0);
  rule.reset();
  EXPECT_EQ(rule.offset(), 0.0);
  EXPECT_FALSE(rule.engaged());
}

// The commit height bounds the rule (FDIR-14): just above 8 m a disagreement may switch the
// source; just below it, it leaves the source unchanged.
TEST(AbortHeightRule, JustAboveTheCommitHeightTheSourceMaySwitch) {
  AbortHeightRule rule(config());
  EXPECT_DOUBLE_EQ(feed(rule, 10, 16.2, 8.2, 16.2), -8.0);
  EXPECT_TRUE(rule.engaged());
}

TEST(AbortHeightRule, JustBelowTheCommitHeightADisagreementChangesNothing) {
  AbortHeightRule rule(config());
  EXPECT_EQ(feed(rule, 10, 7.8 + 8.0, 7.8, 7.8), 0.0);
  EXPECT_EQ(feed(rule, 20, 7.0 + 8.0, 7.0, 7.0), 0.0);
  EXPECT_EQ(rule.offset(), 0.0);
}

TEST(AbortHeightRule, OnceCommittedTheOffsetIsFrozen) {
  // Engaged above commit, then the flown height passes below it: the offset stays as it was,
  // whatever the sources do next.
  AbortHeightRule rule(config());
  ASSERT_DOUBLE_EQ(feed(rule, 10, 20.0, 12.0, 20.0), -8.0);
  // Flown 8.0 m before this cycle: not committed; the altimeter moves the offset (flown 7.9 m).
  EXPECT_DOUBLE_EQ(rule.update(std::nullopt, 7.9, 16.0), 7.9 - 16.0);
  // Flown 7.8 m before this cycle: committed, and nothing moves it any more.
  EXPECT_DOUBLE_EQ(rule.update(std::nullopt, 3.0, 15.9), 7.9 - 16.0);
  EXPECT_DOUBLE_EQ(feed(rule, 10, 30.0, 3.0, 15.8), 7.9 - 16.0);
}

TEST(AbortHeightRule, TheHeightsReferTheSamplesToTheBase) {
  const VehicleConfig v = testing::repo_vehicle();
  SensorSample s;
  const Quat level{};
  // Upright: the antenna at its body height above the base, the altimeter's mount likewise.
  s.gnss_valid = true;
  s.gnss_position_m = {0.0, 0.0, 10.0 + v.com_height_above_base_m + v.gnss_antenna_body_m.z};
  s.altimeter_valid = true;
  s.altimeter_range_m = 10.0 + v.com_height_above_base_m + v.altimeter_mount_body_m.z;
  ASSERT_TRUE(gnss_base_height_m(s, level, v).has_value());
  EXPECT_NEAR(*gnss_base_height_m(s, level, v), 10.0, 1e-12);
  ASSERT_TRUE(altimeter_base_height_m(s, level, v).has_value());
  EXPECT_NEAR(*altimeter_base_height_m(s, level, v), 10.0, 1e-12);
  s.altimeter_valid = false;
  EXPECT_FALSE(altimeter_base_height_m(s, level, v).has_value());
  s.gnss_valid = false;
  EXPECT_FALSE(gnss_base_height_m(s, level, v).has_value());
}


// The window (should-fix 2): one fix of 4.5 m is not a disagreement, however the window is
// counted; the mean is 0 until the window is full.
TEST(AbortHeightRule, ASingleFixBeyondTheGateDoesNotEngage) {
  AbortHeightRule rule(config());
  EXPECT_EQ(rule.update(24.5, 20.0, 20.0), 0.0);
  EXPECT_FALSE(rule.engaged());
  EXPECT_EQ(rule.disagreement_m(), 0.0);
  EXPECT_EQ(feed(rule, 8, 20.0, 20.0, 20.0), 0.0);
  EXPECT_EQ(rule.disagreement_m(), 0.0);  // nine fixes: not yet a window
  EXPECT_EQ(feed(rule, 1, 20.0, 20.0, 20.0), 0.0);
  EXPECT_DOUBLE_EQ(rule.disagreement_m(), 0.45);
  EXPECT_FALSE(rule.engaged());
}

// The gate is 4 m: a full window at 3 m (inside it) engages nothing, 4.5 m does.
TEST(AbortHeightRule, TheGateIsFourMetres) {
  AbortHeightRule inside(config());
  EXPECT_EQ(feed(inside, 20, 23.0, 20.0, 23.0), 0.0);
  EXPECT_FALSE(inside.engaged());
  AbortHeightRule beyond(config());
  EXPECT_DOUBLE_EQ(feed(beyond, 10, 24.5, 20.0, 24.5), -4.5);
  EXPECT_TRUE(beyond.engaged());
}

// The engagement is latched for the descent: the sources agreeing again do not release it, and
// the offset then follows the altimeter alone.
TEST(AbortHeightRule, TheEngagementIsLatched) {
  AbortHeightRule rule(config());
  feed(rule, 10, 28.0, 20.0, 28.0);
  ASSERT_TRUE(rule.engaged());
  EXPECT_DOUBLE_EQ(feed(rule, 10, 20.0, 20.0, 21.0), -1.0);
  EXPECT_EQ(rule.disagreement_m(), 0.0);
  EXPECT_TRUE(rule.engaged());
}

// The commit is latched: once the flown height has gone below 8 m, a flown height back above
// it changes nothing.
TEST(AbortHeightRule, TheCommitIsLatched) {
  AbortHeightRule rule(config());
  EXPECT_DOUBLE_EQ(feed(rule, 10, 15.0, 7.0, 15.0), -8.0);  // engaged; flown 7 m
  EXPECT_DOUBLE_EQ(rule.update(15.0, 7.0, 15.0), -8.0);     // committed
  ASSERT_TRUE(rule.committed());
  EXPECT_DOUBLE_EQ(feed(rule, 20, 40.0, 10.0, 40.0), -8.0);
  EXPECT_TRUE(rule.committed());
}

// The propellant bound: the offset never exceeds the payable metres, the bound only shrinks,
// and a bound of 0 flies the estimate.
TEST(AbortHeightRule, TheOffsetIsBoundedAndTheBoundOnlyShrinks) {
  AbortHeightRule rule(config());
  double offset = 0.0;
  for (int i = 0; i < 10; ++i) {
    offset = rule.update(28.0, 20.0, 28.0, 3.0);
  }
  EXPECT_DOUBLE_EQ(offset, -3.0);
  EXPECT_DOUBLE_EQ(rule.update(28.0, 20.0, 28.0, 5.0), -3.0);  // a larger payable: still 3
  EXPECT_DOUBLE_EQ(rule.bound_m(), 3.0);
  EXPECT_DOUBLE_EQ(rule.update(std::nullopt, std::nullopt, 28.0, 1.0), -1.0);  // shrinks
  EXPECT_EQ(rule.update(28.0, 20.0, 28.0, -2.0), 0.0);  // nothing payable: the estimate
}

}  // namespace
}  // namespace hoverslam
