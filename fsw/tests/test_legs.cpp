// LegSensors and TouchdownJudge (docs/fdir.md section 3.8, FDIR-11): debounce, the arming
// rule, the exclusion above the touchdown zone, disqualification, and the touchdown
// combinations, cycle by cycle.

#include <cstddef>
#include <cstdint>

#include <gtest/gtest.h>

#include "hoverslam/config.hpp"
#include "hoverslam/legs.hpp"

namespace hoverslam {
namespace {

constexpr double kDt = 0.01;

LegSensors::Raw raw_with(std::uint32_t closed_mask) {
  LegSensors::Raw raw{};
  for (std::size_t i = 0; i < raw.size(); ++i) {
    raw.at(i) = (closed_mask & (1U << i)) != 0U;
  }
  return raw;
}

void feed(LegSensors& legs, std::uint32_t closed_mask, int cycles) {
  for (int i = 0; i < cycles; ++i) {
    legs.update(raw_with(closed_mask));
  }
}

class LegSensorsTest : public ::testing::Test {
 protected:
  LegsConfig config;  // debounce_cycles 5, legs_required 2
  LegSensors legs{config, 4};

  /// Liftoff: every switch reads open once, so every leg is armed.
  void lift_off() {
    legs.start_flight();
    feed(legs, 0U, 1);
  }
};

TEST_F(LegSensorsTest, AClosureCountsAfterTheDebounce) {
  lift_off();
  feed(legs, 0b0001U, config.debounce_cycles - 1);
  EXPECT_EQ(legs.closed(), 0);
  feed(legs, 0b0001U, 1);
  EXPECT_EQ(legs.closed(), 1);
  EXPECT_EQ(legs.closed_mask(), 0b0001U);
  EXPECT_FALSE(legs.down());
  feed(legs, 0b0011U, config.debounce_cycles);
  EXPECT_EQ(legs.closed(), 2);
  EXPECT_TRUE(legs.down());
}

TEST_F(LegSensorsTest, ASpuriousClosureShorterThanTheDebounceChangesNothing) {
  // Catalogue case L1: a 20 ms closure in flight.
  lift_off();
  for (int k = 0; k < 10; ++k) {
    feed(legs, 0b1111U, 2);
    EXPECT_EQ(legs.closed(), 0);
    feed(legs, 0U, 1);
  }
  EXPECT_EQ(legs.debounced(), 0U);
}

TEST_F(LegSensorsTest, AnOpenReadDropsALegAtOnce) {
  lift_off();
  feed(legs, 0b0011U, config.debounce_cycles);
  ASSERT_EQ(legs.closed(), 2);
  feed(legs, 0b0001U, 1);
  EXPECT_EQ(legs.closed(), 1);
  feed(legs, 0b0011U, config.debounce_cycles - 1);
  EXPECT_EQ(legs.closed(), 1);  // debounced again from the start
  feed(legs, 0b0011U, 1);
  EXPECT_EQ(legs.closed(), 2);
}

TEST_F(LegSensorsTest, ASwitchClosedSinceThePadNeverCounts) {
  // Legs 0 and 1 read closed on the pad and never open (stuck closed): debounced, but not
  // armed, so they count for nothing; legs 2 and 3 open at liftoff and count when they close.
  feed(legs, 0b1111U, 20);
  legs.start_flight();
  feed(legs, 0b0011U, 100);
  EXPECT_EQ(legs.debounced(), 0b0011U);
  EXPECT_EQ(legs.closed(), 0);
  feed(legs, 0b1111U, config.debounce_cycles);
  EXPECT_EQ(legs.closed(), 2);
  EXPECT_EQ(legs.closed_mask(), 0b1100U);
  // A new flight disarms them all again until they read open.
  legs.start_flight();
  feed(legs, 0b1111U, config.debounce_cycles);
  EXPECT_EQ(legs.closed(), 0);
}

TEST_F(LegSensorsTest, ALegClosedAboveTheZoneIsExcludedUntilItOpens) {
  // A switch that closes (debounced) while the estimated base is at or above
  // stuck_closed_height_m is stuck closed, or the estimate is high: it neither counts nor is
  // available until it reads open, wherever the estimate goes meanwhile.
  lift_off();
  legs.set_above_zone(true);
  feed(legs, 0b0001U, config.debounce_cycles);
  legs.set_above_zone(true);
  EXPECT_EQ(legs.excluded(), 0b0001U);
  EXPECT_EQ(legs.closed(), 0);
  EXPECT_EQ(legs.qualified(), 3);
  legs.set_above_zone(false);  // the descent reaches the zone, the switch still closed
  feed(legs, 0b0001U, 100);
  legs.set_above_zone(false);
  EXPECT_EQ(legs.closed(), 0);
  EXPECT_EQ(legs.excluded(), 0b0001U);
  // Closing below the zone counts; the excluded leg is readmitted once it has read open.
  feed(legs, 0b0011U, config.debounce_cycles);
  EXPECT_EQ(legs.closed_mask(), 0b0010U);
  feed(legs, 0b0010U, 1);
  EXPECT_EQ(legs.excluded(), 0U);
  EXPECT_EQ(legs.qualified(), 4);
  feed(legs, 0b0011U, config.debounce_cycles);
  EXPECT_EQ(legs.closed(), 2);
  // Every leg closed above the zone: none available, the legs are out of use.
  legs.set_above_zone(true);
  feed(legs, 0b1111U, config.debounce_cycles);
  legs.set_above_zone(true);
  EXPECT_EQ(legs.qualified(), 0);
  EXPECT_FALSE(legs.in_use());
  legs.start_flight();
  EXPECT_EQ(legs.excluded(), 0U);
}

TEST_F(LegSensorsTest, ADisqualifiedLegCountsNoMore) {
  lift_off();
  feed(legs, 0b0111U, config.debounce_cycles);
  ASSERT_EQ(legs.closed(), 3);
  legs.disqualify(0b0010U);
  EXPECT_EQ(legs.closed(), 2);  // at once, without another update
  EXPECT_EQ(legs.qualified(), 3);
  EXPECT_TRUE(legs.in_use());
  legs.disqualify(0b0101U);
  EXPECT_EQ(legs.qualified(), 1);
  EXPECT_FALSE(legs.in_use());  // fewer than legs_required left
  EXPECT_EQ(legs.closed(), 0);
  // Bits past leg_count are ignored; disqualification lasts beyond start_flight().
  legs.disqualify(0xF0U);
  EXPECT_EQ(legs.disqualified(), 0b0111U);
  legs.start_flight();
  EXPECT_EQ(legs.disqualified(), 0b0111U);
}

class TouchdownJudgeTest : public ::testing::Test {
 protected:
  TouchdownConfig touchdown;  // height 0.15 m, speed 0.25 m/s, 5 cycles
  LegsConfig config;          // legs_required 2, touchdown_disagree_s 0.5, stuck height 1 m
  LegSensors legs{config, 4};
  TouchdownJudge judge{touchdown, config};

  void SetUp() override {
    legs.start_flight();
    feed(legs, 0U, 1);
  }
  void close_legs(std::uint32_t mask) { feed(legs, mask, config.debounce_cycles); }
  TouchdownBasis step(bool estimate_down, bool stalled, double height, double vz,
                      bool descending = true) {
    return judge.update(descending, estimate_down, stalled, height, vz, legs, kDt);
  }
};

TEST_F(TouchdownJudgeTest, TheEstimateAloneNeverCutsTheEngine) {
  // FDIR-11: the estimate says down, the legs do not. After touchdown_disagree_s (50 cycles),
  // TOUCHDOWN_DISAGREE once; never a touchdown.
  int raised = 0;
  for (int i = 1; i <= 300; ++i) {
    EXPECT_EQ(step(true, false, 0.05, 0.0), TouchdownBasis::kNone) << i;
    if (judge.disagree_raised()) {
      ++raised;
      EXPECT_EQ(i, 50);
    }
  }
  EXPECT_EQ(raised, 1);
  EXPECT_TRUE(judge.disagree());
}

TEST_F(TouchdownJudgeTest, TheEstimateAndOneLegTouchDown) {
  // The estimate route: the stage-2 confirmation and one closed leg (kEstimateLegs). A second
  // switch need not close while the engine still carries the weight.
  close_legs(0b0001U);
  EXPECT_EQ(step(true, false, 0.05, 0.0), TouchdownBasis::kEstimateAndLegs);
  EXPECT_FALSE(judge.disagree());
}

TEST_F(TouchdownJudgeTest, ASingleClosureWithTheEstimateNotDownDoesNotCut) {
  // One switch closed in the last metre, spurious or not: without the estimate's confirmation
  // it cuts nothing, stopped, stalled, or neither.
  close_legs(0b0100U);
  for (int i = 0; i < 300; ++i) {
    EXPECT_EQ(step(false, false, 0.5, 0.0), TouchdownBasis::kNone) << i;
    EXPECT_EQ(step(false, true, 0.5, 0.0), TouchdownBasis::kNone) << i;
  }
  EXPECT_FALSE(judge.disagree());
}

TEST_F(TouchdownJudgeTest, TheRoutesThatDoNotTrustTheEstimateNeedTwoLegs) {
  // The estimate high: the descent stopped, or stalled (F3), confirms on legs_required legs.
  close_legs(0b0001U);
  for (int i = 0; i < 2 * touchdown.confirm_cycles; ++i) {
    EXPECT_EQ(step(false, false, 0.5, 0.0), TouchdownBasis::kNone);
    EXPECT_EQ(step(false, true, 0.5, 0.0), TouchdownBasis::kNone);
  }
  close_legs(0b1001U);
  EXPECT_EQ(step(false, true, 0.5, 0.0), TouchdownBasis::kStallAndLegs);
  EXPECT_EQ(step(false, false, 0.5, 0.0), TouchdownBasis::kLegs);
}

TEST_F(TouchdownJudgeTest, ALegStuckClosedFromThePadOrAboveTheZoneDoesNotCount) {
  // Leg 0 stuck closed from the pad, leg 1 stuck closed since 3 m up: at the ground with the
  // estimate down neither is the leg contact the estimate route needs.
  legs.start_flight();
  feed(legs, 0b0001U, 20);  // leg 0 never reads open
  legs.set_above_zone(true);
  close_legs(0b0011U);
  legs.set_above_zone(true);
  legs.set_above_zone(false);
  for (int i = 0; i < 49; ++i) {
    feed(legs, 0b0011U, 1);
    EXPECT_EQ(step(true, false, 0.05, 0.0), TouchdownBasis::kNone) << i;
  }
  feed(legs, 0b0011U, 1);
  EXPECT_EQ(step(true, false, 0.05, 0.0), TouchdownBasis::kNone);
  EXPECT_TRUE(judge.disagree_raised());  // the estimate says down, no leg does
  // A working leg closing then cuts.
  close_legs(0b0111U);
  EXPECT_EQ(step(true, false, 0.05, 0.0), TouchdownBasis::kEstimateAndLegs);
}

TEST_F(TouchdownJudgeTest, LegsClosedUnderAnEstimateHighAboveTheZoneLeaveTheStall) {
  // The estimate more than stuck_closed_height_m high at the ground: every leg closes above
  // the zone and is excluded, the legs go out of use, and F3 alone confirms.
  legs.set_above_zone(true);
  close_legs(0b1111U);
  legs.set_above_zone(true);
  ASSERT_FALSE(legs.in_use());
  EXPECT_EQ(step(false, false, 1.4, 0.0), TouchdownBasis::kNone);
  EXPECT_EQ(step(false, true, 1.4, 0.0), TouchdownBasis::kStall);
}

TEST_F(TouchdownJudgeTest, TheEstimateAndTwoLegsTouchDown) {
  close_legs(0b0101U);
  EXPECT_EQ(step(true, false, 0.05, 0.0), TouchdownBasis::kEstimateAndLegs);
  EXPECT_FALSE(judge.disagree());
}

TEST_F(TouchdownJudgeTest, TwoLegsWithTheEstimateHighConfirmOnceStopped) {
  // The reverse disagreement: two legs closed, the estimate above its confirmation height
  // (an over-read). Not while sinking; once |vz| has been below touchdown.speed_mps for
  // confirm_cycles, on the legs, with TOUCHDOWN_DISAGREE.
  close_legs(0b0011U);
  EXPECT_EQ(step(false, false, 0.5, -0.5), TouchdownBasis::kNone);
  for (int i = 1; i < touchdown.confirm_cycles; ++i) {
    EXPECT_EQ(step(false, false, 0.5, -0.1), TouchdownBasis::kNone);
  }
  EXPECT_EQ(step(false, false, 0.5, -0.1), TouchdownBasis::kLegs);
  EXPECT_TRUE(judge.disagree_raised());
  EXPECT_TRUE(judge.disagree());
}

TEST_F(TouchdownJudgeTest, TwoLegsAboveTheStuckClosedHeightDoNot) {
  // Above [legs] stuck_closed_height_m the closed legs are the leg FDIR's (STUCK_CLOSED).
  close_legs(0b0011U);
  for (int i = 0; i < 100; ++i) {
    EXPECT_EQ(step(false, false, config.stuck_closed_height_m + 0.1, 0.0), TouchdownBasis::kNone);
  }
  EXPECT_FALSE(judge.disagree());
}

TEST_F(TouchdownJudgeTest, TheStalledDescentNeedsTheLegsWhileTheyAreInUse) {
  close_legs(0b0011U);
  EXPECT_EQ(step(false, true, 0.4, 0.0), TouchdownBasis::kStallAndLegs);
  // Not above stuck_closed_height_m: those closed legs are the leg FDIR's.
  EXPECT_EQ(step(false, true, config.stuck_closed_height_m + 0.1, 0.0), TouchdownBasis::kNone);
}

TEST_F(TouchdownJudgeTest, TheStalledDescentStandsInOnceTheLegsHaveDisagreed) {
  // Every switch stuck open (L4): the stall alone does not cut while the legs are in use and
  // agree; once the estimate has said down for touchdown_disagree_s without them, it does.
  EXPECT_EQ(step(false, true, 0.4, 0.0), TouchdownBasis::kNone);
  for (int i = 0; i < 49; ++i) {
    EXPECT_EQ(step(true, true, 0.05, 0.0), TouchdownBasis::kNone);
  }
  EXPECT_EQ(step(true, true, 0.05, 0.0), TouchdownBasis::kStall);
  EXPECT_TRUE(judge.disagree_raised());
}

TEST_F(TouchdownJudgeTest, TheStalledDescentStandsInWhenTooFewLegsRemain) {
  legs.disqualify(0b0111U);  // one qualified leg left
  ASSERT_FALSE(legs.in_use());
  EXPECT_EQ(step(false, true, 0.4, 0.0), TouchdownBasis::kStall);
  // The estimate alone still does not, and raises no disagreement: the legs are not in use.
  for (int i = 0; i < 100; ++i) {
    EXPECT_EQ(step(true, false, 0.05, 0.0), TouchdownBasis::kNone);
  }
  EXPECT_FALSE(judge.disagree());
}

TEST_F(TouchdownJudgeTest, NothingOutsideADescent) {
  close_legs(0b1111U);
  for (int i = 0; i < 100; ++i) {
    EXPECT_EQ(step(true, true, 0.0, 0.0, /*descending=*/false), TouchdownBasis::kNone);
  }
  EXPECT_FALSE(judge.disagree());
}

TEST_F(TouchdownJudgeTest, TheDisagreementLastsTheFlight) {
  for (int i = 0; i < 50; ++i) {
    (void)step(true, false, 0.05, 0.0);
  }
  ASSERT_TRUE(judge.disagree());
  judge.reset();  // a mode change
  EXPECT_TRUE(judge.disagree());
  EXPECT_EQ(step(false, true, 0.4, 0.0), TouchdownBasis::kStall);
  judge.start_flight();
  EXPECT_FALSE(judge.disagree());
  EXPECT_EQ(step(false, true, 0.4, 0.0), TouchdownBasis::kNone);
}

TEST_F(TouchdownJudgeTest, AnInterruptedDisagreementStartsOver) {
  for (int i = 0; i < 49; ++i) {
    (void)step(true, false, 0.05, 0.0);
  }
  (void)step(false, false, 0.05, -0.4);  // the estimate no longer says down
  for (int i = 0; i < 49; ++i) {
    (void)step(true, false, 0.05, 0.0);
    EXPECT_FALSE(judge.disagree());
  }
  (void)step(true, false, 0.05, 0.0);
  EXPECT_TRUE(judge.disagree());
}

}  // namespace
}  // namespace hoverslam
