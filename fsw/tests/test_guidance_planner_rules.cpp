// The planner's two decision rules from #21, each on cases built directly (no flight):
//
// * the acceptance of a solve that stopped before converging (usable_solve_cost): the
//   relaxed dual residual of 1e-5, the primal residual and the relative gap, per status;
// * the failed-solve rule of the window search (keep_shorter_side): a failed solve at the
//   shorter interior point of a re-plan keeps the bracket on the shorter side.
//
// The third rule, the solver's undo of a step that loses accuracy, is tested on the solver
// itself (GuidanceSocp.AStepThatBlowsUpAResidualIsUndone).

#include <array>
#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "hoverslam/guidance/pdg_planner.hpp"
#include "hoverslam/guidance/socp.hpp"

namespace hoverslam::guidance {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

double below(double x) { return std::nextafter(x, 0.0); }
double above(double x) { return std::nextafter(x, kInf); }

// An iterate that passes every acceptance test with room to spare: the residuals and the gap
// of a solve one step from convergence.
constexpr double kCost = 50.0;
constexpr double kGoodPres = 1e-11;
constexpr double kGoodDres = 1e-7;
constexpr double kGoodGap = 1e-9;

constexpr std::array<SocpStatus, 2> kStoppedEarly{SocpStatus::kMaxIterations,
                                                  SocpStatus::kNumericalError};

TEST(GuidancePlannerRules, AcceptanceThresholdsAreTheDocumentedOnes) {
  EXPECT_EQ(kAcceptResidual, 1e-6);
  EXPECT_EQ(kAcceptDualResidual, 1e-5);
  EXPECT_EQ(kAcceptRelGap, 1e-4);
}

TEST(GuidancePlannerRules, AConvergedSolveIsAlwaysUsed) {
  EXPECT_EQ(usable_solve_cost(SocpStatus::kOptimal, kCost, kGoodPres, kGoodDres, kGoodGap), kCost);
  // kOptimal already met the solver's own, tighter tolerances; the acceptance is not
  // re-applied to it.
  EXPECT_EQ(usable_solve_cost(SocpStatus::kOptimal, kCost, 1.0, 1.0, 1.0), kCost);
}

TEST(GuidancePlannerRules, NoIterateIsUsedFromASolveThatNeverRanOrWasInvalid) {
  for (const SocpStatus st :
       {SocpStatus::kNotStarted, SocpStatus::kRunning, SocpStatus::kInvalidProblem}) {
    EXPECT_EQ(usable_solve_cost(st, kCost, kGoodPres, kGoodDres, kGoodGap), kInf)
        << static_cast<int>(st);
    EXPECT_EQ(usable_solve_cost(st, kCost, 0.0, 0.0, 0.0), kInf) << static_cast<int>(st);
  }
}

TEST(GuidancePlannerRules, AnEarlyStopNearTheOptimumIsUsed) {
  for (const SocpStatus st : kStoppedEarly) {
    EXPECT_EQ(usable_solve_cost(st, kCost, kGoodPres, kGoodDres, kGoodGap), kCost)
        << static_cast<int>(st);
    // A negative cost is judged by its magnitude.
    EXPECT_EQ(usable_solve_cost(st, -kCost, kGoodPres, kGoodDres, kGoodGap), -kCost)
        << static_cast<int>(st);
  }
}

// The relaxed dual acceptance (1e-5, was 1e-6): next to the optimum the dual residual stalls
// at 1.0-1.2e-6 while the primal residual and the gap are at 1e-11, and such a solve is used.
TEST(GuidancePlannerRules, TheDualResidualIsAcceptedJustBelowOneInOneHundredThousand) {
  for (const SocpStatus st : kStoppedEarly) {
    SCOPED_TRACE(static_cast<int>(st));
    // The stall that #21 recorded, rejected by the old 1e-6 acceptance.
    EXPECT_EQ(usable_solve_cost(st, kCost, 1e-11, 1.2e-6, kGoodGap), kCost);
    EXPECT_EQ(usable_solve_cost(st, kCost, kGoodPres, below(1e-5), kGoodGap), kCost);
    EXPECT_EQ(usable_solve_cost(st, kCost, kGoodPres, 1e-5, kGoodGap), kInf);
    EXPECT_EQ(usable_solve_cost(st, kCost, kGoodPres, above(1e-5), kGoodGap), kInf);
    // The value a kept 900x step left in the review of #21 (seed 2, tf 3.802 s): rejected.
    EXPECT_EQ(usable_solve_cost(st, kCost, kGoodPres, 2.66e-5, kGoodGap), kInf);
  }
}

TEST(GuidancePlannerRules, ThePrimalResidualIsAcceptedBelowOneInAMillion) {
  for (const SocpStatus st : kStoppedEarly) {
    SCOPED_TRACE(static_cast<int>(st));
    EXPECT_EQ(usable_solve_cost(st, kCost, below(1e-6), kGoodDres, kGoodGap), kCost);
    EXPECT_EQ(usable_solve_cost(st, kCost, 1e-6, kGoodDres, kGoodGap), kInf);
    EXPECT_EQ(usable_solve_cost(st, kCost, above(1e-6), kGoodDres, kGoodGap), kInf);
    // The primal residual was not relaxed with the dual one.
    EXPECT_EQ(usable_solve_cost(st, kCost, 2e-6, kGoodDres, kGoodGap), kInf);
  }
}

TEST(GuidancePlannerRules, TheRelativeGapIsAcceptedBelowOneInTenThousand) {
  for (const SocpStatus st : kStoppedEarly) {
    SCOPED_TRACE(static_cast<int>(st));
    // A cost of 1 makes the relative gap the gap itself, so the edge is exact.
    EXPECT_EQ(usable_solve_cost(st, 1.0, kGoodPres, kGoodDres, below(1e-4)), 1.0);
    EXPECT_EQ(usable_solve_cost(st, 1.0, kGoodPres, kGoodDres, 1e-4), kInf);
    EXPECT_EQ(usable_solve_cost(st, 1.0, kGoodPres, kGoodDres, above(1e-4)), kInf);
    // Relative to the cost's magnitude: a gap of 5e-3 fails at a cost of 1 and passes at 100.
    EXPECT_EQ(usable_solve_cost(st, 1.0, kGoodPres, kGoodDres, 5e-3), kInf);
    EXPECT_EQ(usable_solve_cost(st, 100.0, kGoodPres, kGoodDres, 5e-3), 100.0);
    EXPECT_EQ(usable_solve_cost(st, -100.0, kGoodPres, kGoodDres, 5e-3), -100.0);
    EXPECT_EQ(usable_solve_cost(st, -100.0, kGoodPres, kGoodDres, 2e-2), kInf);
    // A cost at zero divides by 1e-9: a gap of 5e-14 passes (5e-5), 2e-13 fails (2e-4).
    EXPECT_EQ(usable_solve_cost(st, 0.0, kGoodPres, kGoodDres, 5e-14), 0.0);
    EXPECT_EQ(usable_solve_cost(st, 0.0, kGoodPres, kGoodDres, 2e-13), kInf);
  }
}

TEST(GuidancePlannerRules, ANonFiniteMeasureIsNeverAccepted) {
  for (const SocpStatus st : kStoppedEarly) {
    SCOPED_TRACE(static_cast<int>(st));
    EXPECT_EQ(usable_solve_cost(st, kCost, kNaN, kGoodDres, kGoodGap), kInf);
    EXPECT_EQ(usable_solve_cost(st, kCost, kGoodPres, kNaN, kGoodGap), kInf);
    EXPECT_EQ(usable_solve_cost(st, kCost, kGoodPres, kGoodDres, kNaN), kInf);
    EXPECT_EQ(usable_solve_cost(st, kCost, kInf, kGoodDres, kGoodGap), kInf);
    EXPECT_EQ(usable_solve_cost(st, kCost, kGoodPres, kInf, kGoodGap), kInf);
    EXPECT_EQ(usable_solve_cost(st, kNaN, kGoodPres, kGoodDres, kGoodGap), kInf);
  }
}

// One failing measure is enough to reject: each check is a conjunct.
TEST(GuidancePlannerRules, EveryMeasureMustPassOnItsOwn) {
  for (const SocpStatus st : kStoppedEarly) {
    SCOPED_TRACE(static_cast<int>(st));
    EXPECT_EQ(usable_solve_cost(st, kCost, 1e-5, kGoodDres, kGoodGap), kInf);
    EXPECT_EQ(usable_solve_cost(st, kCost, kGoodPres, 1e-4, kGoodGap), kInf);
    EXPECT_EQ(usable_solve_cost(st, kCost, kGoodPres, kGoodDres, 1.0), kInf);
  }
}

// The bracket decision of the golden-section search: the lower cost wins, a tie keeps the
// shorter time of flight. These hold in a first plan's search and in a re-plan's window alike.
TEST(GuidancePlannerRules, TheBracketKeepsTheSideOfTheLowerCost) {
  for (const bool window : {false, true}) {
    SCOPED_TRACE(window);
    EXPECT_TRUE(keep_shorter_side(40.0, 41.0, window));
    EXPECT_FALSE(keep_shorter_side(41.0, 40.0, window));
    EXPECT_TRUE(keep_shorter_side(40.0, 40.0, window));
    // A failed solve at the longer point: the shorter, finite one is cheaper.
    EXPECT_TRUE(keep_shorter_side(40.0, kInf, window));
    // Both failed: keep the shorter side.
    EXPECT_TRUE(keep_shorter_side(kInf, kInf, window));
  }
}

// The failed-solve rule: a failed solve at the shorter point (fc = inf, no usable iterate)
// with a finite cost at the longer one. Outside a re-plan's window (a first plan, which must
// find a feasible flight, and probes upward if it does not) the failure reads as a wall and
// the search moves to longer flights. Inside a re-plan's window it is no evidence that
// arriving later is cheaper, and the bracket stays on the shorter side.
TEST(GuidancePlannerRules, AFailedSolveAtTheShorterPointKeepsAReplanOnTheShorterSide) {
  for (const double fd : {0.0, 40.0, 1e6, -5.0}) {
    SCOPED_TRACE(fd);
    EXPECT_TRUE(keep_shorter_side(kInf, fd, /*window=*/true));
    EXPECT_FALSE(keep_shorter_side(kInf, fd, /*window=*/false));
  }
}

}  // namespace
}  // namespace hoverslam::guidance
