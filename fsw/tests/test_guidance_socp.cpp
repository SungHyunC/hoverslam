// The onboard SOCP solver on small problems with known solutions.

#include <array>
#include <cmath>
#include <cstddef>
#include <memory>

#include <gtest/gtest.h>

#include "hoverslam/guidance/socp.hpp"

namespace hoverslam::guidance {
namespace {

using SmallSolver = SocpSolver<6, 16, 4>;

TEST(GuidanceSocp, SolvesALinearProgram) {
  // min -x1 - x2  s.t.  x1 + 2 x2 <= 4,  3 x1 + x2 <= 6,  x >= 0.  Optimum (1.6, 1.2).
  auto s = std::make_unique<SmallSolver>();
  ASSERT_TRUE(s->reset(2, 4, {}));
  s->g(0, 0) = 1.0;
  s->g(0, 1) = 2.0;
  s->h(0) = 4.0;
  s->g(1, 0) = 3.0;
  s->g(1, 1) = 1.0;
  s->h(1) = 6.0;
  s->g(2, 0) = -1.0;
  s->g(3, 1) = -1.0;
  s->c(0) = -1.0;
  s->c(1) = -1.0;
  EXPECT_EQ(s->solve(SocpSettings{}), SocpStatus::kOptimal);
  EXPECT_NEAR(s->x()[0], 1.6, 1e-7);
  EXPECT_NEAR(s->x()[1], 1.2, 1e-7);
  EXPECT_NEAR(s->primal_cost(), -2.8, 1e-7);
  EXPECT_LE(s->iterations(), 20);
}

TEST(GuidanceSocp, SolvesASecondOrderConeProgram) {
  // min -y1 - 2 y2  s.t.  ||(y1, y2)|| <= 1  (cone rows: t = 1, y).  Optimum (1, 2)/sqrt(5).
  auto s = std::make_unique<SmallSolver>();
  const std::array<std::size_t, 1> dims{3};
  ASSERT_TRUE(s->reset(2, 0, dims));
  s->h(0) = 1.0;
  s->g(1, 0) = -1.0;
  s->g(2, 1) = -1.0;
  s->c(0) = -1.0;
  s->c(1) = -2.0;
  EXPECT_EQ(s->solve(SocpSettings{}), SocpStatus::kOptimal);
  EXPECT_NEAR(s->x()[0], 1.0 / std::sqrt(5.0), 1e-7);
  EXPECT_NEAR(s->x()[1], 2.0 / std::sqrt(5.0), 1e-7);
  EXPECT_NEAR(s->primal_cost(), -std::sqrt(5.0), 1e-7);
}

TEST(GuidanceSocp, MixedConesWithAnActiveLinearBound) {
  // min t  s.t.  ||(x - 3, y - 4)|| <= t,  x <= 1,  y <= 1:  nearest point of the box corner
  // region to (3, 4) is (1, 1), t = sqrt(4 + 9).
  auto s = std::make_unique<SmallSolver>();
  const std::array<std::size_t, 1> dims{3};
  ASSERT_TRUE(s->reset(3, 2, dims));  // vars: x, y, t
  s->g(0, 0) = 1.0;
  s->h(0) = 1.0;
  s->g(1, 1) = 1.0;
  s->h(1) = 1.0;
  s->g(2, 2) = -1.0;  // s = t
  s->g(3, 0) = -1.0;  // s = x - 3
  s->h(3) = -3.0;
  s->g(4, 1) = -1.0;  // s = y - 4
  s->h(4) = -4.0;
  s->c(2) = 1.0;
  EXPECT_EQ(s->solve(SocpSettings{}), SocpStatus::kOptimal);
  EXPECT_NEAR(s->x()[0], 1.0, 1e-6);
  EXPECT_NEAR(s->x()[1], 1.0, 1e-6);
  EXPECT_NEAR(s->x()[2], std::sqrt(13.0), 1e-7);
}

TEST(GuidanceSocp, RejectsBadDimensionsAndData) {
  auto s = std::make_unique<SmallSolver>();
  EXPECT_FALSE(s->reset(7, 1, {}));  // too many variables
  EXPECT_EQ(s->status(), SocpStatus::kInvalidProblem);
  const std::array<std::size_t, 1> bad{1};
  EXPECT_FALSE(s->reset(2, 1, bad));  // a cone needs dimension >= 2
  ASSERT_TRUE(s->reset(1, 1, {}));
  s->g(0, 0) = -1.0;
  s->c(0) = std::nan("");
  EXPECT_EQ(s->solve(SocpSettings{}), SocpStatus::kInvalidProblem);
}

TEST(GuidanceSocp, IterationLimitIsHonoured) {
  auto s = std::make_unique<SmallSolver>();
  const std::array<std::size_t, 1> dims{3};
  ASSERT_TRUE(s->reset(2, 0, dims));
  s->h(0) = 1.0;
  s->g(1, 0) = -1.0;
  s->g(2, 1) = -1.0;
  s->c(0) = -1.0;
  s->c(1) = -2.0;
  SocpSettings settings;
  settings.max_iterations = 2;
  EXPECT_EQ(s->solve(settings), SocpStatus::kMaxIterations);
  EXPECT_EQ(s->iterations(), 2);
  EXPECT_TRUE(std::isfinite(s->x()[0]) && std::isfinite(s->x()[1]));
}

// The undo of a step that loses accuracy (docs/fsw/guidance.md, Solver). A test hook scales
// one step 1e4-fold, as a step computed from an ill-conditioned system next to the optimum
// can be wrong by orders of magnitude; the residuals then grow far more than kBlowUp-fold. The
// solver must put back the iterate from before the step, bit for bit, with its residuals, and
// stop with kNumericalError, so the planner can still judge that iterate.
TEST(GuidanceSocp, AStepThatBlowsUpAResidualIsUndone) {
  // The mixed problem above: an infeasible start, so the residuals before the step are well
  // above feas_tol and a blown-up step is measured against them, not against the floor.
  const auto load = [](SmallSolver& s) {
    const std::array<std::size_t, 1> dims{3};
    ASSERT_TRUE(s.reset(3, 2, dims));
    s.g(0, 0) = 1.0;
    s.h(0) = 1.0;
    s.g(1, 1) = 1.0;
    s.h(1) = 1.0;
    s.g(2, 2) = -1.0;
    s.g(3, 0) = -1.0;
    s.h(3) = -3.0;
    s.g(4, 1) = -1.0;
    s.h(4) = -4.0;
    s.c(2) = 1.0;
  };
  constexpr int kStepsBefore = 2;
  auto s = std::make_unique<SmallSolver>();
  auto ref = std::make_unique<SmallSolver>();  // the same solve without the hook
  load(*s);
  load(*ref);
  ASSERT_EQ(s->start(SocpSettings{}), SocpStatus::kRunning);
  ASSERT_EQ(ref->start(SocpSettings{}), SocpStatus::kRunning);
  for (int i = 0; i < kStepsBefore; ++i) {
    ASSERT_EQ(s->iterate(), SocpStatus::kRunning);
    ASSERT_EQ(ref->iterate(), SocpStatus::kRunning);
  }
  const std::size_t n = s->num_vars();
  const std::size_t m = s->num_rows();
  const std::array<double, 3> x0{s->x()[0], s->x()[1], s->x()[2]};
  std::array<double, 5> s0{};
  std::array<double, 5> z0{};
  std::array<double, 3> rx0{};
  std::array<double, 5> rz0{};
  ASSERT_EQ(n, x0.size());
  ASSERT_EQ(m, s0.size());
  for (std::size_t i = 0; i < m; ++i) {
    s0.at(i) = s->s()[i];
    z0.at(i) = s->z()[i];
    rz0.at(i) = s->primal_residual_vector()[i];
  }
  for (std::size_t j = 0; j < n; ++j) {
    rx0.at(j) = s->dual_residual_vector()[j];
  }
  const double pres0 = s->primal_residual();
  const double dres0 = s->dual_residual();
  const double gap0 = s->gap();
  // The case is meaningful: residuals that kBlowUp is measured against, not the floor.
  ASSERT_GT(std::max(pres0, dres0), 1e3 * SocpSettings{}.feas_tol);

  // Without the hook the same step is kept and moves the iterate.
  EXPECT_EQ(ref->iterate(), SocpStatus::kRunning);
  EXPECT_NE(ref->x()[0], x0[0]);

  s->set_step_scale_for_test(1e4);
  EXPECT_EQ(s->iterate(), SocpStatus::kNumericalError);
  // The iterate before the step, bit for bit, and its residuals.
  for (std::size_t j = 0; j < n; ++j) {
    EXPECT_EQ(s->x()[j], x0.at(j)) << "x[" << j << "]";
    EXPECT_EQ(s->dual_residual_vector()[j], rx0.at(j)) << "rx[" << j << "]";
  }
  for (std::size_t i = 0; i < m; ++i) {
    EXPECT_EQ(s->s()[i], s0.at(i)) << "s[" << i << "]";
    EXPECT_EQ(s->z()[i], z0.at(i)) << "z[" << i << "]";
    EXPECT_EQ(s->primal_residual_vector()[i], rz0.at(i)) << "rz[" << i << "]";
  }
  EXPECT_EQ(s->primal_residual(), pres0);
  EXPECT_EQ(s->dual_residual(), dres0);
  EXPECT_EQ(s->gap(), gap0);
  // The solve is over: a further call does no work and changes nothing.
  s->set_step_scale_for_test(1.0);
  EXPECT_EQ(s->iterate(), SocpStatus::kNumericalError);
  EXPECT_EQ(s->x()[0], x0[0]);
  EXPECT_EQ(s->iterations(), kStepsBefore + 1);
}

// A step that grows a residual less than kBlowUp-fold is kept: the undo is a bound on lost
// accuracy, not a demand that every step shrink the residuals.
TEST(GuidanceSocp, AStepThatGrowsAResidualLessThanTheLimitIsKept) {
  auto s = std::make_unique<SmallSolver>();
  const std::array<std::size_t, 1> dims{3};
  ASSERT_TRUE(s->reset(3, 2, dims));
  s->g(0, 0) = 1.0;
  s->h(0) = 1.0;
  s->g(1, 1) = 1.0;
  s->h(1) = 1.0;
  s->g(2, 2) = -1.0;
  s->g(3, 0) = -1.0;
  s->h(3) = -3.0;
  s->g(4, 1) = -1.0;
  s->h(4) = -4.0;
  s->c(2) = 1.0;
  ASSERT_EQ(s->start(SocpSettings{}), SocpStatus::kRunning);
  ASSERT_EQ(s->iterate(), SocpStatus::kRunning);
  ASSERT_EQ(s->iterate(), SocpStatus::kRunning);
  const double pres0 = s->primal_residual();
  // A step taken 3 times over grows the primal residual (1 - 3 step (1 - sigma)) about
  // 2-fold, well inside the limit.
  s->set_step_scale_for_test(3.0);
  EXPECT_EQ(s->iterate(), SocpStatus::kRunning);
  EXPECT_GT(s->primal_residual(), pres0);
  EXPECT_LE(s->primal_residual(), SmallSolver::kBlowUp * pres0);
}

}  // namespace
}  // namespace hoverslam::guidance
