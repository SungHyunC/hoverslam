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

}  // namespace
}  // namespace hoverslam::guidance
