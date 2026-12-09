// Powered-descent guidance: the onboard solution against the offline Clarabel reference
// (tools/guidance-ref), constraint satisfaction, infeasible and invalid inputs, bounded work
// and determinism. The printed table is quoted in docs/fsw/guidance.md.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "hoverslam/config.hpp"
#include "hoverslam/guidance/pdg.hpp"
#include "hoverslam/guidance/pdg_planner.hpp"
#include "hoverslam/linalg.hpp"
#include "support/guidance_cases.hpp"
#include "support/repo_config.hpp"

namespace hoverslam::guidance {
namespace {

using testing::GuidanceCase;
using testing::GuidanceSuite;

const GuidanceSuite& suite() {
  static const GuidanceSuite s = testing::load_guidance_suite();
  return s;
}

/// Margin of the onboard time-of-flight search over the reference optimum (same
/// discretization), as a fraction of the optimal propellant.
constexpr double kSearchMargin = 0.01;
/// The same problem at the same time of flight must agree much more tightly.
constexpr double kFixedTfMargin = 1e-4;

PdgPlan run_to_completion(PdgPlanner& planner, const PdgInput& in, double fixed_tf = 0.0,
                          int units_per_step = 1) {
  planner.request(in, 0.0, fixed_tf);
  int steps = 0;
  while (!planner.step(units_per_step)) {
    EXPECT_LE(planner.last_step_units(), units_per_step);
    ++steps;
    if (steps > 100000) {
      ADD_FAILURE() << "planner did not finish";
      break;
    }
  }
  return planner.plan();
}

bool finite_plan(const PdgPlan& p) {
  const PdgTrajectory& t = p.trajectory;
  bool ok = std::isfinite(t.tf_s) && std::isfinite(t.dt_s) && std::isfinite(t.propellant_kg) &&
            std::isfinite(t.cost);
  for (std::size_t k = 0; k <= kPdgIntervals; ++k) {
    ok = ok && is_finite(t.position_m.at(k)) && is_finite(t.velocity_mps.at(k)) &&
         std::isfinite(t.mass_kg.at(k));
  }
  for (const Vec3& u : t.thrust_accel_mps2) {
    ok = ok && is_finite(u) && norm(u) < 1e3;
  }
  return ok;
}

std::string reasons(std::uint8_t r) {
  std::string s;
  const auto add = [&](std::uint8_t bit, const char* name) {
    if ((r & bit) != 0U) {
      s += s.empty() ? name : std::string("|") + name;
    }
  };
  add(kPdgInvalidInput, "INVALID_INPUT");
  add(kPdgUnreachable, "UNREACHABLE");
  add(kPdgGlideSlope, "GLIDE_SLOPE");
  add(kPdgPropellant, "PROPELLANT");
  add(kPdgSolverFailure, "SOLVER_FAILURE");
  add(kPdgConstraintCheck, "CONSTRAINT_CHECK");
  return s.empty() ? "OK" : s;
}

/// Constraint tolerances: `terminal` bounds the terminal miss and glide-slope violation (the
/// elastic slack of an accepted plan).
void expect_constraints_met(const PdgLimits& lim, const PdgInput& in, const PdgTrajectory& t,
                            const std::string& name, double terminal = 1e-3) {
  const PdgViolations v = check_pdg_trajectory(lim, in, t);
  // The convexified thrust bounds are conservative, so the true bounds hold up to the solver
  // tolerance (1e-4 of the maximum thrust is 2 N).
  const double thrust_tol = 1e-4 * lim.thrust_max_n;
  EXPECT_LE(v.thrust_low_n, thrust_tol) << name;
  EXPECT_LE(v.thrust_high_n, thrust_tol) << name;
  EXPECT_LE(v.tilt_rad, 1e-6) << name;
  EXPECT_LE(v.glide_slope_m, terminal) << name;
  EXPECT_LE(v.terminal_position_m, terminal) << name;
  EXPECT_LE(v.terminal_velocity_mps, terminal) << name;
  EXPECT_LE(v.final_mass_kg, 1e-3) << name;
  EXPECT_LE(v.final_tilt_rad, 1e-6) << name;
}

TEST(GuidancePdg, ReferenceUsesTheVehicleLimits) {
  const VehicleConfig v = testing::repo_vehicle();
  const PdgLimits& l = suite().limits;
  EXPECT_EQ(suite().intervals, kPdgIntervals);
  EXPECT_DOUBLE_EQ(l.thrust_min_n, v.throttle_min * v.max_thrust_n);
  EXPECT_DOUBLE_EQ(l.thrust_max_n, v.throttle_max * v.max_thrust_n);
  EXPECT_DOUBLE_EQ(l.isp_s, v.isp_s);
  EXPECT_DOUBLE_EQ(l.g0_mps2, v.g0_mps2);
  EXPECT_DOUBLE_EQ(l.min_final_mass_kg, v.dry_mass_kg + v.propellant_reserve_kg);
  ASSERT_GE(suite().cases.size(), 10U);
}

TEST(GuidancePdg, MatchesTheReferenceAtTheSameTimeOfFlight) {
  auto planner = std::make_unique<PdgPlanner>(suite().limits, PdgWeights{}, PdgSearchSettings{});
  for (const GuidanceCase& c : suite().cases) {
    if (!c.ref_feasible) {
      continue;
    }
    const PdgPlan p = run_to_completion(*planner, c.input, c.ref_tf_s);
    ASSERT_TRUE(p.feasible) << c.name << " " << reasons(p.reasons);
    EXPECT_NEAR(p.trajectory.propellant_kg, c.ref_propellant_kg,
                kFixedTfMargin * c.ref_propellant_kg)
        << c.name;
    ASSERT_EQ(c.ref_position_m.size(), kPdgIntervals + 1) << c.name;
    for (std::size_t k = 0; k <= kPdgIntervals; ++k) {
      EXPECT_LT(norm(p.trajectory.position_m.at(k) - c.ref_position_m.at(k)), 0.01)
          << c.name << " node " << k;
    }
    expect_constraints_met(suite().limits, c.input, p.trajectory, c.name);
  }
}

TEST(GuidancePdg, TimeOfFlightSearchIsWithinOnePercentOfTheOptimum) {
  auto planner = std::make_unique<PdgPlanner>(suite().limits, PdgWeights{}, PdgSearchSettings{});
  std::printf(
      "| Case | Reference tf | Reference propellant | Onboard tf | Onboard propellant | Excess | "
      "Solves / iterations | Continuous-time estimate (N=100) |\n");
  double worst = 0.0;
  for (const GuidanceCase& c : suite().cases) {
    if (!c.ref_feasible) {
      continue;
    }
    EXPECT_TRUE(c.expect_feasible) << c.name;
    const PdgPlan p = run_to_completion(*planner, c.input);
    ASSERT_TRUE(p.feasible) << c.name << " " << reasons(p.reasons);
    const double excess = (p.trajectory.propellant_kg - c.ref_propellant_kg) / c.ref_propellant_kg;
    worst = std::max(worst, excess);
    std::printf(
        "| %s | %.2f s | %.2f kg | %.2f s | %.2f kg | %+.2f%% | %d / %d | %.2f kg, %.2f s |\n",
        c.name.c_str(), c.ref_tf_s, c.ref_propellant_kg, p.trajectory.tf_s,
        p.trajectory.propellant_kg, 100.0 * excess, p.solves, p.iterations, c.fine_propellant_kg,
        c.fine_tf_s);
    EXPECT_LE(excess, kSearchMargin) << c.name;
    // Never better than the optimum by more than the solver tolerance.
    EXPECT_GE(excess, -kFixedTfMargin) << c.name;
    expect_constraints_met(suite().limits, c.input, p.trajectory, c.name);
    EXPECT_LE(p.units, planner->settings().max_units()) << c.name;
  }
  std::printf("worst excess over the reference optimum: %.3f%%\n", 100.0 * worst);
}

TEST(GuidancePdg, InfeasibleTargetsAreDetectedAndReported) {
  auto planner = std::make_unique<PdgPlanner>(suite().limits, PdgWeights{}, PdgSearchSettings{});
  int checked = 0;
  for (const GuidanceCase& c : suite().cases) {
    if (c.ref_feasible) {
      continue;
    }
    EXPECT_FALSE(c.expect_feasible) << c.name;
    const PdgPlan p = run_to_completion(*planner, c.input);
    std::printf(
        "%-26s -> %s (slacks: position %.2f m, velocity %.2f m/s, glide %.2f m, mass %.4f)\n",
        c.name.c_str(), reasons(p.reasons).c_str(), p.trajectory.terminal_position_slack_m,
        p.trajectory.terminal_velocity_slack_mps, p.trajectory.glide_slope_slack_m,
        p.trajectory.final_mass_slack);
    EXPECT_FALSE(p.feasible) << c.name;
    EXPECT_NE(p.reasons, 0U) << c.name;
    EXPECT_EQ(p.reasons & kPdgInvalidInput, 0U) << c.name;
    EXPECT_TRUE(finite_plan(p)) << c.name;
    // The reason names the constraint the case was built to break.
    // too_far also starts below the glide cone, which a first plan refuses before solving.
    const std::uint8_t expected = c.name == "too_far" ? (kPdgUnreachable | kPdgGlideSlope)
                                  : c.name == "too_little_propellant"   ? kPdgPropellant
                                  : c.name == "below_reserve"           ? kPdgPropellant
                                  : c.name == "below_glide_slope_light" ? kPdgGlideSlope
                                  : c.name == "falling_too_fast"        ? kPdgGlideSlope
                                                                        : kPdgOk;
    EXPECT_NE(expected, kPdgOk) << c.name << ": add the expected reason";
    EXPECT_NE(p.reasons & expected, 0U) << c.name << ": " << reasons(p.reasons);
    ++checked;
  }
  EXPECT_GE(checked, 5);
}

TEST(GuidancePdg, InvalidInputsAreRejectedWithoutNaNs) {
  auto planner = std::make_unique<PdgPlanner>(suite().limits, PdgWeights{}, PdgSearchSettings{});
  const PdgInput good = suite().cases.front().input;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  std::vector<PdgInput> bad(8, good);
  bad[0].position_m.x = nan;
  bad[1].velocity_mps.z = inf;
  bad[2].mass_kg = 0.0;
  bad[3].mass_kg = -100.0;
  bad[4].mass_kg = nan;
  bad[5].target_position_m.y = -inf;
  bad[6].target_position_m = {1e6, 0.0, 0.0};
  bad[7].target_velocity_mps = {nan, 0.0, 0.0};
  for (std::size_t i = 0; i < bad.size(); ++i) {
    const PdgPlan p = run_to_completion(*planner, bad[i]);
    EXPECT_FALSE(p.feasible) << i;
    EXPECT_EQ(p.reasons, kPdgInvalidInput) << i;
    EXPECT_TRUE(finite_plan(p)) << i;
    EXPECT_LE(p.units, 1) << i;
  }
  // Non-finite times are invalid too.
  planner->request(good, nan);
  while (!planner->step(1)) {
  }
  EXPECT_EQ(planner->plan().reasons, kPdgInvalidInput);
}

TEST(GuidancePdg, WorkPerStepIsBoundedAndResultsAreDeterministic) {
  const PdgInput in = suite().cases.front().input;
  auto a = std::make_unique<PdgPlanner>(suite().limits, PdgWeights{}, PdgSearchSettings{});
  auto b = std::make_unique<PdgPlanner>(suite().limits, PdgWeights{}, PdgSearchSettings{});
  const PdgPlan pa = run_to_completion(*a, in, 0.0, 1);
  const PdgPlan pb = run_to_completion(*b, in, 0.0, 7);  // a different split of the same work
  ASSERT_TRUE(pa.feasible);
  EXPECT_EQ(pa.units, pb.units);
  EXPECT_EQ(pa.iterations, pb.iterations);
  EXPECT_EQ(std::memcmp(&pa.trajectory, &pb.trajectory, sizeof(PdgTrajectory)), 0);
  // A new request abandons the one in progress.
  a->request(in, 0.0);
  EXPECT_FALSE(a->step(3));
  EXPECT_TRUE(a->busy());
  a->request(suite().cases.at(1).input, 5.0);
  while (!a->step(4)) {
    EXPECT_LE(a->last_step_units(), 4);
  }
  EXPECT_DOUBLE_EQ(a->plan().t0_s, 5.0);
  // The abandoned request leaves no trace: the same request alone gives the same plan.
  b->request(suite().cases.at(1).input, 5.0);
  while (!b->step(4)) {
  }
  EXPECT_EQ(a->plan().units, b->plan().units);
  EXPECT_EQ(std::memcmp(&a->plan().trajectory, &b->plan().trajectory, sizeof(PdgTrajectory)), 0);
}

namespace {

struct TimingStats {
  double mean_us = 0.0;
  double median_us = 0.0;
  double p99_us = 0.0;
  double max_us = 0.0;
};

TimingStats stats_of(std::vector<double> us) {
  TimingStats t;
  if (us.empty()) {
    return t;
  }
  std::sort(us.begin(), us.end());
  double sum = 0.0;
  for (const double u : us) {
    sum += u;
  }
  t.mean_us = sum / static_cast<double>(us.size());
  t.median_us = us[us.size() / 2];
  t.p99_us = us[(us.size() * 99) / 100];
  t.max_us = us.back();
  return t;
}

}  // namespace

TEST(GuidancePdg, WorkUnitAndPerCycleTimesAreBoundedAndReported) {
  // The time a unit of planner work takes, and the time of 4 units back to back (the in-loop
  // re-plan rate before the planner thread), over every reference case and a set of random
  // problems (whole plans, every unit timed). The numbers go into docs/fsw/guidance.md; the
  // unit time is what the handoff cycles K are sized with (kPlannerUnitBoundUs).
  //
  // What is asserted is what does not depend on the host: the work. A step(n) does at most n
  // units, a plan at most max_units(), and the unit sequence is the same every time. The
  // time is bounded only through the median unit, against the unit time the config check
  // assumes (kPlannerUnitBoundUs): a unit's work depends only on the problem's dimensions,
  // so the median of the fastest-of-three times is the unit's compute time, which a loaded
  // host cannot move by much, while the slowest cycle (a sum of four units, any one of them
  // preempted) is the host's scheduling and is only reported. The median is taken per kind
  // of unit: about 1 unit in 20 starts a solve (problem build and initial point) and the rest
  // are iterations, so the overall median is an iteration's and would not see a slow start.
  constexpr int kUnitsPerCycle = 4;
  auto planner = std::make_unique<PdgPlanner>(suite().limits, PdgWeights{}, PdgSearchSettings{});
  std::vector<PdgInput> inputs;
  for (const auto& c : suite().cases) {
    inputs.push_back(c.input);
  }
  std::mt19937_64 rng(7);
  std::uniform_real_distribution<double> u01(0.0, 1.0);
  const auto uni = [&](double lo, double hi) { return lo + ((hi - lo) * u01(rng)); };
#ifdef NDEBUG
  constexpr int kRandom = 100;
#else
  constexpr int kRandom = 10;
#endif
  for (int i = 0; i < kRandom; ++i) {
    PdgInput in;
    in.position_m = {uni(-80, 80), uni(-80, 80), uni(15.0, 60.0)};
    in.velocity_mps = {uni(-5, 5), uni(-5, 5), uni(-5, 2)};
    in.mass_kg = uni(880.0, 1150.0);
    in.target_position_m = {uni(-20, 20), uni(-20, 20), 11.0};
    inputs.push_back(in);
  }
  // The work is deterministic, so the same unit sequence runs kRepeats times; the minimum of
  // a unit's times removes preemption by the (non-real-time) host and leaves compute time.
  constexpr int kRepeats = 3;
  std::vector<double> raw_us;
  std::vector<double> unit_us;
  std::vector<bool> unit_starts;       // whether each unit started a solve
  std::vector<std::size_t> cycle_end;  // index one past each cycle's last unit
  int worst_units = 0;
  for (int rep = 0; rep < kRepeats; ++rep) {
    std::size_t n = 0;
    for (const PdgInput& in : inputs) {
      planner->request(in, 0.0);
      bool done = false;
      while (!done) {
        for (int u = 0; u < kUnitsPerCycle && !done; ++u) {
          const auto t0 = std::chrono::steady_clock::now();
          done = planner->step(1);
          const auto t1 = std::chrono::steady_clock::now();
          ASSERT_LE(planner->last_step_units(), 1);
          const bool starts = planner->last_step_start_units() == 1;
          const double us = std::chrono::duration<double, std::micro>(t1 - t0).count();
          raw_us.push_back(us);
          if (rep == 0) {
            unit_us.push_back(us);
            unit_starts.push_back(starts);
          } else {
            ASSERT_LT(n, unit_us.size());
            ASSERT_EQ(unit_starts[n], starts) << "the unit sequence must not change";
            unit_us[n] = std::min(unit_us[n], us);
          }
          ++n;
        }
        if (rep == 0) {
          cycle_end.push_back(n);
        }
      }
      worst_units = std::max(worst_units, planner->plan().units);
    }
    ASSERT_EQ(n, unit_us.size()) << "the unit sequence must not change between repeats";
  }
  // The same plans in whole cycles: no cycle does more than kUnitsPerCycle units, and each
  // plan takes as many units as unit by unit.
  for (std::size_t i = 0; i < inputs.size(); ++i) {
    planner->request(inputs[i], 0.0);
    int units = 0;
    bool done = false;
    while (!done) {
      done = planner->step(kUnitsPerCycle);
      ASSERT_LE(planner->last_step_units(), kUnitsPerCycle);
      units += planner->last_step_units();
    }
    EXPECT_EQ(units, planner->plan().units) << i;
  }
  std::vector<double> cycle_us;
  std::size_t begin = 0;
  for (const std::size_t end : cycle_end) {
    double sum = 0.0;
    for (std::size_t i = begin; i < end; ++i) {
      sum += unit_us[i];
    }
    cycle_us.push_back(sum);
    begin = end;
  }
  std::vector<double> start_us;
  std::vector<double> iterate_us;
  for (std::size_t i = 0; i < unit_us.size(); ++i) {
    (unit_starts[i] ? start_us : iterate_us).push_back(unit_us[i]);
  }
  ASSERT_FALSE(start_us.empty());
  ASSERT_FALSE(iterate_us.empty());
  const TimingStats raw = stats_of(raw_us);
  const TimingStats unit = stats_of(unit_us);
  const TimingStats start = stats_of(start_us);
  const TimingStats iterate = stats_of(iterate_us);
  const TimingStats cycle = stats_of(cycle_us);
  std::printf(
      "[guidance timing] %zu plans, %zu units (worst plan %d of %d): unit mean %.1f us median "
      "%.1f us p99 %.1f us max %.1f us; per cycle (%d units) mean %.1f us p99 %.1f us max %.1f us; "
      "raw unit max %.1f us (with host preemption)\n",
      inputs.size(), unit_us.size(), worst_units, PdgSearchSettings{}.max_units(), unit.mean_us,
      unit.median_us, unit.p99_us, unit.max_us, kUnitsPerCycle, cycle.mean_us, cycle.p99_us,
      cycle.max_us, raw.max_us);
  std::printf(
      "[guidance timing] by kind: %zu start units median %.1f us p99 %.1f us max %.1f us; %zu "
      "iteration units median %.1f us p99 %.1f us max %.1f us\n",
      start_us.size(), start.median_us, start.p99_us, start.max_us, iterate_us.size(),
      iterate.median_us, iterate.p99_us, iterate.max_us);
  EXPECT_LE(worst_units, PdgSearchSettings{}.max_units());
#ifdef NDEBUG
  // Each kind's median against the 400 us every unit is assumed to fit in: the bound fails
  // if either kind's work grows past it, not when a shared runner preempts a few units.
  EXPECT_LT(start.median_us, kPlannerUnitBoundUs);
  EXPECT_LT(iterate.median_us, kPlannerUnitBoundUs);
#endif
}

TEST(GuidancePdg, RandomStatesNeverProduceNaNsAndFeasiblePlansMeetTheConstraints) {
  // Random problems across (and beyond) the operating envelope (fewer in unoptimized builds).
#ifdef NDEBUG
  constexpr int kProblems = 300;
#else
  constexpr int kProblems = 40;
#endif
  auto planner = std::make_unique<PdgPlanner>(suite().limits, PdgWeights{}, PdgSearchSettings{});
  std::mt19937_64 rng(2026);
  std::uniform_real_distribution<double> u01(0.0, 1.0);
  const auto uni = [&](double lo, double hi) { return lo + ((hi - lo) * u01(rng)); };
  int feasible = 0;
  int max_units = 0;
  for (int i = 0; i < kProblems; ++i) {
    PdgInput in;
    in.position_m = {uni(-150, 150), uni(-150, 150), uni(4.0, 120.0)};
    in.velocity_mps = {uni(-12, 12), uni(-12, 12), uni(-20, 8)};
    in.mass_kg = uni(820.0, 1200.0);
    in.target_position_m = {uni(-60, 60), uni(-60, 60), uni(3.0, 15.0)};
    if (i % 3 == 0) {
      in.target_velocity_mps = {0.0, 0.0, uni(-2.0, 0.0)};
    }
    if (i % 2 == 0) {
      in.thrust_accel_mps2 = {uni(-2.0, 2.0), uni(-2.0, 2.0), 0.0};
    }
    const PdgPlan p = run_to_completion(*planner, in, 0.0, 5);
    ASSERT_TRUE(finite_plan(p)) << i;
    EXPECT_EQ(p.reasons & (kPdgInvalidInput | kPdgSolverFailure), 0U)
        << i << " " << reasons(p.reasons) << " r0 " << in.position_m.x << " " << in.position_m.y
        << " " << in.position_m.z << " v0 " << in.velocity_mps.x << " " << in.velocity_mps.y << " "
        << in.velocity_mps.z << " m " << in.mass_kg << " t " << in.target_position_m.x << " "
        << in.target_position_m.y << " " << in.target_position_m.z << " tv "
        << in.target_velocity_mps.z;
    max_units = std::max(max_units, p.units);
    if (p.feasible) {
      ++feasible;
      const PdgSearchSettings& st = planner->settings();
      expect_constraints_met(suite().limits, in, p.trajectory, std::to_string(i),
                             std::max(st.terminal_position_tol_m, st.terminal_velocity_tol_mps));
    }
  }
  std::printf("random problems: %d of %d feasible, at most %d units per plan (bound %d)\n",
              feasible, kProblems, max_units, planner->settings().max_units());
  EXPECT_GT(feasible, kProblems / 10);
  EXPECT_LE(max_units, planner->settings().max_units());
}

}  // namespace
}  // namespace hoverslam::guidance
