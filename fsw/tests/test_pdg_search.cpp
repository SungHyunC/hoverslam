// Time-of-flight search against a brute-force scan (docs/fsw/guidance.md, "Time-of-flight
// search"). The scan solves the flight's own problem at fixed times of flight with the
// planner's own acceptance rules (a fixed-tf request goes through the same checks), so a
// start for which the scan finds a valid plan is one the search must not refuse.
//
// The committed property test keeps the grid small enough for the debug and sanitizer
// builds. GuidanceSearchSurvey.* (disabled) runs the larger grids behind the numbers in the
// docs: run it with --gtest_also_run_disabled_tests.

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <vector>

#include <gtest/gtest.h>

#include "hoverslam/config.hpp"
#include "hoverslam/flight_computer.hpp"
#include "hoverslam/guidance/divert.hpp"
#include "hoverslam/guidance/land_at.hpp"
#include "hoverslam/guidance/pdg.hpp"
#include "hoverslam/guidance/pdg_planner.hpp"
#include "hoverslam/linalg.hpp"
#include "support/repo_config.hpp"

namespace hoverslam {
namespace {

using guidance::PdgInput;
using guidance::PdgPlan;
using guidance::PdgPlanner;

/// TP-1 of config/site.toml; the gate is 8 m above it (CoM 3 m above the base).
const Vec3 kPad{40.0, 30.0, 0.0};

guidance::LandAtConfig flight_config(double plan_throttle_min = -1.0) {
  FswConfig fsw = testing::repo_fsw_config();
  if (plan_throttle_min > 0.0) {
    fsw.divert.plan_throttle_min = plan_throttle_min;
  }
  return land_at_config(testing::repo_vehicle(), fsw);
}

Vec3 gate_of(const guidance::LandAtConfig& c) {
  return kPad + Vec3{0.0, 0.0, c.gate_height_m + c.com_height_m};
}

/// Runs a request to completion.
const PdgPlan& run(PdgPlanner& p) {
  while (!p.step(1000)) {
  }
  return p.plan();
}

struct Scan {
  int valid = 0;          ///< Fixed-tf solves that are valid plans.
  double first_tf = 0.0;  ///< Shortest valid tf (0: none).
  double best_kg = 0.0;   ///< Least propellant of a valid solve.
};

Scan scan(PdgPlanner& p, const PdgInput& in, double tf_lo, double tf_hi, double step) {
  Scan s;
  for (double tf = tf_lo; tf <= tf_hi + 1e-9; tf += step) {
    p.request(in, 0.0, tf);
    const PdgPlan& plan = run(p);
    if (plan.feasible) {
      if (s.valid == 0) {
        s.first_tf = tf;
        s.best_kg = plan.trajectory.propellant_kg;
      }
      s.best_kg = std::min(s.best_kg, plan.trajectory.propellant_kg);
      ++s.valid;
    }
  }
  return s;
}

/// A start `distance` from the pad (along the line to it), CoM `height` above the gate's
/// pad, with velocity `v`.
PdgInput start_at(const guidance::LandAtConfig& c, double distance, double base_height,
                  const Vec3& v, double mass) {
  const Vec3 dir{0.8, 0.6, 0.0};  // from TP-1 back toward the launch pad
  PdgInput in;
  in.position_m = kPad + (dir * distance) + Vec3{0.0, 0.0, base_height + c.com_height_m};
  in.velocity_mps = v;
  in.mass_kg = mass;
  in.target_position_m = gate_of(c);
  return in;
}

struct Case {
  double distance;
  double base_height;
  Vec3 v;
  double mass;
  bool absolute = false;  ///< Use `position` and `gate` (CoM, world) instead of the line to TP-1.
  Vec3 position{};
  Vec3 gate{};
};

/// A start given as an absolute CoM state and gate (the review's cases).
Case absolute_case(const Vec3& position, const Vec3& v, double mass, const Vec3& gate) {
  Case k{0.0, 0.0, v, mass};
  k.absolute = true;
  k.position = position;
  k.gate = gate;
  return k;
}

struct Tally {
  int cases = 0;                  ///< Starts inside the cone.
  int scan_valid = 0;             ///< Of which the scan found a valid plan for.
  int refused = 0;                ///< Of those, the planner refused.
  double worst_excess_pct = 0.0;  ///< Planner propellant above the scan's best, %.
};

Tally compare(const guidance::LandAtConfig& c, const std::vector<Case>& cases, double step,
              bool print) {
  auto planner = std::make_unique<PdgPlanner>(c.divert.limits, c.divert.weights, c.divert.search);
  Tally t;
  for (const Case& k : cases) {
    PdgInput in = start_at(c, k.distance, k.base_height, k.v, k.mass);
    if (k.absolute) {
      in.position_m = k.position;
      in.target_position_m = k.gate;
    }
    if (guidance::glide_slope_deficit_m(c.divert.limits, in.position_m, in.target_position_m) >
        c.divert.search.glide_slope_tol_m) {
      continue;  // below the cone: refused by policy, not a search question
    }
    ++t.cases;
    const Scan s = scan(*planner, in, c.divert.search.tf_min_s, 40.0, step);
    planner->request(in, 0.0);
    const PdgPlan& p = run(*planner);
    if (s.valid > 0) {
      ++t.scan_valid;
      if (!p.feasible) {
        ++t.refused;
      } else {
        t.worst_excess_pct = std::max(t.worst_excess_pct,
                                      100.0 * (p.trajectory.propellant_kg - s.best_kg) / s.best_kg);
      }
    }
    if (print || (s.valid > 0 && !p.feasible)) {
      std::printf(
          "  d %5.1f h %5.1f v (%5.1f %5.1f %5.1f) m %6.1f: scan %3d valid (first tf "
          "%5.2f, %5.1f kg), planner %s reasons 0x%02x tf %5.2f %5.1f kg, %d solves\n",
          k.distance, k.base_height, k.v.x, k.v.y, k.v.z, k.mass, s.valid, s.first_tf, s.best_kg,
          p.feasible ? "valid " : "REFUSE", p.reasons, p.trajectory.tf_s,
          p.trajectory.propellant_kg, p.solves);
    }
  }
  return t;
}

/// The small grid the committed test runs: rest starts as for a first DIVERT plan and a few
/// moving ones, at the full and at a low mass.
std::vector<Case> small_grid() {
  std::vector<Case> cases;
  for (const double mass : {1180.0, 950.0}) {
    for (const double d : {15.0, 50.0}) {
      for (const double h : {12.0, 30.0}) {
        cases.push_back({d, h, Vec3{}, mass});
      }
    }
  }
  cases.push_back({40.0, 25.0, Vec3{-4.0, -3.0, 0.0}, 1100.0});  // already moving to it
  cases.push_back({30.0, 20.0, Vec3{2.4, 1.8, -1.0}, 1100.0});   // moving away, sinking
  cases.push_back({20.0, 15.0, Vec3{0.0, 3.0, 0.5}, 1000.0});    // crossing, climbing
  cases.push_back({5.0, 10.0, Vec3{-1.0, 0.0, -1.5}, 1000.0});   // near and low
  // Moving starts near the gate from the second review (S9): the search of 0d86751 refused
  // them (0x22, 0x22, 0x20) although a 0.5 s scan finds 62, 68 and 66 valid times of flight.
  cases.push_back(absolute_case(Vec3{0.392, -3.353, 25.750}, Vec3{4.695, -3.181, -0.076}, 1094.9,
                                Vec3{0.0, 0.0, 11.0}));
  cases.push_back(absolute_case(Vec3{40.433, 35.719, 12.292}, Vec3{-2.476, -4.569, -1.647}, 1132.5,
                                Vec3{40.0, 30.0, 11.0}));
  cases.push_back(absolute_case(Vec3{13.398, 48.339, 19.885}, Vec3{-1.389, -3.059, 2.263}, 1160.1,
                                Vec3{17.929, 49.380, 11.0}));
  return cases;
}

TEST(GuidanceSearch, FindsAValidPlanWheneverAScanOfTheTimeOfFlightDoes) {
  const guidance::LandAtConfig c = flight_config();
  const Tally t = compare(c, small_grid(), 0.5, false);
  std::printf(
      "[search] %d starts inside the cone, %d with a valid plan in the scan, %d refused "
      "by the planner; worst propellant above the scan's best %.2f %%\n",
      t.cases, t.scan_valid, t.refused, t.worst_excess_pct);
  EXPECT_GE(t.scan_valid, 13);
  EXPECT_EQ(t.refused, 0);
  // A 0.5 s scan is coarse; the search is not worse than it by more than a little.
  EXPECT_LT(t.worst_excess_pct, 2.0);
}

TEST(GuidanceSearch, AStartBelowTheConeIsRefusedWithoutASolve) {
  const guidance::LandAtConfig c = flight_config();
  auto planner = std::make_unique<PdgPlanner>(c.divert.limits, c.divert.weights, c.divert.search);
  // A 20 m hover 80 m from the pad: 2 m below the 10 deg cone over the gate.
  const PdgInput in = start_at(c, 80.0, 20.0, Vec3{}, 1150.0);
  ASSERT_GT(guidance::glide_slope_deficit_m(c.divert.limits, in.position_m, in.target_position_m),
            1.0);
  planner->request(in, 0.0);
  const PdgPlan& p = run(*planner);
  EXPECT_FALSE(p.feasible);
  EXPECT_EQ(p.reasons, guidance::kPdgGlideSlope);
  EXPECT_EQ(p.solves, 0);
  // The same start as a re-plan (a recovery interval before the cone applies) is planned.
  PdgInput replan = in;
  replan.glide_slope_from_s = 1.0;
  const PdgInput just_below = start_at(c, 70.0, 20.0, Vec3{-1.6, -1.2, 0.0}, 1100.0);
  ASSERT_GT(guidance::glide_slope_deficit_m(c.divert.limits, just_below.position_m,
                                            just_below.target_position_m),
            0.05);
  replan = just_below;
  replan.glide_slope_from_s = 1.0;
  planner->request(replan, 0.0);
  EXPECT_TRUE(run(*planner).feasible);
  planner->request(just_below, 0.0);
  EXPECT_EQ(run(*planner).reasons, guidance::kPdgGlideSlope);
}

TEST(GuidanceSearch, AStartBelowTheConeAtTheFloorReportsBothReasons) {
  // Below the cone and at or under the final-mass floor: the planner and the LAND_AT check
  // both name both causes (GLIDE_SLOPE | PROPELLANT), without a solve.
  const guidance::LandAtConfig c = flight_config();
  const VehicleConfig v = testing::repo_vehicle();
  const guidance::LandAtGuidance land_at(c, v.max_thrust_n, v.throttle_min, v.throttle_max);
  auto planner = std::make_unique<PdgPlanner>(c.divert.limits, c.divert.weights, c.divert.search);
  constexpr std::uint8_t kBoth = guidance::kPdgGlideSlope | guidance::kPdgPropellant;
  for (const double mass_kg : {c.divert.limits.min_final_mass_kg, 860.0}) {
    const PdgInput in = start_at(c, 80.0, 20.0, Vec3{}, mass_kg);
    planner->request(in, 0.0);
    const PdgPlan& p = run(*planner);
    EXPECT_EQ(p.reasons, kBoth) << mass_kg;
    EXPECT_EQ(p.solves, 0) << mass_kg;
    EXPECT_EQ(land_at.check_target(in.position_m, in.velocity_mps, mass_kg, kPad), kBoth)
        << mass_kg;
  }
  // Inside the cone at the floor: PROPELLANT alone.
  const PdgInput inside = start_at(c, 50.0, 20.0, Vec3{}, 860.0);
  planner->request(inside, 0.0);
  EXPECT_EQ(run(*planner).reasons, guidance::kPdgPropellant);
  EXPECT_EQ(land_at.check_target(inside.position_m, inside.velocity_mps, 860.0, kPad),
            guidance::kPdgPropellant);
}

/// Flies a divert open loop (the estimate follows the plan exactly) and, at the first
/// re-plan, reports the vehicle `drop_m` below the glide-slope cone. Returns the re-plans
/// accepted and rejected.
struct ReplanOutcome {
  int accepted = 0;
  int rejected = 0;
  double deficit_m = 0.0;  ///< How far the re-plan start was below the cone.
};

ReplanOutcome replan_below_the_cone(double recovery_s, double drop_m) {
  guidance::LandAtConfig c = flight_config();
  c.divert.replan_glide_recovery_s = recovery_s;
  auto divert = std::make_unique<guidance::DivertGuidance>(c.divert);
  const Vec3 gate = gate_of(c);
  const Vec3 hold = kPad + Vec3{-40.0, -30.0, 23.0};  // the 20 m hover over LP-1
  divert->begin(hold, 1150.0, gate, Vec3{}, 0.0);
  ReplanOutcome out;
  Vec3 pos = hold;
  Vec3 vel{};
  double mass = 1150.0;
  const double g0 = c.divert.limits.g0_mps2;
  for (double t = 0.0; t < 6.0 && out.accepted + out.rejected == 0; t += 0.01) {
    Vec3 reported = pos;
    if (divert->has_plan() && divert->replans() == 0) {
      // The re-plan starts from this estimate carried along the plan over the look-ahead:
      // report a height that puts that start drop_m below the cone.
      const guidance::PdgPlan& plan = divert->active_plan();
      const double tau = t - plan.t0_s;
      const Vec3 start =
          pos + (plan.trajectory.sample(tau + divert->replan_lookahead_s(), g0).position_m -
                 plan.trajectory.sample(tau, g0).position_m);
      const double r = std::hypot(start.x - gate.x, start.y - gate.y);
      reported.z += gate.z + (std::tan(c.divert.limits.glide_slope_rad) * r) - drop_m - start.z;
      out.deficit_m =
          guidance::glide_slope_deficit_m(c.divert.limits, start + (reported - pos), gate);
    }
    const guidance::DivertStatus st = divert->update(t, reported, vel, mass);
    if (st.plan_started && divert->replans() > 0) {
      ++out.accepted;
    }
    out.rejected += st.replan_rejected ? 1 : 0;
    if (divert->has_plan()) {
      pos = st.reference.position_m;
      vel = st.reference.velocity_mps;
      mass = st.reference.mass_kg;
    }
  }
  return out;
}

TEST(GuidanceDivert, AReplanStartingBelowTheConeRecoversInsideIt) {
  // 0.3 m below the cone: the re-plan exempts its first second from the cone and is flown.
  const ReplanOutcome with = replan_below_the_cone(1.0, 0.3);
  EXPECT_GT(with.deficit_m, 0.05);
  EXPECT_EQ(with.accepted, 1);
  EXPECT_EQ(with.rejected, 0);
  // Without the recovery interval the same re-plan is refused as a below-cone start, and the
  // active plan is kept.
  const ReplanOutcome without = replan_below_the_cone(0.0, 0.3);
  EXPECT_EQ(without.accepted, 0);
  EXPECT_EQ(without.rejected, 1);
}

TEST(GuidanceSearch, ThePlanStaysBelowTheLaunchCeiling) {
  guidance::LandAtConfig c = flight_config();
  EXPECT_NEAR(c.divert.limits.max_position_z_m, 53.0, 1e-9);  // 50 m base + 3 m CoM
  // A re-plan from below the cone far from the pad lofts; with a low ceiling the same plan
  // must stay under it.
  const auto top_of = [](const PdgPlan& p) {
    double top = -1e9;
    for (const Vec3& r : p.trajectory.position_m) {
      top = std::max(top, r.z);
    }
    return top;
  };
  PdgInput in = start_at(c, 60.0, 20.0, Vec3{}, 1150.0);
  in.glide_slope_from_s = 1.0;
  auto free_planner =
      std::make_unique<PdgPlanner>(c.divert.limits, c.divert.weights, c.divert.search);
  free_planner->request(in, 0.0);
  const PdgPlan& free_plan = run(*free_planner);
  ASSERT_TRUE(free_plan.feasible) << static_cast<int>(free_plan.reasons);
  const double free_top = top_of(free_plan);
  ASSERT_GT(free_top, in.position_m.z + 2.0);
  c.divert.limits.max_position_z_m = in.position_m.z + 1.0;
  auto capped = std::make_unique<PdgPlanner>(c.divert.limits, c.divert.weights, c.divert.search);
  capped->request(in, 0.0);
  const PdgPlan& p = run(*capped);
  ASSERT_TRUE(p.feasible) << static_cast<int>(p.reasons);
  EXPECT_LE(top_of(p), c.divert.limits.max_position_z_m + 0.01);
  std::printf("[ceiling] apex %.2f m without the ceiling, %.2f m under a %.2f m ceiling\n",
              free_top, top_of(p), c.divert.limits.max_position_z_m);
}

// --- Surveys behind docs/fsw/guidance.md (not run in CI) -----------------------------------

std::vector<Case> rest_grid(double mass) {
  std::vector<Case> cases;
  for (const double h : {2.0, 5.0, 8.0, 12.0, 16.0, 20.0, 25.0, 30.0, 35.0, 40.0, 45.0}) {
    for (const double d : {0.0, 5.0, 10.0, 20.0, 30.0, 40.0, 50.0, 60.0, 70.0}) {
      cases.push_back({d, h, Vec3{}, mass});
    }
  }
  return cases;
}

TEST(GuidanceSearchSurvey, DISABLED_RestStartsAgainstAScan) {
  for (const double tmin : {0.45, 0.42}) {
    const guidance::LandAtConfig c = flight_config(tmin);
    for (const double mass : {1180.0, 1050.0, 950.0, 920.0, 900.0}) {
      const Tally t = compare(c, rest_grid(mass), 0.2, false);
      std::printf(
          "[survey] throttle_min %.2f mass %6.1f: %3d inside the cone, %3d with a "
          "valid plan in the scan, %d refused by the planner, worst excess %.2f %%\n",
          tmin, mass, t.cases, t.scan_valid, t.refused, t.worst_excess_pct);
    }
  }
}

TEST(GuidanceSearchSurvey, DISABLED_MovingStartsAgainstAScan) {
  const guidance::LandAtConfig c = flight_config();
  std::vector<Case> cases;
  for (const double mass : {1150.0, 1000.0}) {
    for (const double d : {10.0, 30.0, 50.0}) {
      for (const double h : {10.0, 20.0, 35.0}) {
        for (const Vec3& v : {Vec3{-4.0, -3.0, 0.0}, Vec3{2.4, 1.8, 0.0}, Vec3{0.0, 3.0, -1.5},
                              Vec3{-1.6, -1.2, 2.0}, Vec3{0.0, 0.0, -3.0}}) {
          cases.push_back({d, h, v, mass});
        }
      }
    }
  }
  const Tally t = compare(c, cases, 0.2, false);
  std::printf(
      "[survey] moving: %d inside the cone, %d with a valid plan in the scan, %d "
      "refused by the planner, worst excess %.2f %%\n",
      t.cases, t.scan_valid, t.refused, t.worst_excess_pct);
}

}  // namespace
}  // namespace hoverslam
