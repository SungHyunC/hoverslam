// The planner thread and the fixed-cycle handoff (docs/fsw/guidance.md, "Planner thread and
// handoff"): the thread decides when a plan is done, never what it is.

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "hoverslam/config.hpp"
#include "hoverslam/guidance/divert.hpp"
#include "hoverslam/guidance/pdg.hpp"
#include "hoverslam/guidance/pdg_planner.hpp"
#include "hoverslam/guidance/plan_worker.hpp"
#include "hoverslam/linalg.hpp"
#include "support/repo_config.hpp"

namespace hoverslam::guidance {
namespace {

constexpr std::size_t kStackBytes = 256 * 1024;

DivertConfig config() {
  const VehicleConfig v = testing::repo_vehicle();
  DivertConfig cfg;
  cfg.limits.g0_mps2 = v.g0_mps2;
  cfg.limits.isp_s = v.isp_s;
  cfg.limits.thrust_min_n = 0.45 * v.max_thrust_n;
  cfg.limits.thrust_max_n = 0.85 * v.max_thrust_n;
  cfg.limits.min_final_mass_kg = v.dry_mass_kg + v.propellant_reserve_kg;
  return cfg;
}

double start_mass() {
  const VehicleConfig v = testing::repo_vehicle();
  return v.dry_mass_kg + v.propellant_reserve_kg + 120.0;
}

/// A first plan from a hover at 23 m to a gate 41 m away.
PlanRequest search_request() {
  PlanRequest r;
  r.input.position_m = Vec3{0.0, 0.0, 23.0};
  r.input.mass_kg = start_mass();
  r.input.target_position_m = Vec3{40.0, 10.0, 11.0};
  r.t0_s = 0.25;
  return r;
}

/// A re-plan: a window search with four evaluations from a moving start.
PlanRequest window_request() {
  PlanRequest r = search_request();
  r.input.position_m = Vec3{12.0, 3.0, 20.0};
  r.input.velocity_mps = Vec3{4.0, 1.0, -0.5};
  r.input.thrust_accel_mps2 = Vec3{0.3, 0.1, 9.8};
  r.window = true;
  r.tf_lo_s = 6.0;
  r.tf_hi_s = 8.0;
  r.evaluations = 4;
  return r;
}

/// Bit-for-bit equal (exact double comparison).
bool same(const Vec3& a, const Vec3& b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

void expect_same_plan(const PdgPlan& a, const PdgPlan& b) {
  EXPECT_EQ(a.feasible, b.feasible);
  EXPECT_EQ(a.reasons, b.reasons);
  EXPECT_EQ(a.converged, b.converged);
  EXPECT_EQ(a.t0_s, b.t0_s);
  EXPECT_EQ(a.solves, b.solves);
  EXPECT_EQ(a.iterations, b.iterations);
  EXPECT_EQ(a.units, b.units);
  const PdgTrajectory& x = a.trajectory;
  const PdgTrajectory& y = b.trajectory;
  EXPECT_EQ(x.tf_s, y.tf_s);
  EXPECT_EQ(x.cost, y.cost);
  EXPECT_EQ(x.propellant_kg, y.propellant_kg);
  for (std::size_t k = 0; k <= PdgTrajectory::kN; ++k) {
    EXPECT_TRUE(same(x.position_m[k], y.position_m[k])) << "node " << k;
    EXPECT_TRUE(same(x.velocity_mps[k], y.velocity_mps[k])) << "node " << k;
    if (k < PdgTrajectory::kN) {
      EXPECT_TRUE(same(x.thrust_accel_mps2[k], y.thrust_accel_mps2[k])) << "interval " << k;
    }
    EXPECT_EQ(x.mass_kg[k], y.mass_kg[k]) << "node " << k;
  }
}

std::unique_ptr<PlanWorker> make_worker() {
  const DivertConfig c = config();
  return std::make_unique<PlanWorker>(c.limits, c.weights, c.search);
}

TEST(PlanWorker, TheThreadGivesTheInlinePlansBitForBit) {
  auto inline_worker = make_worker();
  auto threaded = make_worker();
  ASSERT_TRUE(threaded->start_thread(kStackBytes, 10));
  ASSERT_TRUE(threaded->threaded());
  for (const PlanRequest& r : {search_request(), window_request(), search_request()}) {
    PdgPlan a;
    PdgPlan b;
    inline_worker->post(r);
    threaded->post(r);
    ASSERT_TRUE(inline_worker->take(true, a));
    ASSERT_TRUE(threaded->take(true, b));
    EXPECT_TRUE(a.feasible);
    expect_same_plan(a, b);
    EXPECT_FALSE(threaded->outstanding());
  }
  threaded->stop_thread();
  const PlanWorkerStats s = threaded->stats();
  EXPECT_EQ(s.solved, 3);
  EXPECT_EQ(s.abandoned, 0);
  EXPECT_GT(s.max_search_ns, 0);
  EXPECT_GT(s.max_window_ns, 0);
  EXPECT_LE(s.max_units, threaded->max_units(search_request()));
  // The painted stack: used, and well inside its size.
  const std::size_t used = threaded->stack_high_water_bytes();
  std::printf("[plan worker] stack %zu of %zu bytes; search %.2f ms, window %.2f ms, %d units\n",
              used, threaded->stack_bytes(), 1e-6 * static_cast<double>(s.max_search_ns),
              1e-6 * static_cast<double>(s.max_window_ns), s.max_units);
  EXPECT_GT(used, 0U);
  EXPECT_LT(used, threaded->stack_bytes() / 4);
}

TEST(PlanWorker, OnlyTheLastRequestIsTaken) {
  auto reference = make_worker();
  PdgPlan expected;
  reference->post(window_request());
  ASSERT_TRUE(reference->take(true, expected));
  for (const bool threaded : {false, true}) {
    auto w = make_worker();
    if (threaded) {
      ASSERT_TRUE(w->start_thread(kStackBytes, 10));
    }
    w->hold_for_test(true);
    w->post(search_request());  // abandoned before it starts
    w->post(window_request());
    w->hold_for_test(false);
    PdgPlan got;
    ASSERT_TRUE(w->take(true, got));
    expect_same_plan(got, expected);
    EXPECT_FALSE(w->take(true, got)) << "a request is taken at most once";
    EXPECT_EQ(w->stats().abandoned, 1);
    // A request abandoned while it is being solved: the next one is still exact.
    w->post(search_request());
    w->post(window_request());
    ASSERT_TRUE(w->take(true, got));
    expect_same_plan(got, expected);
    w->stop_thread();
  }
}

TEST(PlanWorker, ANotFinishedPlanIsNotTakenWithoutWaiting) {
  for (const bool threaded : {false, true}) {
    auto w = make_worker();
    if (threaded) {
      ASSERT_TRUE(w->start_thread(kStackBytes, 10));
    }
    PdgPlan got;
    EXPECT_FALSE(w->take(false, got)) << "nothing posted";
    EXPECT_FALSE(w->take(true, got)) << "nothing posted";
    w->hold_for_test(true);
    w->post(search_request());
    EXPECT_TRUE(w->outstanding());
    EXPECT_FALSE(w->take(false, got));  // an overrun: the caller abandons the request
    w->cancel();
    EXPECT_FALSE(w->outstanding());
    EXPECT_EQ(w->stats().abandoned, 1);
    w->hold_for_test(false);
    EXPECT_FALSE(w->take(true, got)) << "a cancelled request is never taken";
    // Cancelled while the thread is solving it: stop_thread() still returns promptly.
    w->post(search_request());
    w->cancel();
    w->stop_thread();
    EXPECT_FALSE(w->threaded());
  }
}

/// A divert flown with perfect tracking (the vehicle follows the reference); every reference
/// is recorded.
struct Flight {
  std::vector<PdgSample> references;
  int replans = 0;
  int overruns = 0;
  DivertPhase phase = DivertPhase::kIdle;
};

Flight fly(DivertGuidance& divert) {
  Flight f;
  Vec3 pos{0.0, 0.0, 23.0};
  Vec3 vel{};
  double mass = start_mass();
  divert.begin(pos, mass, Vec3{40.0, 10.0, 11.0}, Vec3{}, 0.0);
  for (int i = 0; i < 3000 && divert.phase() != DivertPhase::kArrived &&
                  divert.phase() != DivertPhase::kFailed;
       ++i) {
    const double t = 0.01 * static_cast<double>(i);
    const DivertStatus st = divert.update(t, pos, vel, mass);
    f.references.push_back(st.reference);
    pos = st.reference.position_m;
    vel = st.reference.velocity_mps * 1.01;
    mass = std::min(mass, st.reference.mass_kg);
  }
  f.replans = divert.replans();
  f.overruns = divert.overruns();
  f.phase = divert.phase();
  return f;
}

TEST(PlanWorker, ADivertFliesTheSameThreadedAndInline) {
  auto inline_divert = std::make_unique<DivertGuidance>(config());
  auto threaded_divert = std::make_unique<DivertGuidance>(config());
  ASSERT_TRUE(threaded_divert->start_planner_thread(kStackBytes, 10));
  const Flight a = fly(*inline_divert);
  const Flight b = fly(*threaded_divert);
  threaded_divert->stop_planner_thread();
  EXPECT_EQ(a.phase, DivertPhase::kArrived);
  EXPECT_GE(a.replans, 2);
  EXPECT_EQ(a.replans, b.replans);
  EXPECT_EQ(b.overruns, 0);
  ASSERT_EQ(a.references.size(), b.references.size());
  for (std::size_t i = 0; i < a.references.size(); ++i) {
    const PdgSample& x = a.references[i];
    const PdgSample& y = b.references[i];
    ASSERT_TRUE(same(x.position_m, y.position_m) && same(x.velocity_mps, y.velocity_mps) &&
                same(x.thrust_accel_mps2, y.thrust_accel_mps2) && x.mass_kg == y.mass_kg)
        << "cycle " << i;
  }
}

TEST(PlanWorker, TheFirstPlanStartsAtItsHandoffCycle) {
  auto divert = std::make_unique<DivertGuidance>(config());
  const int k = divert->config().first_plan_handoff_cycles;
  divert->begin(Vec3{0.0, 0.0, 23.0}, start_mass(), Vec3{40.0, 10.0, 11.0}, Vec3{}, 1.0);
  EXPECT_DOUBLE_EQ(divert->first_plan_start_s(), 1.0 + 0.01 * k);
  for (int i = 0; i <= k; ++i) {
    const DivertStatus st =
        divert->update(1.0 + (0.01 * i), Vec3{0.0, 0.0, 23.0}, Vec3{}, start_mass());
    EXPECT_EQ(st.plan_started, i == k) << "cycle N + " << i;
  }
  EXPECT_EQ(divert->active_plan().t0_s, divert->first_plan_start_s());
}

TEST(PlanWorker, OverrunsInRealTime) {
  // A first plan not ready at N + K fails the divert.
  auto divert = std::make_unique<DivertGuidance>(config());
  divert->set_wait_for_plans(false);
  divert->worker_for_test().hold_for_test(true);
  divert->begin(Vec3{0.0, 0.0, 23.0}, start_mass(), Vec3{40.0, 10.0, 11.0}, Vec3{}, 0.0);
  const int k = divert->config().first_plan_handoff_cycles;
  for (int i = 0; i < k; ++i) {
    EXPECT_FALSE(divert->update(0.01 * i, Vec3{0.0, 0.0, 23.0}, Vec3{}, start_mass()).failed);
  }
  const DivertStatus st = divert->update(0.01 * k, Vec3{0.0, 0.0, 23.0}, Vec3{}, start_mass());
  EXPECT_TRUE(st.failed);
  EXPECT_TRUE(st.planner_overrun);
  EXPECT_EQ(divert->phase(), DivertPhase::kFailed);
  EXPECT_FALSE(divert->worker().outstanding());

  // A re-plan not ready at its N + K keeps the active plan; the next one is taken.
  auto d2 = std::make_unique<DivertGuidance>(config());
  d2->set_wait_for_plans(false);
  Vec3 pos{0.0, 0.0, 23.0};
  Vec3 vel{};
  double mass = start_mass();
  d2->begin(pos, mass, Vec3{40.0, 10.0, 11.0}, Vec3{}, 0.0);
  int overruns = 0;
  int replans_taken = 0;
  for (int i = 0; i < 3000 && d2->phase() != DivertPhase::kArrived; ++i) {
    const double t = 0.01 * static_cast<double>(i);
    // Hold the planner across the first re-plan only.
    d2->worker_for_test().hold_for_test(d2->replans() == 1 && overruns == 0);
    const std::uint32_t before = d2->has_plan() ? 1U : 0U;
    const DivertStatus s2 = d2->update(t, pos, vel, mass);
    if (s2.planner_overrun) {
      ++overruns;
      EXPECT_FALSE(s2.failed);
      EXPECT_EQ(d2->phase(), DivertPhase::kTracking);
      EXPECT_TRUE(d2->has_plan());
    }
    if (s2.plan_started && before == 1U) {
      ++replans_taken;
    }
    pos = s2.reference.position_m;
    vel = s2.reference.velocity_mps * 1.01;
    mass = std::min(mass, s2.reference.mass_kg);
  }
  d2->worker_for_test().hold_for_test(false);
  EXPECT_EQ(overruns, 1);
  EXPECT_EQ(d2->overruns(), 1);
  EXPECT_GE(replans_taken, 1);
  EXPECT_EQ(d2->phase(), DivertPhase::kArrived);
}

TEST(PlanWorker, AReplanStartsAtItsHandoffCycle) {
  // Posted at cycle N, a re-plan is taken exactly at N + K and starts at MET(N) + K cycles.
  auto divert = std::make_unique<DivertGuidance>(config());
  const int k = divert->config().replan_handoff_cycles;
  ASSERT_EQ(k, 10);
  Vec3 pos{0.0, 0.0, 23.0};
  Vec3 vel{};
  double mass = start_mass();
  divert->begin(pos, mass, Vec3{40.0, 10.0, 11.0}, Vec3{}, 0.0);
  int posted_at = -1;
  int checked = 0;
  for (int i = 0; i < 3000 && divert->phase() != DivertPhase::kArrived; ++i) {
    const double t = 0.01 * static_cast<double>(i);
    const int replans = divert->replans();
    const DivertStatus st = divert->update(t, pos, vel, mass);
    if (posted_at >= 0) {
      const bool due = i == posted_at + k;
      EXPECT_EQ(st.plan_started || st.replan_rejected, due) << "cycle N + " << (i - posted_at);
      if (due) {
        ASSERT_TRUE(st.plan_started) << "the re-plan is feasible";
        EXPECT_DOUBLE_EQ(divert->active_plan().t0_s, (0.01 * posted_at) + (0.01 * k));
        EXPECT_DOUBLE_EQ(divert->active_plan().t0_s, t);
        posted_at = -1;
        ++checked;
      }
    }
    if (divert->replans() > replans) {
      posted_at = i;
    }
    pos = st.reference.position_m;
    vel = st.reference.velocity_mps * 1.01;
    mass = std::min(mass, st.reference.mass_kg);
  }
  EXPECT_GE(checked, 2);
}

TEST(PlanWorker, TheWaitIsReportedOnlyInTheCycleThatTakes) {
  // As fast as possible, threaded: the handoff blocks for the plan, and that wait is
  // reported in the cycle that took it and in no other (the executive subtracts it from
  // that cycle's time).
  auto divert = std::make_unique<DivertGuidance>(config());
  ASSERT_TRUE(divert->start_planner_thread(kStackBytes, 10));
  PlanWorker& w = divert->worker_for_test();
  w.pause_after_units_for_test(1);  // the first plan is still being solved at its handoff
  std::thread release([&w] {
    w.wait_paused_for_test();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    w.release_pause_for_test();
  });
  Vec3 pos{0.0, 0.0, 23.0};
  Vec3 vel{};
  double mass = start_mass();
  divert->begin(pos, mass, Vec3{40.0, 10.0, 11.0}, Vec3{}, 0.0);
  const int k = divert->config().first_plan_handoff_cycles;
  int waited = 0;
  int handoffs = 0;
  for (int i = 0; i < 3000 && divert->phase() != DivertPhase::kArrived; ++i) {
    const double t = 0.01 * static_cast<double>(i);
    const DivertStatus st = divert->update(t, pos, vel, mass);
    const bool handoff = st.plan_started || st.replan_rejected;
    handoffs += handoff ? 1 : 0;
    if (i == k) {
      EXPECT_TRUE(st.plan_started);
      EXPECT_GE(st.wait_ns, 10'000'000) << "the first plan's handoff waited for the pause";
    }
    if (st.wait_ns > 0) {
      ++waited;
      EXPECT_TRUE(handoff) << "a wait reported in cycle " << i << ", which took no plan";
    }
    pos = st.reference.position_m;
    vel = st.reference.velocity_mps * 1.01;
    mass = std::min(mass, st.reference.mass_kg);
  }
  release.join();
  divert->stop_planner_thread();
  EXPECT_EQ(divert->phase(), DivertPhase::kArrived);
  EXPECT_GE(handoffs, 3);
  EXPECT_GE(waited, 1);
  EXPECT_LE(waited, handoffs);
}

TEST(PlanWorker, AThreadedPlanOverrunsMidSolveInBothPhases) {
  // Real time, threaded: the thread is stopped mid-solve (busy) at the handoff, take(false)
  // fails and cancel() lands while the request is being solved. Run under TSan in CI.
  {
    auto divert = std::make_unique<DivertGuidance>(config());
    ASSERT_TRUE(divert->start_planner_thread(kStackBytes, 10));
    divert->set_wait_for_plans(false);
    PlanWorker& w = divert->worker_for_test();
    w.pause_after_units_for_test(5);
    divert->begin(Vec3{0.0, 0.0, 23.0}, start_mass(), Vec3{40.0, 10.0, 11.0}, Vec3{}, 0.0);
    w.wait_paused_for_test();
    const int k = divert->config().first_plan_handoff_cycles;
    DivertStatus st;
    for (int i = 0; i <= k; ++i) {
      st = divert->update(0.01 * i, Vec3{0.0, 0.0, 23.0}, Vec3{}, start_mass());
      EXPECT_EQ(st.planner_overrun, i == k) << "cycle N + " << i;
    }
    EXPECT_TRUE(st.failed);
    EXPECT_EQ(divert->phase(), DivertPhase::kFailed);
    EXPECT_FALSE(w.outstanding());
    w.release_pause_for_test();  // the thread finds its request abandoned and drops it
    divert->stop_planner_thread();
    EXPECT_EQ(w.stats().solved, 0);
    EXPECT_EQ(w.stats().abandoned, 1);
  }
  {
    auto divert = std::make_unique<DivertGuidance>(config());
    ASSERT_TRUE(divert->start_planner_thread(kStackBytes, 10));
    PlanWorker& w = divert->worker_for_test();
    Vec3 pos{0.0, 0.0, 23.0};
    Vec3 vel{};
    double mass = start_mass();
    divert->begin(pos, mass, Vec3{40.0, 10.0, 11.0}, Vec3{}, 0.0);
    int overruns = 0;
    bool armed = false;
    bool released = false;
    for (int i = 0; i < 3000 && divert->phase() != DivertPhase::kArrived; ++i) {
      const double t = 0.01 * static_cast<double>(i);
      const int replans = divert->replans();
      const DivertStatus st = divert->update(t, pos, vel, mass);
      if (st.plan_started && !armed) {
        // The first plan is active and nothing is outstanding: the next request (the
        // first re-plan) stops after 3 units, and its handoff no longer waits.
        armed = true;
        w.pause_after_units_for_test(3);
        divert->set_wait_for_plans(false);
      }
      if (armed && !released && divert->replans() > replans) {
        w.wait_paused_for_test();  // the re-plan is mid-solve
      }
      if (st.planner_overrun) {
        ++overruns;
        EXPECT_FALSE(st.failed);
        EXPECT_EQ(divert->phase(), DivertPhase::kTracking);
        EXPECT_TRUE(divert->has_plan()) << "the active plan is kept";
        EXPECT_FALSE(w.outstanding());
        w.release_pause_for_test();
        released = true;
        divert->set_wait_for_plans(true);
      }
      pos = st.reference.position_m;
      vel = st.reference.velocity_mps * 1.01;
      mass = std::min(mass, st.reference.mass_kg);
    }
    divert->stop_planner_thread();
    EXPECT_EQ(overruns, 1);
    EXPECT_EQ(divert->overruns(), 1);
    EXPECT_EQ(divert->phase(), DivertPhase::kArrived);
    EXPECT_GE(divert->replans(), 2) << "re-plans after the overrun are taken";
  }
}

TEST(PlanWorker, AnAdoptedPlanDoesNotDependOnWhenTheRequestBeforeWasCancelled) {
  // A request cancelled before it completes, or after (its result never taken), leaves no
  // trace in the next plan: the plan carries no count of completed solves.
  auto reference = make_worker();
  PdgPlan expected;
  reference->post(window_request());
  ASSERT_TRUE(reference->take(true, expected));
  for (const bool after : {false, true}) {
    auto w = make_worker();
    ASSERT_TRUE(w->start_thread(kStackBytes, 10));
    if (!after) {
      w->pause_after_units_for_test(2);
    }
    w->post(search_request());
    if (after) {
      for (int i = 0; i < 10000 && w->stats().solved == 0; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      ASSERT_EQ(w->stats().solved, 1) << "completed, not taken";
    } else {
      w->wait_paused_for_test();
    }
    w->cancel();
    w->release_pause_for_test();
    w->post(window_request());
    PdgPlan got;
    ASSERT_TRUE(w->take(true, got));
    expect_same_plan(got, expected);
    w->stop_thread();
    EXPECT_EQ(w->stats().abandoned, after ? 0 : 1);
  }
}

}  // namespace
}  // namespace hoverslam::guidance
