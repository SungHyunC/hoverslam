// Closed-loop divert against fsw's own models: the flight computer flies the test plant to a
// hover; then the divert manager (planner + re-planning), the plan tracker and fsw's attitude
// controller fly a 50 m divert to the gate 8 m above the target pad, with fsw's estimator (the
// navigation filter) and mass model in the loop. The printed lines are quoted in
// docs/fsw/guidance.md.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <optional>
#include <random>
#include <span>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "hoverslam/config.hpp"
#include "hoverslam/controllers.hpp"
#include "hoverslam/estimator.hpp"
#include "hoverslam/flight_computer.hpp"
#include "hoverslam/guidance/divert.hpp"
#include "hoverslam/guidance/pdg.hpp"
#include "hoverslam/guidance/tracker.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/nav/nav_filter.hpp"
#include "hoverslam/nav_estimator.hpp"
#include "support/plant.hpp"
#include "support/repo_config.hpp"

namespace hoverslam::guidance {
namespace {

using msgs::FlightMode;
using testing::Plant;
using testing::PlantOptions;

/// Gate 8 m above the pad: the CoM is 3 m above the base when upright.
constexpr double kGateHeightM = 8.0;

/// The divert configuration fsw flies with (land_at_config of the repo's vehicle and
/// fsw.toml): the plan keeps throttle margin for the tracker (0.42 to 0.85 of full thrust; the
/// engine runs 0.40 to 1.00), ends at the 875 kg floor at the latest and tilts at most
/// 10 degrees; the tracker may tilt up to 16 degrees.
DivertConfig divert_config(const VehicleConfig& v) {
  return land_at_config(v, testing::repo_fsw_config()).divert;
}

struct DivertRun {
  bool arrived = false;
  bool failed = false;
  double plan_tf_s = 0.0;
  double plan_propellant_kg = 0.0;
  double propellant_kg = 0.0;         ///< Truth, from the plan start to arrival.
  double arrival_horizontal_m = 0.0;  ///< Truth CoM to gate, at the end of the plan.
  double arrival_vertical_m = 0.0;
  double arrival_speed_mps = 0.0;
  double hold_error_max_m = 0.0;      ///< Truth, during 3 s at the gate after arrival.
  double max_tracking_error_m = 0.0;  ///< Truth versus the plan reference.
  double max_tilt_rad = 0.0;          ///< Truth.
  int throttle_saturated_cycles = 0;
  int throttle_floor_cycles = 0;  ///< Of which at the engine's minimum (0.40).
  int replans = 0;
  int replans_rejected = 0;
  double trim_max_mrad = 0.0;          ///< Largest gimbal trim during the divert.
  double gate_arrival_moved_s = 0.0;   ///< Last plan's arrival time minus the first plan's.
  std::vector<double> plan_arrival_s;  ///< Arrival time of each plan that took over.
  std::vector<double> cycle_us;        ///< Guidance time per cycle (divert + tracker).
};

/// Adds an independent N(0, sigma) error per axis to the velocity the divert manager sees,
/// every cycle: a re-plan starts from a state a few cm/s off the estimate. The tracker
/// still flies the estimate.
struct ReplanPerturbation {
  double sigma_mps = 0.0;
  std::uint32_t seed = 0;
};

DivertRun fly_divert(const PlantOptions& options, const Vec3& pad_xy,
                     const VehicleConfig& plant_vehicle,
                     const std::optional<DivertConfig>& divert_cfg = std::nullopt,
                     const ReplanPerturbation& perturb = {}) {
  // fsw models the repo vehicle with the plant's propellant load (the dispersion tests change
  // only the plant's engine).
  VehicleConfig vehicle = testing::repo_vehicle();
  vehicle.propellant_kg = plant_vehicle.propellant_kg;
  const FswConfig config = testing::repo_fsw_config();
  auto plant = std::make_unique<Plant>(plant_vehicle, options);
  // fsw's estimator for stage 2: a copy of the flight computer's, stepped beside it on the same
  // frames from the start (the navigation filter, with the stage-1 estimator as its backup).
  const nav::Params nav_params = testing::repo_nav_params(vehicle);
  auto est = std::make_unique<NavEstimator>(vehicle, config.estimator, nav_params);
  const std::vector<SequenceEntry> no_sequence;
  auto fc = std::make_unique<FlightComputer>(vehicle, config, nav_params, no_sequence,
                                             testing::repo_site());

  // --- Stage 1: ARM, LAUNCH to 20 m with a long hover, fly until 3 s into HOVER. ---
  msgs::Command arm{};
  arm.cmd_seq = 1;
  arm.opcode = msgs::CommandOpcode::kArm;
  msgs::Command launch{};
  launch.cmd_seq = 2;
  launch.opcode = msgs::CommandOpcode::kLaunch;
  launch.target_altitude_m = 20.0F;
  launch.hover_duration_s = 60.0F;
  msgs::SensorFrame frame = plant->sense();
  double hover_since = -1.0;
  while (plant->time_s() < 60.0) {
    if (std::abs(plant->time_s() - 1.0) < 1e-9) {
      fc->enqueue_uplink(arm);
    }
    if (std::abs(plant->time_s() - 2.0) < 1e-9) {
      fc->enqueue_uplink(launch);
    }
    est->update(frame, plant->meta(), 0.01);
    est->select(false);
    const msgs::ActuatorCommand cmd = fc->step(frame, plant->meta());
    while (fc->events().pop().has_value()) {
    }
    if (fc->mode() == FlightMode::kHover && hover_since < 0.0) {
      hover_since = plant->time_s();
    }
    plant->advance(cmd);
    frame = plant->sense();
    if (hover_since >= 0.0 && plant->time_s() - hover_since >= 3.0) {
      break;
    }
  }
  EXPECT_GE(hover_since, 0.0) << "never reached HOVER";

  // --- Stage 2: divert, with the flight computer's estimator and mass model. ---
  const DivertConfig dcfg = divert_cfg.value_or(divert_config(vehicle));
  TrackerConfig tcfg;
  // fsw's attitude controller carries on, with the gimbal trim it learned in stage 1 and its
  // observer running (airborne and thrusting), as in the flight computer's LAND_AT.
  AttitudeController attitude = fc->attitude();
  attitude.set_trim_integration(true);
  PlanTracker tracker(tcfg, vehicle.g0_mps2, vehicle.max_thrust_n, vehicle.throttle_min,
                      vehicle.throttle_max);
  auto divert = std::make_unique<DivertGuidance>(dcfg);
  double mass = fc->mass_kg();
  const Vec3 gate{pad_xy.x, pad_xy.y, kGateHeightM + vehicle.com_height_above_base_m};
  double t = static_cast<double>(plant->meta().met_us) * 1e-6;
  divert->begin(est->state().position_m, mass, gate, Vec3{}, t);

  DivertRun r;
  std::mt19937 rng(perturb.seed);
  std::normal_distribution<double> noise(0.0, 1.0);
  double plan_start_mass = 0.0;
  double arrival_time = -1.0;
  const double dt = 0.01;
  msgs::ActuatorCommand cmd{};
  cmd.engine_on = true;
  cmd.mode = FlightMode::kHover;
  while (plant->time_s() < 120.0) {
    t = static_cast<double>(plant->meta().met_us) * 1e-6;
    // fsw's mass and thrust model: thrust from chamber pressure, Isp mass flow.
    const double thrust =
        std::clamp(frame.engine_chamber_pressure_pa / vehicle.chamber_pressure_max_pa, 0.0, 1.5) *
        vehicle.max_thrust_n;
    mass -= thrust / (vehicle.isp_s * vehicle.g0_mps2) * dt;
    est->set_thrust_estimate(thrust, mass);
    est->update(frame, plant->meta(), dt);
    est->select(false);
    const NavState& nav = est->state();

    const auto c0 = std::chrono::steady_clock::now();
    Vec3 divert_velocity = nav.velocity_mps;
    if (perturb.sigma_mps > 0.0) {
      divert_velocity += Vec3{noise(rng), noise(rng), noise(rng)} * perturb.sigma_mps;
    }
    const DivertStatus st = divert->update(t, nav.position_m, divert_velocity, mass);
    const TrackerOutput tr = tracker.update(st.reference, nav.position_m, nav.velocity_mps, mass,
                                            body_z_in_world(nav.attitude), true, dt);
    const auto c1 = std::chrono::steady_clock::now();
    r.cycle_us.push_back(std::chrono::duration<double, std::micro>(c1 - c0).count());

    const AttitudeOutput a =
        attitude.update(tr.thrust_dir_world, nav.attitude, nav.body_rate_radps, thrust,
                        vehicle.inertia_at(mass), dt, tcfg.max_tilt_rad);
    r.trim_max_mrad = std::max({r.trim_max_mrad, 1e3 * std::abs(attitude.trim_rad()[0]),
                                1e3 * std::abs(attitude.trim_rad()[1])});
    cmd.throttle = tr.throttle;
    cmd.gimbal_angle_cmd_rad = a.gimbal_rad;
    EXPECT_TRUE(std::isfinite(cmd.throttle) && std::isfinite(a.gimbal_rad[0]) &&
                std::isfinite(a.gimbal_rad[1]));

    if (st.failed) {
      r.failed = true;
      break;
    }
    if (st.plan_started) {
      const PdgPlan& p = divert->active_plan();
      r.plan_arrival_s.push_back(p.t0_s + p.trajectory.tf_s);
      r.gate_arrival_moved_s = r.plan_arrival_s.back() - r.plan_arrival_s.front();
    }
    if (st.plan_started && plan_start_mass == 0.0) {
      plan_start_mass = plant->mass();
      r.plan_tf_s = divert->active_plan().trajectory.tf_s;
      r.plan_propellant_kg = divert->active_plan().trajectory.propellant_kg;
    }
    if (st.phase == DivertPhase::kTracking) {
      r.max_tracking_error_m =
          std::max(r.max_tracking_error_m, norm(st.reference.position_m - plant->position()));
      r.throttle_saturated_cycles += tr.throttle_saturated ? 1 : 0;
      r.throttle_floor_cycles +=
          tr.throttle_saturated && tr.throttle <= vehicle.throttle_min ? 1 : 0;
    }
    if (st.phase == DivertPhase::kArrived && arrival_time < 0.0) {
      arrival_time = t;
      r.arrived = true;
      const Vec3 d = plant->position() - gate;
      r.arrival_horizontal_m = std::hypot(d.x, d.y);
      r.arrival_vertical_m = std::abs(d.z);
      r.arrival_speed_mps = norm(plant->velocity());
      r.propellant_kg = plan_start_mass - plant->mass();
    }
    if (arrival_time >= 0.0) {
      r.hold_error_max_m = std::max(r.hold_error_max_m, norm(plant->position() - gate));
      if (t - arrival_time >= 3.0) {
        break;
      }
    }
    r.max_tilt_rad = std::max(r.max_tilt_rad, tilt_angle(plant->attitude()));
    plant->advance(cmd);
    frame = plant->sense();
  }
  r.replans = divert->replans();
  r.replans_rejected = divert->replans_rejected();
  return r;
}

void print(const char* name, const DivertRun& r) {
  std::vector<double> us = r.cycle_us;
  std::sort(us.begin(), us.end());
  double sum = 0.0;
  for (const double u : us) {
    sum += u;
  }
  const double mean = us.empty() ? 0.0 : sum / static_cast<double>(us.size());
  const double p99 = us.empty() ? 0.0 : us[(us.size() * 99) / 100];
  const double mx = us.empty() ? 0.0 : us.back();
  std::printf(
      "[%s] plan tf %.2f s, plan propellant %.1f kg, flown %.1f kg; arrival %.2f m horizontal "
      "%.2f m vertical %.2f m/s; hold error max %.2f m; tracking error max %.2f m; max tilt %.1f "
      "deg; throttle saturated %d cycles (%d at the floor); re-plans %d (%d rejected), gate "
      "arrival moved %+.2f s; gimbal trim max %.3f mrad; guidance per cycle mean %.1f us p99 "
      "%.1f us max %.1f us\n",
      name, r.plan_tf_s, r.plan_propellant_kg, r.propellant_kg, r.arrival_horizontal_m,
      r.arrival_vertical_m, r.arrival_speed_mps, r.hold_error_max_m, r.max_tracking_error_m,
      r.max_tilt_rad * 180.0 / M_PI, r.throttle_saturated_cycles, r.throttle_floor_cycles,
      r.replans, r.replans_rejected, r.gate_arrival_moved_s, r.trim_max_mrad, mean, p99, mx);
}

void expect_good_divert(const DivertRun& r, double max_arrival_speed_mps = 0.5,
                        double max_propellant_over_plan = 1.15) {
  ASSERT_FALSE(r.failed);
  ASSERT_TRUE(r.arrived);
  EXPECT_LT(r.arrival_horizontal_m, 1.0);
  EXPECT_LT(r.arrival_vertical_m, 0.5);
  EXPECT_LT(r.arrival_speed_mps, max_arrival_speed_mps);
  EXPECT_LT(r.hold_error_max_m, 1.5);
  EXPECT_LT(r.max_tilt_rad, 17.0 * M_PI / 180.0);  // ATTITUDE_LIMIT is 20 deg
  EXPECT_GE(r.replans, 1);
  // The flown propellant is close to the first plan's. Feedback costs a little, and a
  // re-plan that has to arrive later than the plan it replaces costs a few percent more.
  EXPECT_LT(r.propellant_kg, max_propellant_over_plan * r.plan_propellant_kg);
  EXPECT_GT(r.propellant_kg, 0.90 * r.plan_propellant_kg);
}

TEST(GuidanceTracking, NoiseFreeDivertArrivesAtTheGate) {
  const VehicleConfig v = testing::repo_vehicle();
  const DivertRun r = fly_divert(PlantOptions{}, Vec3{50.0, 0.0, 0.0}, v);
  print("noise-free", r);
  expect_good_divert(r);
}

TEST(GuidanceTracking, NoiseAndWindDivertArrivesAtTheGate) {
  const VehicleConfig v = testing::repo_vehicle();
  PlantOptions o;
  o.noise = true;
  o.seed = 7;
  o.wind_mps = Vec3{-3.0, 2.0, 0.0};  // 3.6 m/s, against the divert
  const DivertRun r = fly_divert(o, Vec3{50.0, 0.0, 0.0}, v);
  print("noise + 3.6 m/s headwind", r);
  expect_good_divert(r);
}

TEST(GuidanceTracking, LightVehicleDivertsCountTheThrottleFloor) {
  // 200 kg loaded: about 935 kg when the divert starts, so the plan ends near the 875 kg floor
  // and the tracker works close to the engine's 0.40 minimum (docs/fsw/guidance.md, Limits).
  VehicleConfig v = testing::repo_vehicle();
  v.propellant_kg = 200.0;
  PlantOptions o;
  o.noise = true;
  o.seed = 3;
  o.wind_mps = Vec3{2.0, 1.0, 0.0};
  const DivertRun east = fly_divert(o, Vec3{50.0, 0.0, 0.0}, v);
  print("light, 50 m east", east);
  expect_good_divert(east);
  const DivertRun diag = fly_divert(o, Vec3{40.0, 30.0, 0.0}, v);
  print("light, TP-1", diag);
  expect_good_divert(diag);
}

TEST(GuidanceTracking, DiagonalDivertWithThrustAndIspDispersion) {
  // The plant's engine is 3% weaker and 2% less efficient than fsw's model.
  VehicleConfig v = testing::repo_vehicle();
  v.max_thrust_n *= 0.97;
  v.isp_s *= 0.98;
  PlantOptions o;
  o.noise = true;
  o.seed = 11;
  o.wind_mps = Vec3{2.0, 2.0, 0.0};
  const DivertRun r = fly_divert(o, Vec3{-35.0, 35.0, 0.0}, v);
  print("diagonal, thrust -3%, Isp -2%, wind", r);
  expect_good_divert(r);
}

// --- Re-plan sensitivity (docs/fsw/guidance.md, "The diagonal case and re-plan sensitivity")
// The diagonal flight again, with every re-plan started from a state a few cm/s off the
// estimate (ReplanPerturbation, 3 cm/s per axis). The plan family (how far the gate arrival
// moved over the flight) and the propellant must not depend on which draw it is.

struct Spread {
  std::vector<double> moved_s;
  std::vector<double> propellant_kg;
  std::vector<double> speed_mps;
  int failed = 0;
};

/// The flights the perturbation is applied to.
struct PerturbScenario {
  const char* name;
  Vec3 pad_xy;
  Vec3 wind_mps;
  double thrust_scale;
  double isp_scale;
};

/// 0: the diagonal case (DiagonalDivertWithThrustAndIspDispersion). 1: TP-1 (40, 30) m with a
/// 6 m/s wind across the divert. 2: TP-1 with a 5 m/s headwind.
PerturbScenario perturb_scenario(int index) {
  switch (index) {
    case 1:
      return {"TP-1, 6 m/s crosswind", Vec3{40.0, 30.0, 0.0}, Vec3{-3.6, 4.8, 0.0}, 1.0, 1.0};
    case 2:
      return {"TP-1, 5 m/s headwind", Vec3{40.0, 30.0, 0.0}, Vec3{-4.0, -3.0, 0.0}, 1.0, 1.0};
    default:
      return {"diagonal", Vec3{-35.0, 35.0, 0.0}, Vec3{2.0, 2.0, 0.0}, 0.97, 0.98};
  }
}

Spread fly_perturbed(int draws, std::uint32_t first_seed, double sigma_mps, const DivertConfig& c,
                     int scenario = 0) {
  const PerturbScenario sc = perturb_scenario(scenario);
  VehicleConfig v = testing::repo_vehicle();
  v.max_thrust_n *= sc.thrust_scale;
  v.isp_s *= sc.isp_scale;
  PlantOptions o;
  o.noise = true;
  o.seed = 11;
  o.wind_mps = sc.wind_mps;
  Spread s;
  for (int i = 0; i < draws; ++i) {
    const ReplanPerturbation perturb{sigma_mps, first_seed + static_cast<std::uint32_t>(i)};
    const DivertRun r = fly_divert(o, sc.pad_xy, v, c, perturb);
    if (r.failed || !r.arrived) {
      ++s.failed;
      continue;
    }
    s.moved_s.push_back(r.gate_arrival_moved_s);
    s.propellant_kg.push_back(r.propellant_kg);
    s.speed_mps.push_back(r.arrival_speed_mps);
    std::printf("[perturbed %u] gate arrival moved %+.2f s, flown %.1f kg, arrival %.2f m/s\n",
                perturb.seed, r.gate_arrival_moved_s, r.propellant_kg, r.arrival_speed_mps);
  }
  std::sort(s.moved_s.begin(), s.moved_s.end());
  std::sort(s.propellant_kg.begin(), s.propellant_kg.end());
  std::sort(s.speed_mps.begin(), s.speed_mps.end());
  if (!s.moved_s.empty()) {
    const std::size_t n = s.moved_s.size();
    std::printf(
        "[perturbed, %zu flights, %d failed] gate arrival moved %+.2f / %+.2f / %+.2f s, flown "
        "%.1f / %.1f / %.1f kg, arrival speed %.2f / %.2f / %.2f m/s (min / median / max)\n",
        n, s.failed, s.moved_s.front(), s.moved_s[n / 2], s.moved_s.back(), s.propellant_kg.front(),
        s.propellant_kg[n / 2], s.propellant_kg.back(), s.speed_mps.front(), s.speed_mps[n / 2],
        s.speed_mps.back());
  }
  return s;
}

/// A few of the study's draws, in CI. Before the solver kept its last accurate iterate and
/// accepted a dual residual up to 1e-5, one of the first ten (1004) took another plan family
/// on main (#22's tree): the gate arrival moved further and the flight burnt more.
TEST(GuidanceTracking, ReplanChoiceIgnoresCmPerSecondStateErrors) {
#ifdef NDEBUG
  constexpr int kDraws = 10;
#else
  constexpr int kDraws = 3;
#endif
  const Spread s = fly_perturbed(kDraws, 1000, 0.03, divert_config(testing::repo_vehicle()));
  EXPECT_EQ(s.failed, 0);
  ASSERT_FALSE(s.moved_s.empty());
  // The unperturbed flight: +1.17 s, 55.6 kg, 0.24 m/s.
  EXPECT_LT(s.moved_s.back() - s.moved_s.front(), 0.05);
  EXPECT_LT(s.propellant_kg.back() - s.propellant_kg.front(), 0.3);
  EXPECT_LT(s.speed_mps.back(), 0.5);
}

/// The study quoted in the docs: HS_REPLAN_DRAWS flights (default 100) from seed
/// HS_REPLAN_FIRST (1000) with HS_REPLAN_SIGMA m/s per axis (0.03), on scenario
/// HS_REPLAN_SCENARIO (0, see perturb_scenario). A draw is off the family when its gate
/// arrival moved more than 0.05 s away from the unperturbed flight's. Run with
/// --gtest_also_run_disabled_tests.
TEST(GuidanceTracking, DISABLED_ReplanPerturbationStudy) {
  const auto env = [](const char* name, double fallback) {
    const char* value = std::getenv(name);
    return value != nullptr ? std::strtod(value, nullptr) : fallback;
  };
  const DivertConfig c = divert_config(testing::repo_vehicle());
  const int scenario = static_cast<int>(env("HS_REPLAN_SCENARIO", 0.0));
  const Spread nominal = fly_perturbed(1, 0, 0.0, c, scenario);
  ASSERT_EQ(nominal.moved_s.size(), 1U);
  const Spread s = fly_perturbed(static_cast<int>(env("HS_REPLAN_DRAWS", 100.0)),
                                 static_cast<std::uint32_t>(env("HS_REPLAN_FIRST", 1000.0)),
                                 env("HS_REPLAN_SIGMA", 0.03), c, scenario);
  int off = 0;
  for (const double m : s.moved_s) {
    off += std::abs(m - nominal.moved_s.front()) > 0.05 ? 1 : 0;
  }
  std::printf("[perturbed, %s] family %+.2f s: %d of %zu flights off it, %d failed\n",
              perturb_scenario(scenario).name, nominal.moved_s.front(), off, s.moved_s.size(),
              s.failed);
  EXPECT_EQ(s.failed, 0);
}

// --- Why the tracker workarounds are there (docs/fsw/guidance.md, "Tracking") -------------
// Each test flies the two scenarios below with one workaround removed and compares with the
// configuration fsw flies. The numbers quoted in the doc are printed by these tests.

struct Pair {
  DivertRun a;  ///< 50 m east, noise and a 3.6 m/s wind against the divert.
  DivertRun b;  ///< Diagonal, noise-free.
};

Pair fly_pair(const char* name, const DivertConfig& c) {
  const VehicleConfig v = testing::repo_vehicle();
  PlantOptions o;
  o.noise = true;
  o.seed = 7;
  o.wind_mps = Vec3{-3.0, 2.0, 0.0};
  Pair p{fly_divert(o, Vec3{50.0, 0.0, 0.0}, v, c),
         fly_divert(PlantOptions{}, Vec3{-35.0, 35.0, 0.0}, v, c)};
  print(name, p.a);
  print(name, p.b);
  return p;
}

TEST(GuidanceTracking, WithoutTheJerkLimitThePlanCannotBeFollowed) {
  const VehicleConfig v = testing::repo_vehicle();
  const Pair base = fly_pair("fsw", divert_config(v));
  DivertConfig c = divert_config(v);
  c.limits.max_lateral_jerk_mps3 = 1000.0;  // effectively none
  const Pair off = fly_pair("no jerk limit", c);
  for (const auto& [b, o] : {std::pair{base.a, off.a}, std::pair{base.b, off.b}}) {
    // The plan swings the thrust faster than the attitude loop can turn the vehicle: the
    // tracking error more than doubles and the vehicle arrives still moving (on the
    // navigation filter 2.1-2.4 times as fast; 1.5 times is required).
    EXPECT_GT(o.max_tracking_error_m, 2.0 * b.max_tracking_error_m);
    EXPECT_GT(o.arrival_speed_mps, 1.5 * b.arrival_speed_mps);
  }
}

TEST(GuidanceTracking, WithoutTheThrustLeadTheVehicleOvershootsTheGate) {
  const VehicleConfig v = testing::repo_vehicle();
  const Pair base = fly_pair("fsw", divert_config(v));
  DivertConfig c = divert_config(v);
  c.thrust_lead_s = 0.0;
  const Pair off = fly_pair("no thrust lead", c);
  for (const auto& [b, o] : {std::pair{base.a, off.a}, std::pair{base.b, off.b}}) {
    // The braking tilt comes late: the vehicle reaches the gate still moving (on the navigation
    // filter 1.8-2.3 times as fast; 1.5 times is required) and overshoots.
    EXPECT_GT(o.arrival_speed_mps, 1.5 * b.arrival_speed_mps);
    EXPECT_GT(o.hold_error_max_m, 1.5 * b.hold_error_max_m);
  }
}

TEST(GuidanceTracking, ThePlanNeedsTiltMarginBelowTheTracker) {
  const VehicleConfig v = testing::repo_vehicle();
  const Pair base = fly_pair("fsw (plan 10 deg)", divert_config(v));
  DivertConfig c = divert_config(v);
  c.limits.max_tilt_rad = 12.0 * M_PI / 180.0;
  const Pair p12 = fly_pair("plan 12 deg", c);
  c.limits.max_tilt_rad = 16.0 * M_PI / 180.0;  // the tracker's own limit: no margin
  const Pair p16 = fly_pair("plan 16 deg", c);
  for (const auto& [b, o12, o16] :
       {std::tuple{base.a, p12.a, p16.a}, std::tuple{base.b, p12.b, p16.b}}) {
    // With the shipped 0.40 throttle floor the 10-degree plan peaks at about 15.3 degrees; it
    // stays inside the tracker's 16-degree limit.
    EXPECT_LT(b.max_tilt_rad, 16.0 * M_PI / 180.0);
    EXPECT_GT(o12.max_tracking_error_m, 1.2 * b.max_tracking_error_m);
    // Without margin the tracking error grows by 1.8-1.9 times and the vehicle reaches the
    // gate 4.9-5.6 times as fast. Before the planner thread (re-plans taken 0.42 s after their
    // state, now 0.10 s) one re-plan per flight was also infeasible and rejected.
    EXPECT_GT(o16.max_tracking_error_m, 1.5 * b.max_tracking_error_m);
    EXPECT_GT(o16.arrival_speed_mps, 3.0 * b.arrival_speed_mps);
    EXPECT_EQ(b.replans_rejected, 0);
  }
}

}  // namespace
}  // namespace hoverslam::guidance
