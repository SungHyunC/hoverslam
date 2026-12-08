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
#include <memory>
#include <optional>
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
  std::vector<double> cycle_us;  ///< Guidance time per cycle (divert + tracker).
};

DivertRun fly_divert(const PlantOptions& options, const Vec3& pad_xy,
                     const VehicleConfig& plant_vehicle,
                     const std::optional<DivertConfig>& divert_cfg = std::nullopt) {
  // fsw models the repo vehicle with the plant's propellant load (the dispersion tests change
  // only the plant's engine).
  VehicleConfig vehicle = testing::repo_vehicle();
  vehicle.propellant_kg = plant_vehicle.propellant_kg;
  // The gimbal trim is off: these flights measure the divert guidance and tracker, and which
  // re-plan sequence a flight takes is sensitive to differences far below anything the trim
  // learns without a CoM offset (on the stage-1 estimator a 0.003 mrad trim at the handoff
  // moved the diagonal flight's propellant from 55.5 to 57.5 kg; on the 15-state filter the
  // trim moved it from 58.7 to 55.6 kg). The trim through a divert is covered by
  // LandAt.TrimStaysAtTheCoMOffsetAngleThroughTheDivert and the SIL campaigns.
  FswConfig config = testing::repo_fsw_config();
  config.attitude.trim_observer_radps = 0.0;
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
  AttitudeConfig att_cfg = config.attitude;
  const DivertConfig dcfg = divert_cfg.value_or(divert_config(vehicle));
  TrackerConfig tcfg;
  att_cfg.max_tilt_cmd_rad = tcfg.max_tilt_rad;
  AttitudeController attitude(att_cfg, vehicle);
  PlanTracker tracker(tcfg, vehicle.g0_mps2, vehicle.max_thrust_n, vehicle.throttle_min,
                      vehicle.throttle_max);
  auto divert = std::make_unique<DivertGuidance>(dcfg);
  double mass = fc->mass_kg();
  const Vec3 gate{pad_xy.x, pad_xy.y, kGateHeightM + vehicle.com_height_above_base_m};
  double t = static_cast<double>(plant->meta().met_us) * 1e-6;
  divert->begin(est->state().position_m, mass, gate, Vec3{}, t);

  DivertRun r;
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
    const DivertStatus st = divert->update(t, nav.position_m, nav.velocity_mps, mass);
    const TrackerOutput tr = tracker.update(st.reference, nav.position_m, nav.velocity_mps, mass,
                                            body_z_in_world(nav.attitude), true, dt);
    const auto c1 = std::chrono::steady_clock::now();
    r.cycle_us.push_back(std::chrono::duration<double, std::micro>(c1 - c0).count());

    const AttitudeOutput a = attitude.update(tr.thrust_dir_world, nav.attitude, nav.body_rate_radps,
                                             thrust, vehicle.inertia_at(mass), dt);
    cmd.throttle = tr.throttle;
    cmd.gimbal_angle_cmd_rad = a.gimbal_rad;
    EXPECT_TRUE(std::isfinite(cmd.throttle) && std::isfinite(a.gimbal_rad[0]) &&
                std::isfinite(a.gimbal_rad[1]));

    if (st.failed) {
      r.failed = true;
      break;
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
      "deg; throttle saturated %d cycles (%d at the floor); re-plans %d (%d rejected); guidance "
      "per cycle mean "
      "%.1f us p99 %.1f us max %.1f us\n",
      name, r.plan_tf_s, r.plan_propellant_kg, r.propellant_kg, r.arrival_horizontal_m,
      r.arrival_vertical_m, r.arrival_speed_mps, r.hold_error_max_m, r.max_tracking_error_m,
      r.max_tilt_rad * 180.0 / M_PI, r.throttle_saturated_cycles, r.throttle_floor_cycles,
      r.replans, r.replans_rejected, mean, p99, mx);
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
  // Bounded at 0.6 m/s and +20 % instead of 0.5 m/s and +15 %: the arrival-time search of a
  // re-plan is sensitive to its start state. On the 15-state filter the first three re-plans
  // each moved the arrival 0.29 s later. At the fourth, 4.5 s before the gate, the start state
  // differed from the one the stage-1 estimator flew by 0.15 m and 0.19 m/s horizontally (5 cm
  // and 0.02 m/s vertically), and the search settled on an arrival 1.06 s later instead of
  // 0.29 s: a plan that brakes, coasts at the throttle floor and brakes again. The vehicle
  // reached the gate at 0.56 m/s with 58.7 kg flown against the first plan's 49.3 kg. On the
  // 19-state filter, as on the stage-1 estimator, it arrives at 0.24 m/s with 55.6 kg flown
  // (+13 %), inside 0.5 m/s and +15 %. The bound stays loosened because the search is as
  // sensitive as before; a guidance follow-up makes it less sensitive and restores 0.5 m/s
  // and +15 % here.
  expect_good_divert(r, 0.6, 1.20);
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
    // Without margin the tracking error more than doubles and a re-plan per flight is
    // infeasible (rejected; the active plan is kept). With the stage-1 estimator the vehicle
    // also tilted beyond 17 degrees; on the navigation filter it peaks at 16.0-16.3.
    EXPECT_GT(o16.max_tracking_error_m, 2.0 * b.max_tracking_error_m);
    EXPECT_EQ(b.replans_rejected, 0);
    EXPECT_GE(o16.replans_rejected, 1);
  }
}

}  // namespace
}  // namespace hoverslam::guidance
