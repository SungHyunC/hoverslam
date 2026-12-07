// End-to-end flights: the complete flight computer (estimator, modes, guidance, control,
// FDIR) against the test plant, commanded by the hover-demo sequence file. These are the
// stage-1 acceptance numbers quoted in docs/fsw/README.md.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include <gtest/gtest.h>

#include "hoverslam/command_sequence.hpp"
#include "hoverslam/config.hpp"
#include "hoverslam/estimator.hpp"
#include "hoverslam/flight_computer.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "support/plant.hpp"
#include "support/repo_config.hpp"

namespace hoverslam {
namespace {

using msgs::FlightMode;
using testing::Plant;
using testing::PlantOptions;

struct FlightResult {
  double hover_err_max_m = 0.0;  ///< max |truth base height - target| in HOVER
  double hover_err_rms_m = 0.0;
  double hover_lateral_max_m = 0.0;  ///< max horizontal distance from the pad in HOVER
  double hover_time_s = 0.0;
  double max_height_m = 0.0;
  double max_tilt_rad = 0.0;
  double est_height_err_max_m = 0.0;  ///< max |estimated - true| base height while airborne
  double touchdown_vz_mps = 0.0;
  double touchdown_lateral_mps = 0.0;
  double touchdown_offset_m = 0.0;
  double propellant_used_kg = 0.0;
  double landed_time_s = -1.0;
  std::vector<FlightMode> modes;  ///< Distinct modes in visiting order.
  bool landed = false;
};

/// Flies until `max_s`, or until the vehicle has been LANDED and back in IDLE.
FlightResult fly(Plant& plant, FlightComputer& fc, double target_m, double max_s,
                 const std::vector<std::pair<double, msgs::Command>>& uplink = {}) {
  FlightResult r;
  double sq_sum = 0.0;
  int hover_samples = 0;
  std::size_t next_uplink = 0;
  msgs::SensorFrame frame = plant.sense();
  const double start_mass = plant.mass();
  while (plant.time_s() < max_s) {
    while (next_uplink < uplink.size() && uplink[next_uplink].first <= plant.time_s()) {
      fc.enqueue_uplink(uplink[next_uplink].second);
      ++next_uplink;
    }
    const msgs::ActuatorCommand cmd = fc.step(frame, plant.meta());
    const FlightMode mode = fc.mode();
    if (r.modes.empty() || r.modes.back() != mode) {
      r.modes.push_back(mode);
    }
    const double h = plant.base_height();
    if (mode == FlightMode::kHover) {
      const double err = h - target_m;
      r.hover_err_max_m = std::max(r.hover_err_max_m, std::abs(err));
      r.hover_lateral_max_m =
          std::max(r.hover_lateral_max_m, std::hypot(plant.position().x, plant.position().y));
      sq_sum += err * err;
      ++hover_samples;
    }
    if (plant.airborne()) {
      r.est_height_err_max_m = std::max(r.est_height_err_max_m, std::abs(fc.height_m() - h));
      r.max_tilt_rad = std::max(r.max_tilt_rad, tilt_angle(plant.attitude()));
    }
    r.max_height_m = std::max(r.max_height_m, h);
    if (mode == FlightMode::kLanded && !r.landed) {
      r.landed = true;
      r.landed_time_s = plant.time_s();
    }
    if (r.landed && mode == FlightMode::kIdle) {
      break;
    }
    plant.advance(cmd);
    frame = plant.sense();
  }
  r.hover_time_s = hover_samples * 0.01;
  r.hover_err_rms_m = hover_samples > 0 ? std::sqrt(sq_sum / hover_samples) : 0.0;
  r.touchdown_vz_mps = plant.touchdown_speed();
  r.touchdown_lateral_mps = plant.touchdown_lateral();
  r.touchdown_offset_m = std::hypot(plant.position().x, plant.position().y);
  r.propellant_used_kg = start_mass - plant.mass();
  return r;
}

void print(const char* name, const FlightResult& r) {
  std::printf(
      "[%s] hover err max %.3f m rms %.3f m over %.1f s, lateral max %.3f m, apex %.2f m, "
      "max tilt %.2f deg, est height err max %.3f m, touchdown %.3f m/s vertical "
      "%.3f m/s lateral %.3f m off pad, propellant %.1f kg, landed at %.1f s\n",
      name, r.hover_err_max_m, r.hover_err_rms_m, r.hover_time_s, r.hover_lateral_max_m,
      r.max_height_m, r.max_tilt_rad * 180.0 / M_PI, r.est_height_err_max_m, r.touchdown_vz_mps,
      r.touchdown_lateral_mps, r.touchdown_offset_m, r.propellant_used_kg, r.landed_time_s);
}

class ClosedLoop : public ::testing::Test {
 protected:
  VehicleConfig vehicle = testing::repo_vehicle();
  FswConfig config = testing::repo_fsw_config();
  std::vector<SequenceEntry> sequence = testing::hover_demo_sequence();
};

TEST_F(ClosedLoop, HoverDemoNoiseFree) {
  Plant plant(vehicle, PlantOptions{});
  CascadedEstimator est(vehicle, config.estimator);
  FlightComputer fc(vehicle, config, est, sequence);
  const FlightResult r = fly(plant, fc, 20.0, 90.0);
  print("noise-free", r);
  const std::vector<FlightMode> expected{
      FlightMode::kIdle,    FlightMode::kArmed,  FlightMode::kAscent, FlightMode::kHover,
      FlightMode::kDescent, FlightMode::kLanded, FlightMode::kIdle};
  EXPECT_EQ(r.modes, expected);
  EXPECT_NEAR(r.hover_time_s, 10.0, 0.05);
  EXPECT_LT(r.hover_err_max_m, 0.35);
  EXPECT_LT(r.hover_err_rms_m, 0.1);
  EXPECT_LT(r.max_height_m, 20.5);
  EXPECT_LT(r.touchdown_vz_mps, 0.8);
  EXPECT_LT(r.touchdown_lateral_mps, 0.1);
  EXPECT_LT(r.touchdown_offset_m, 0.2);
  EXPECT_LT(r.max_tilt_rad, 0.02);
}

TEST_F(ClosedLoop, HoverDemoWithSensorNoise) {
  PlantOptions options;
  options.noise = true;
  options.seed = 42;
  Plant plant(vehicle, options);
  CascadedEstimator est(vehicle, config.estimator);
  FlightComputer fc(vehicle, config, est, sequence);
  const FlightResult r = fly(plant, fc, 20.0, 90.0);
  print("noisy", r);
  ASSERT_TRUE(r.landed);
  EXPECT_EQ(fc.mode(), FlightMode::kIdle);
  EXPECT_NEAR(r.hover_time_s, 10.0, 0.05);
  EXPECT_LT(r.hover_err_max_m, 0.35);
  EXPECT_LT(r.hover_err_rms_m, 0.15);
  EXPECT_LT(r.hover_lateral_max_m, 1.0);
  EXPECT_LT(r.est_height_err_max_m, 0.3);
  EXPECT_LT(r.touchdown_vz_mps, 1.0);
  EXPECT_LT(r.touchdown_vz_mps, vehicle.max_touchdown_speed_mps);
  EXPECT_LT(r.touchdown_lateral_mps, vehicle.max_touchdown_lateral_mps);
  EXPECT_LT(r.touchdown_offset_m, 1.0);
  EXPECT_LT(plant.touchdown_tilt(), vehicle.max_touchdown_tilt_rad);
  EXPECT_EQ(fc.faults().active_mask(), 0U);
}

TEST_F(ClosedLoop, HoverDemoInWindHoldsPosition) {
  PlantOptions options;
  options.noise = true;
  options.seed = 7;
  options.wind_mps = Vec3{3.0, -2.0, 0.0};
  Plant plant(vehicle, options);
  CascadedEstimator est(vehicle, config.estimator);
  FlightComputer fc(vehicle, config, est, sequence);
  const FlightResult r = fly(plant, fc, 20.0, 90.0);
  print("wind 3.6 m/s", r);
  ASSERT_TRUE(r.landed);
  EXPECT_LT(r.hover_err_max_m, 0.4);
  EXPECT_LT(r.hover_lateral_max_m, 1.5);
  EXPECT_LT(r.touchdown_vz_mps, 1.0);
  EXPECT_LT(r.touchdown_lateral_mps, vehicle.max_touchdown_lateral_mps);
}

TEST_F(ClosedLoop, OperatorAbortDuringAscentLandsSafely) {
  PlantOptions options;
  options.noise = true;
  Plant plant(vehicle, options);
  CascadedEstimator est(vehicle, config.estimator);
  FlightComputer fc(vehicle, config, est, sequence);
  msgs::Command abort{};
  abort.cmd_seq = 1;
  abort.opcode = msgs::CommandOpcode::kAbort;
  const FlightResult r = fly(plant, fc, 20.0, 90.0, {{8.0, abort}});
  print("abort in ascent", r);
  ASSERT_TRUE(r.landed);
  EXPECT_NE(std::find(r.modes.begin(), r.modes.end(), FlightMode::kAbort), r.modes.end());
  EXPECT_EQ(std::find(r.modes.begin(), r.modes.end(), FlightMode::kHover), r.modes.end());
  EXPECT_LT(r.max_height_m, 20.0);
  EXPECT_LT(r.touchdown_vz_mps, 1.0);
}

TEST_F(ClosedLoop, GnssLossInHoverTriggersAbortAndLanding) {
  Plant plant(vehicle, PlantOptions{});
  CascadedEstimator est(vehicle, config.estimator);
  FlightComputer fc(vehicle, config, est, sequence);
  FlightResult r;
  msgs::SensorFrame frame = plant.sense();
  bool aborted = false;
  while (plant.time_s() < 90.0 && fc.mode() != FlightMode::kLanded) {
    if (fc.mode() == FlightMode::kHover) {
      plant.set_gnss_enabled(false);
    }
    const msgs::ActuatorCommand cmd = fc.step(frame, plant.meta());
    aborted = aborted || fc.mode() == FlightMode::kAbort;
    plant.advance(cmd);
    frame = plant.sense();
  }
  EXPECT_TRUE(aborted);
  EXPECT_EQ(fc.mode(), FlightMode::kLanded);
  EXPECT_TRUE(fc.faults().active(msgs::FaultCode::kGnssLost));
  // Altimeter-aided vertical channel still lands softly.
  EXPECT_LT(plant.touchdown_speed(), 1.0);
}

TEST_F(ClosedLoop, LongHoverRunsLowOnPropellantAndDescendsEarly) {
  std::vector<SequenceEntry> long_hover = sequence;
  for (SequenceEntry& entry : long_hover) {
    if (entry.command.opcode == msgs::CommandOpcode::kLaunch) {
      entry.command.hover_duration_s = 60.0;
    }
  }
  VehicleConfig light = vehicle;
  light.propellant_kg = 250.0;  // Not enough for a 60 s hover plus the descent.
  Plant plant(light, PlantOptions{});
  CascadedEstimator est(light, config.estimator);
  FlightComputer fc(light, config, est, long_hover);
  const FlightResult r = fly(plant, fc, 20.0, 120.0);
  print("propellant", r);
  ASSERT_TRUE(r.landed);
  EXPECT_LT(r.hover_time_s, 59.0);
  EXPECT_TRUE(fc.faults().active(msgs::FaultCode::kPropellantLow));
  EXPECT_GT(plant.mass() - light.dry_mass_kg, light.propellant_reserve_kg * 0.5);
  EXPECT_LT(r.touchdown_vz_mps, 1.0);
}

}  // namespace
}  // namespace hoverslam
