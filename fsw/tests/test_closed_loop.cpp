// End-to-end flights: the complete flight computer (navigation filter and backup estimator,
// modes, guidance, control, FDIR) against the test plant, commanded by the hover-demo
// sequence file. These are the acceptance numbers quoted in docs/fsw/README.md.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <iterator>
#include <limits>
#include <numbers>
#include <optional>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "hoverslam/command_sequence.hpp"
#include "hoverslam/config.hpp"
#include "hoverslam/estimator.hpp"
#include "hoverslam/flight_computer.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/nav/management.hpp"
#include "hoverslam/nav/nav_filter.hpp"
#include "hoverslam/sensor_units.hpp"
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
  double first_contact_s = -1.0;  ///< The plant's first ground contact after liftoff.
  double landed_truth_height_m = 0.0;  ///< True base height in the cycle LANDED began.
  double landed_est_height_m = 0.0;    ///< fsw's estimate of it.
  std::vector<FlightMode> modes;             ///< Distinct modes in visiting order.
  std::vector<msgs::TelemetryEvent> events;  ///< Every event the flight computer emitted.
  std::vector<double> event_met_s;           ///< MET of the cycle that emitted each event.
  bool landed = false;
  bool aborted = false;
  Vec3 abort_position;           ///< True CoM position in the cycle ABORT began.
  double abort_lateral_m = 0.0;  ///< Horizontal distance from there to where the vehicle ended.
  /// The stalled-descent touchdown rule (GroundStallDetector) evaluated on every cycle the
  /// plant is airborne in a descending mode, with the loaded configuration: the largest
  /// estimated height above the descent's reference while the height and speed conditions hold
  /// (base below stall_height_m, |vz| below speed_mps), the longest run of the geometric
  /// conditions whose integrated thrust deficit has reached the rule's margin, which must stay
  /// below stall_time_s (the rule must never confirm in the air), and the longest run with the
  /// geometric conditions only (without the thrust deficit).
  double air_stall_gap_max_m = -std::numeric_limits<double>::infinity();  ///< -inf: never evaluated
  double air_stall_max_s = 0.0;
  double air_stall_geometric_max_s = 0.0;
};

/// Called before every cycle, e.g. to inject sensor failures into the plant.
using CycleHook = std::function<void(Plant&, const FlightComputer&)>;
/// Edits the sensor frame fsw is about to see (after `CycleHook`), e.g. a bad GNSS fix.
using FrameHook = std::function<void(msgs::SensorFrame&, const Plant&, const FlightComputer&)>;

/// Flies until `max_s`, or until the vehicle has been LANDED and back in IDLE.
FlightResult fly(Plant& plant, FlightComputer& fc, double target_m, double max_s,
                 const std::vector<std::pair<double, msgs::Command>>& uplink = {},
                 const CycleHook& hook = {}, const FrameHook& frame_hook = {}) {
  FlightResult r;
  double sq_sum = 0.0;
  int hover_samples = 0;
  std::size_t next_uplink = 0;
  msgs::SensorFrame frame = plant.sense();
  const double start_mass = plant.mass();
  const TouchdownConfig& stall = fc.config().touchdown;  // the rule fsw flies
  const double g0 = VehicleConfig{}.g0_mps2;
  double stall_run_s = 0.0;
  double geometric_run_s = 0.0;
  double deficit_mps = 0.0;
  while (plant.time_s() < max_s) {
    while (next_uplink < uplink.size() && uplink[next_uplink].first <= plant.time_s()) {
      fc.enqueue_uplink(uplink[next_uplink].second);
      ++next_uplink;
    }
    const msgs::ActuatorCommand cmd = fc.step(frame, plant.meta());
    const FlightMode mode = fc.mode();
    while (const std::optional<msgs::TelemetryEvent> e = fc.events().pop()) {
      r.events.push_back(*e);
      r.event_met_s.push_back(plant.time_s());
    }
    if (r.modes.empty() || r.modes.back() != mode) {
      r.modes.push_back(mode);
    }
    if (mode == FlightMode::kAbort && !r.aborted) {
      r.aborted = true;
      r.abort_position = plant.position();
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
    const bool descending = mode == FlightMode::kDescent || mode == FlightMode::kAbort ||
                            mode == FlightMode::kTerminalDescent;
    if (plant.airborne() && descending && fc.height_m() < stall.stall_height_m &&
        std::abs(fc.nav().velocity_mps.z) < stall.speed_mps) {
      const double ref = mode == FlightMode::kTerminalDescent
                             ? fc.land_at().terminal_height_ref_m(fc.guidance_output().height_ref_m)
                             : fc.guidance_output().height_ref_m;
      const double gap = fc.height_m() - ref;
      r.air_stall_gap_max_m = std::max(r.air_stall_gap_max_m, gap);
      const bool geometric = gap > stall.stall_ref_below_m;
      geometric_run_s = geometric ? geometric_run_s + 0.01 : 0.0;
      // The thrust deficit integrated over the geometric window, as the rule does: the run
      // counts once it reaches stall_thrust_margin g0 stall_time_s.
      deficit_mps = geometric ? deficit_mps + ((g0 - (fc.thrust_est_n() / fc.mass_kg())) * 0.01)
                              : 0.0;
      stall_run_s = geometric && deficit_mps >= stall.stall_thrust_margin * g0 * stall.stall_time_s
                        ? geometric_run_s
                        : 0.0;
    } else {
      stall_run_s = 0.0;
      geometric_run_s = 0.0;
      deficit_mps = 0.0;
    }
    r.air_stall_max_s = std::max(r.air_stall_max_s, stall_run_s);
    r.air_stall_geometric_max_s = std::max(r.air_stall_geometric_max_s, geometric_run_s);
    r.max_height_m = std::max(r.max_height_m, h);
    if (mode == FlightMode::kLanded && !r.landed) {
      r.landed = true;
      r.landed_time_s = plant.time_s();
      r.landed_truth_height_m = h;
      r.landed_est_height_m = fc.height_m();
      EXPECT_TRUE(plant.touched_down()) << "touchdown confirmed in the air";
    }
    if (r.landed && mode == FlightMode::kIdle) {
      break;
    }
    plant.advance(cmd);
    if (r.first_contact_s < 0.0 && plant.touched_down()) {
      r.first_contact_s = plant.time_s();
    }
    if (hook) {
      hook(plant, fc);
    }
    frame = plant.sense();
    if (frame_hook) {
      frame_hook(frame, plant, fc);
    }
  }
  r.hover_time_s = hover_samples * 0.01;
  r.hover_err_rms_m = hover_samples > 0 ? std::sqrt(sq_sum / hover_samples) : 0.0;
  r.touchdown_vz_mps = plant.touchdown_speed();
  r.touchdown_lateral_mps = plant.touchdown_lateral();
  r.touchdown_offset_m = std::hypot(plant.position().x, plant.position().y);
  if (r.aborted) {
    r.abort_lateral_m = std::hypot(plant.position().x - r.abort_position.x,
                                   plant.position().y - r.abort_position.y);
  }
  r.propellant_used_kg = start_mass - plant.mass();
  // Every closed-loop flight: the stalled-descent rule never holds long enough in the air.
  EXPECT_LT(r.air_stall_max_s, stall.stall_time_s - 0.005)
      << "the stalled-descent touchdown rule would confirm in the air";
  return r;
}

void print(const char* name, const FlightResult& r) {
  std::printf(
      "[%s] hover err max %.3f m rms %.3f m over %.1f s, lateral max %.3f m, apex %.2f m, "
      "max tilt %.2f deg, est height err max %.3f m, touchdown %.3f m/s vertical "
      "%.3f m/s lateral %.3f m off pad, propellant %.1f kg, landed at %.1f s; in the air the "
      "stall rule's gap reached %.2f m, held %.2f s\n",
      name, r.hover_err_max_m, r.hover_err_rms_m, r.hover_time_s, r.hover_lateral_max_m,
      r.max_height_m, r.max_tilt_rad * 180.0 / M_PI, r.est_height_err_max_m, r.touchdown_vz_mps,
      r.touchdown_lateral_mps, r.touchdown_offset_m, r.propellant_used_kg, r.landed_time_s,
      r.air_stall_gap_max_m, r.air_stall_max_s);
}

/// Touchdown at the guidance touchdown speed (0.5 m/s; measured 0.50 to 0.54).
void expect_soft_touchdown(const FlightResult& r) {
  EXPECT_GT(r.touchdown_vz_mps, 0.4);
  EXPECT_LT(r.touchdown_vz_mps, 0.65);
}

/// The backup estimator rejected no measurement (its gates are loose enough for nominal
/// flight, docs/fsw/README.md).
void expect_no_backup_rejections(const FlightComputer& fc) {
  const GateStats& g = fc.estimator().backup_gates();
  EXPECT_EQ(g.gnss_rejected, 0U) << "max d2 " << g.gnss_max_d2;
  EXPECT_EQ(g.altimeter_rejected, 0U) << "max d2 " << g.altimeter_max_d2;
}

/// filter_gnss_time() holds the filter steps that fused a GNSS fix: one per 10 Hz fix once the
/// filter has aligned (docs/nav.md section 4.4), so about one step in ten.
void expect_gnss_steps_timed(const FlightComputer& fc) {
  const NavEstimator& estimator = fc.estimator();
  const std::uint64_t all = estimator.filter_time().count();
  const std::uint64_t gnss = estimator.filter_gnss_time().count();
  EXPECT_GT(gnss, all / 20) << gnss << " of " << all;
  EXPECT_LT(gnss, all / 5) << gnss << " of " << all;
}

class ClosedLoop : public ::testing::Test {
 protected:
  VehicleConfig vehicle = testing::repo_vehicle();
  FswConfig config = testing::repo_fsw_config();
  std::vector<SequenceEntry> sequence = testing::hover_demo_sequence();
};

TEST_F(ClosedLoop, HoverDemoNoiseFree) {
  Plant plant(vehicle, PlantOptions{});
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  const FlightResult r = fly(plant, fc, 20.0, 90.0);
  print("noise-free", r);
  const std::vector<FlightMode> expected{
      FlightMode::kIdle,    FlightMode::kArmed,  FlightMode::kAscent, FlightMode::kHover,
      FlightMode::kDescent, FlightMode::kLanded, FlightMode::kIdle};
  EXPECT_EQ(r.modes, expected);
  EXPECT_NEAR(r.hover_time_s, 10.0, 0.05);
  // Bounds are about 2x the measured values (docs/fsw/README.md), so a real regression fails.
  EXPECT_LT(r.hover_err_max_m, 0.1);   // measured 0.047
  EXPECT_LT(r.hover_err_rms_m, 0.04);  // 0.019
  EXPECT_LT(r.max_height_m, 20.05);    // 20.01: the shaper must not overshoot
  expect_soft_touchdown(r);
  EXPECT_LT(r.touchdown_lateral_mps, 0.02);  // 0.000
  EXPECT_LT(r.touchdown_offset_m, 0.05);     // 0.000
  EXPECT_LT(r.max_tilt_rad, 0.005);          // 0.000
  EXPECT_GT(r.propellant_used_kg, 140.0);    // 154.9
  EXPECT_LT(r.propellant_used_kg, 170.0);
}

TEST_F(ClosedLoop, HoverDemoWithSensorNoise) {
  PlantOptions options;
  options.noise = true;
  options.seed = 42;
  Plant plant(vehicle, options);
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  const FlightResult r = fly(plant, fc, 20.0, 90.0);
  print("noisy", r);
  ASSERT_TRUE(r.landed);
  EXPECT_EQ(fc.mode(), FlightMode::kIdle);
  EXPECT_NEAR(r.hover_time_s, 10.0, 0.05);
  EXPECT_LT(r.hover_err_max_m, 0.1);      // measured 0.051
  EXPECT_LT(r.hover_err_rms_m, 0.04);     // 0.021
  EXPECT_LT(r.hover_lateral_max_m, 0.5);  // 0.116
  // The stage-1 estimator's bound again; it was < 0.05 while the 15-state filter flew this
  // test. It checks this seed, not the filter's spread: over seeds 1 to 10 the largest error
  // is 0.008 to 0.034 m, above 0.03 on seeds 3 and 6 (docs/fsw/README.md, below the Hover
  // demo table).
  EXPECT_LT(r.est_height_err_max_m, 0.03);  // 0.021 (the 15-state filter: 0.023; stage 1: 0.011)
  EXPECT_LT(r.max_tilt_rad, 0.01);          // 0.0033
  expect_soft_touchdown(r);
  EXPECT_LT(r.touchdown_lateral_mps, 0.1);  // 0.007
  EXPECT_LT(r.touchdown_offset_m, 0.4);     // 0.057
  EXPECT_LT(plant.touchdown_tilt(), 0.01);
  EXPECT_EQ(fc.faults().active_mask(), 0U);
  expect_no_backup_rejections(fc);
  expect_gnss_steps_timed(fc);
}

TEST_F(ClosedLoop, HoverDemoInWindHoldsPosition) {
  PlantOptions options;
  options.noise = true;
  options.seed = 7;
  options.wind_mps = Vec3{3.0, -2.0, 0.0};
  Plant plant(vehicle, options);
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  const FlightResult r = fly(plant, fc, 20.0, 90.0);
  print("wind 3.6 m/s", r);
  ASSERT_TRUE(r.landed);
  EXPECT_LT(r.hover_err_max_m, 0.1);  // measured 0.052
  // The stage-1 estimator's bound again; it was < 0.4 while the 15-state filter flew this test.
  // Over seeds 1 to 10 the 19-state filter drifts 0.06 to 0.19 m.
  EXPECT_LT(r.hover_lateral_max_m, 0.3);  // 0.079 (the 15-state filter: 0.200; stage 1: 0.145)
  expect_soft_touchdown(r);
  EXPECT_LT(r.touchdown_lateral_mps, 0.1);  // 0.020
  EXPECT_LT(r.touchdown_offset_m, 0.3);     // 0.131
  expect_no_backup_rejections(fc);
}

TEST_F(ClosedLoop, OperatorAbortDuringAscentLandsSafely) {
  PlantOptions options;
  options.noise = true;
  Plant plant(vehicle, options);
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  msgs::Command abort{};
  abort.cmd_seq = 1;
  abort.opcode = msgs::CommandOpcode::kAbort;
  const FlightResult r = fly(plant, fc, 20.0, 90.0, {{8.0, abort}});
  print("abort in ascent", r);
  ASSERT_TRUE(r.landed);
  EXPECT_NE(std::find(r.modes.begin(), r.modes.end(), FlightMode::kAbort), r.modes.end());
  EXPECT_EQ(std::find(r.modes.begin(), r.modes.end(), FlightMode::kHover), r.modes.end());
  EXPECT_LT(r.max_height_m, 13.5);  // 12.98: aborted at T+8 s on the way up
  expect_soft_touchdown(r);
  EXPECT_LT(r.touchdown_lateral_mps, 0.1);
}

TEST_F(ClosedLoop, GnssLossInHoverTriggersAbortAndLanding) {
  Plant plant(vehicle, PlantOptions{});
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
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
  EXPECT_GT(plant.touchdown_speed(), 0.4);
  EXPECT_LT(plant.touchdown_speed(), 0.65);
  EXPECT_LT(plant.touchdown_lateral(), 0.1);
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
  FlightComputer fc(light, config, testing::repo_nav_params(light), long_hover,
                    testing::repo_site());
  const FlightResult r = fly(plant, fc, 20.0, 120.0);
  print("propellant", r);
  ASSERT_TRUE(r.landed);
  EXPECT_LT(r.hover_time_s, 59.0);
  EXPECT_TRUE(fc.faults().active(msgs::FaultCode::kPropellantLow));
  // Lands with the reserve intact (measured: 49 kg left of the 40 kg reserve).
  EXPECT_GE(plant.mass() - light.dry_mass_kg, light.propellant_reserve_kg - 1.0);
  EXPECT_LT(plant.mass() - light.dry_mass_kg, light.propellant_reserve_kg + 20.0);
  expect_soft_touchdown(r);
}

int count_info(const FlightResult& r, msgs::InfoCode code) {
  return static_cast<int>(std::count_if(r.events.begin(), r.events.end(), [&](const auto& e) {
    return e.kind == msgs::EventKind::kInfo && e.code == code;
  }));
}

int count_fault(const FlightResult& r, msgs::EventKind kind, msgs::FaultCode fault) {
  return static_cast<int>(std::count_if(r.events.begin(), r.events.end(), [&](const auto& e) {
    return e.kind == kind && e.fault == fault;
  }));
}

/// MET of the first event that `match` accepts, or -1.
double first_event_met(const FlightResult& r,
                       const std::function<bool(const msgs::TelemetryEvent&)>& match) {
  for (std::size_t i = 0; i < r.events.size(); ++i) {
    if (match(r.events[i])) {
      return r.event_met_s[i];
    }
  }
  return -1.0;
}

std::uint32_t nav_resets(const FlightComputer& fc) {
  return element(fc.estimator().record().counts,
                 static_cast<std::size_t>(nav::Counter::kNavResets));
}

bool visited(const FlightResult& r, FlightMode mode) {
  return std::find(r.modes.begin(), r.modes.end(), mode) != r.modes.end();
}

/// Drops the IMU for good `after_s` seconds into HOVER.
CycleHook lose_imu_in_hover(double after_s) {
  return [after_s](Plant& plant, const FlightComputer& fc) {
    if (fc.mode() == FlightMode::kHover &&
        plant.time_s() - fc.modes().mode_entry_met_s() >= after_s) {
      plant.set_imu_valid(false);
    }
  };
}

// A lateral CoM offset puts a constant torque on the vehicle. Without the gimbal trim the
// attitude loop holds it with a steady attitude error, the thrust leans by about 2.3 times
// the trim angle and the position hold settles off the pad; with the trim the hold and the
// touchdown are as without the torque (docs/fsw/README.md, "Gimbal trim").
TEST_F(ClosedLoop, OffsetTorqueIsTrimmedOut) {
  // 23 mm and 10 mm of lateral CoM offset at hover thrust (about 11 kN), the worst SIL seed.
  const Vec3 torque{253.0, -110.0, 0.0};
  const auto run = [&](double observer_radps, const char* name) {
    FswConfig c = config;
    c.attitude.trim_observer_radps = observer_radps;
    PlantOptions options;
    options.noise = true;
    options.seed = 7;
    options.disturbance_torque_nm = torque;
    Plant plant(vehicle, options);
    FlightComputer fc(vehicle, c, testing::repo_nav_params(vehicle), sequence,
                      testing::repo_site());
    const FlightResult r = fly(plant, fc, 20.0, 90.0);
    print(name, r);
    EXPECT_TRUE(r.landed) << name;
    return r;
  };
  const FlightResult off = run(0.0, "offset torque, no trim");
  const FlightResult on = run(config.attitude.trim_observer_radps, "offset torque, trim");
  // Without the trim: 1.00 m off the pad on the 19-state filter (0.97 m on the 15-state filter,
  // 1.06 m when the stage-1 estimator flew this test); with it 0.11 m (0.12 m on the others).
  // The bound stays at > 0.8 m instead of the stage-1 estimator's > 1.0 m: the 19-state
  // filter's 0.9996 m sits on that bound, 0.4 mm short of it.
  EXPECT_GT(off.touchdown_offset_m, 0.8);
  EXPECT_LT(on.touchdown_offset_m, 0.3);
  EXPECT_LT(on.hover_lateral_max_m, 0.5 * off.hover_lateral_max_m);
  // The body leans by the trim angle (0.6 deg here) so that the thrust is vertical, plus the
  // lift-off transient before the observer has converged.
  EXPECT_LT(on.max_tilt_rad, 2.0 * M_PI / 180.0);
}

// Review S4: the gimbal trim's gating at the flight-computer level, with a lateral CoM offset
// (its torque scales with the thrust, also on the pad during the spool-up).
// - IDLE, ARMED and LANDED: no trim; ASCENT starts from none.
// - The observer learns only while guidance's off-pad test holds and the engine is on: on
//   the pad (spool-up) and below 0.2 m on the way down the trim does not move.
// - Airborne it learns the offset's gimbal angle.
// - A short IMU dropout commands the held trim and leaves it unchanged.
// - After IMU_INVALID the trim is held to the ground.
TEST_F(ClosedLoop, TrimLearnsOnlyAirborneAndThrusting) {
  PlantOptions options;
  options.noise = true;
  options.seed = 3;
  const double rz = vehicle.gimbal_point_body_m.z;
  const double step = vehicle.gimbal_rate_limit_radps * 0.01;

  for (const bool imu_loss : {false, true}) {
    SCOPED_TRACE(imu_loss ? "IMU lost in HOVER" : "short IMU dropout in HOVER");
    // A permanent IMU loss with 7-10 mm of offset or more does not land (docs/fsw/README.md,
    // "IMU loss"), so that flight carries 5 mm.
    options.com_offset_m = imu_loss ? Vec3{0.004, -0.003, 0.0} : Vec3{0.01, -0.006, 0.0};
    // Thrust lever (0, 0, rz) - c: the trim about body x is c_y / rz, about y -c_x / rz.
    const std::array<double, 2> needed{options.com_offset_m.y / rz, -options.com_offset_m.x / rz};
    Plant plant(vehicle, options);
    FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                      testing::repo_site());
    msgs::SensorFrame frame = plant.sense();
    FlightMode last_mode = FlightMode::kIdle;
    std::array<double, 2> last_trim{};
    std::array<double, 2> hover_trim{};
    int held_on_pad = 0;
    int held_low = 0;
    int dropout_cycles = 0;
    int degraded_cycles = 0;
    bool landed = false;
    bool lost = false;
    while (plant.time_s() < 120.0) {
      const double hover_s =
          fc.mode() == FlightMode::kHover ? plant.time_s() - fc.modes().mode_entry_met_s() : -1.0;
      lost = lost || (imu_loss && hover_s >= 6.0);
      plant.set_imu_valid(imu_loss ? !lost : !(hover_s >= 6.0 && hover_s < 6.05));
      const msgs::ActuatorCommand cmd = fc.step(frame, plant.meta());
      while (fc.events().pop().has_value()) {
      }
      const FlightMode mode = fc.mode();
      const std::array<double, 2> trim = fc.attitude().trim_rad();
      const GuidanceOutput& g = fc.guidance_output();
      if (mode == FlightMode::kIdle || mode == FlightMode::kArmed || mode == FlightMode::kLanded ||
          (mode == FlightMode::kAscent && last_mode != mode)) {
        EXPECT_EQ(trim, (std::array<double, 2>{0.0, 0.0})) << msgs::to_string(mode);
      } else if (!g.integrate || !g.engine_on) {
        EXPECT_EQ(trim, last_trim) << msgs::to_string(mode) << " at " << plant.time_s();
        if (g.engine_on && mode == FlightMode::kAscent) {
          ++held_on_pad;
        } else if (g.engine_on) {
          ++held_low;
        }
      }
      if (mode == FlightMode::kHover && hover_s >= 5.9 && hover_s < 6.0) {
        hover_trim = trim;
      }
      if (fc.nav().imu_outage_cycles > 0 && !fc.faults().active(msgs::FaultCode::kImuInvalid) &&
          mode == FlightMode::kHover) {
        // Short dropout: the held trim, slewed within the rate limit, and no learning.
        ++dropout_cycles;
        EXPECT_EQ(trim, last_trim);
        for (std::size_t i = 0; i < 2; ++i) {
          EXPECT_LE(std::abs(element(cmd.gimbal_angle_cmd_rad, i) - element(trim, i)),
                    dropout_cycles == 1 ? step : 1e-12);
        }
      }
      if (fc.faults().active(msgs::FaultCode::kImuInvalid) && mode != FlightMode::kLanded &&
          mode != FlightMode::kIdle) {
        if (degraded_cycles > 0) {
          EXPECT_EQ(trim, last_trim) << "IMU_INVALID at " << plant.time_s();
        }
        ++degraded_cycles;
      }
      landed = landed || mode == FlightMode::kLanded;
      last_mode = mode;
      last_trim = trim;
      if (landed && mode == FlightMode::kIdle) {
        break;
      }
      plant.advance(cmd);
      frame = plant.sense();
    }
    std::printf(
        "[trim gating%s] hover trim (%.2f, %.2f) mrad, needed (%.2f, %.2f); held %d "
        "cycles on the pad, %d below 0.2 m; %d dropout cycles, %d IMU_INVALID cycles\n",
        imu_loss ? ", IMU loss" : "", hover_trim[0] * 1e3, hover_trim[1] * 1e3, needed[0] * 1e3,
        needed[1] * 1e3, held_on_pad, held_low, dropout_cycles, degraded_cycles);
    EXPECT_TRUE(landed);
    EXPECT_GT(held_on_pad, 50);  // the 0.8 s spool-up, at least
    for (std::size_t i = 0; i < 2; ++i) {
      EXPECT_NEAR(element(hover_trim, i), element(needed, i), 0.6e-3);
    }
    if (imu_loss) {
      EXPECT_GT(degraded_cycles, 500);
    } else {
      EXPECT_EQ(dropout_cycles, 5);
      EXPECT_GT(held_low, 0);  // the last 0.2 m before the touchdown
    }
  }
}

// Review finding: with the IMU gone the attitude loop used to steer on a frozen attitude and
// rate and tumbled the vehicle (153 deg, 17 m/s impact, reported LANDED). Now the estimator
// dead-reckons on the actuator model (measured gimbal angle and chamber pressure) with GNSS
// tilt correction, and the vehicle comes down upright and inside every touchdown limit, also
// when the real vehicle differs from the model fsw carries.
struct ImuLossCase {
  const char* name;
  std::uint64_t seed;
  double inertia_scale;  ///< Plant inertia / the inertia fsw assumes.
  double gimbal_lag_scale;
  Vec3 wind_mps;
  Vec3 disturbance_torque_nm;
};

TEST_F(ClosedLoop, ImuLossInHoverLandsUprightInLimits) {
  const std::vector<ImuLossCase> cases{
      {"nominal seed 3", 3, 1.0, 1.0, Vec3{}, Vec3{}},
      {"nominal seed 11", 11, 1.0, 1.0, Vec3{}, Vec3{}},
      {"nominal seed 42", 42, 1.0, 1.0, Vec3{}, Vec3{}},
      {"inertia +25%", 3, 1.25, 1.0, Vec3{}, Vec3{}},
      {"inertia -20%, gimbal 3x slower", 11, 0.8, 3.0, Vec3{}, Vec3{}},
      {"wind 3.6 m/s", 7, 1.0, 1.0, Vec3{3.0, -2.0, 0.0}, Vec3{}},
      {"unmodelled 60 N m torque (5 mm CoM offset)", 5, 1.0, 1.0, Vec3{}, Vec3{60.0, -30.0, 0.0}},
  };
  for (const ImuLossCase& c : cases) {
    SCOPED_TRACE(c.name);
    VehicleConfig truth = vehicle;  // fsw keeps the nominal vehicle
    truth.inertia_dry_kg_m2 = truth.inertia_dry_kg_m2 * c.inertia_scale;
    truth.inertia_full_kg_m2 = truth.inertia_full_kg_m2 * c.inertia_scale;
    truth.gimbal_time_constant_s *= c.gimbal_lag_scale;
    PlantOptions options;
    options.noise = true;
    options.seed = c.seed;
    options.wind_mps = c.wind_mps;
    options.disturbance_torque_nm = c.disturbance_torque_nm;
    Plant plant(truth, options);
    FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                      testing::repo_site());
    const FlightResult r = fly(plant, fc, 20.0, 90.0, {}, lose_imu_in_hover(2.0));
    print(c.name, r);
    ASSERT_TRUE(plant.touched_down());
    EXPECT_TRUE(visited(r, FlightMode::kAbort));
    EXPECT_TRUE(r.landed);
    EXPECT_EQ(count_info(r, msgs::InfoCode::kImuDegraded), 1);
    EXPECT_EQ(count_info(r, msgs::InfoCode::kHardImpact), 0);
    EXPECT_TRUE(fc.faults().active(msgs::FaultCode::kImuInvalid));
    EXPECT_LT(r.touchdown_vz_mps, vehicle.max_touchdown_speed_mps);
    EXPECT_LT(r.touchdown_lateral_mps, vehicle.max_touchdown_lateral_mps);
    EXPECT_LT(plant.touchdown_tilt(), vehicle.max_touchdown_tilt_rad);
    EXPECT_LT(r.max_tilt_rad, vehicle.max_touchdown_tilt_rad);
    // The filter's IMU hold makes it INVALID in the cycle IMU_INVALID is raised (docs/nav.md
    // section 7.4): both faults are reported, and they make one abort and one descent.
    const double imu_met = first_event_met(r, [](const msgs::TelemetryEvent& e) {
      return e.kind == msgs::EventKind::kFaultRaised && e.fault == msgs::FaultCode::kImuInvalid;
    });
    const double nav_met = first_event_met(r, [](const msgs::TelemetryEvent& e) {
      return e.kind == msgs::EventKind::kFaultRaised && e.fault == msgs::FaultCode::kNavInvalid;
    });
    EXPECT_GT(imu_met, 0.0);
    EXPECT_DOUBLE_EQ(nav_met, imu_met);
    EXPECT_EQ(std::count(r.modes.begin(), r.modes.end(), FlightMode::kAbort), 1);
    EXPECT_TRUE(fc.estimator().on_backup());
    expect_no_backup_rejections(fc);
  }
}

// The backup's IMU-free model starts its angular-acceleration bias from the learned trim
// (CascadedEstimator::set_gimbal_bias). Without that, a 10 mm CoM offset (the dispersion's 1
// sigma) made every IMU loss in HOVER or DESCENT a hard landing 15-21 m off the pad.
TEST_F(ClosedLoop, ImuLossWithA10mmCoMOffsetLandsOnThePad) {
  for (const auto& [phase, mode, after_s] :
       {std::tuple{"H+2", FlightMode::kHover, 2.0}, std::tuple{"D+3", FlightMode::kDescent, 3.0}}) {
    for (const std::uint64_t seed : {1U, 2U, 3U}) {
      SCOPED_TRACE(phase);
      SCOPED_TRACE(seed);
      PlantOptions options;
      options.noise = true;
      options.seed = seed;
      options.com_offset_m = Vec3{0.010, 0.0, 0.0};
      Plant plant(vehicle, options);
      FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                        testing::repo_site());
      const FlightMode loss_mode = mode;
      const double loss_after_s = after_s;
      const CycleHook lose = [loss_mode, loss_after_s](Plant& p, const FlightComputer& f) {
        if (f.mode() == loss_mode && p.time_s() - f.modes().mode_entry_met_s() >= loss_after_s) {
          p.set_imu_valid(false);
        }
      };
      const FlightResult r = fly(plant, fc, 20.0, 120.0, {}, lose);
      print(phase, r);
      ASSERT_TRUE(plant.touched_down());
      EXPECT_TRUE(fc.faults().active(msgs::FaultCode::kImuInvalid));
      EXPECT_TRUE(r.landed);
      EXPECT_EQ(count_info(r, msgs::InfoCode::kHardImpact), 0);
      // Measured 0.21-0.64 m off the pad and up to 0.25 m/s lateral (without the seed:
      // 15-21 m and 3-5 m/s).
      EXPECT_LT(r.touchdown_offset_m, 1.5);
      EXPECT_LT(r.touchdown_lateral_mps, vehicle.max_touchdown_lateral_mps);
    }
  }
}

// IMU loss with a lateral CoM offset (docs/fsw/README.md, "IMU loss with a lateral CoM
// offset"): the offset along body x, the IMU lost for good 2 s into HOVER or 3 s into DESCENT.
// The study behind the table there; run with --gtest_also_run_disabled_tests.
TEST_F(ClosedLoop, DISABLED_ImuLossCoMOffsetStudy) {
  for (const auto& [phase, mode, after_s] :
       {std::tuple{"H+2", FlightMode::kHover, 2.0}, std::tuple{"D+3", FlightMode::kDescent, 3.0}}) {
    for (const double offset_mm : {0.0, 5.0, 10.0, 15.0, 20.0}) {
      for (const std::uint64_t seed : {1U, 2U, 3U}) {
        PlantOptions options;
        options.noise = true;
        options.seed = seed;
        options.com_offset_m = Vec3{offset_mm * 1e-3, 0.0, 0.0};
        Plant plant(vehicle, options);
        FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                          testing::repo_site());
        const FlightMode loss_mode = mode;
        const double loss_after_s = after_s;
        const CycleHook lose = [loss_mode, loss_after_s](Plant& p, const FlightComputer& f) {
          if (f.mode() == loss_mode && p.time_s() - f.modes().mode_entry_met_s() >= loss_after_s) {
            p.set_imu_valid(false);
          }
        };
        const FlightResult r = fly(plant, fc, 20.0, 120.0, {}, lose);
        std::printf(
            "[imu loss %s, %2.0f mm, seed %d] touched down %d, LANDED %d, HARD_IMPACT %d, "
            "touchdown %.2f m/s vertical %.2f m/s lateral, %.2f m off the pad, max tilt %.1f deg\n",
            phase, offset_mm, static_cast<int>(seed), plant.touched_down() ? 1 : 0,
            r.landed ? 1 : 0, count_info(r, msgs::InfoCode::kHardImpact), r.touchdown_vz_mps,
            r.touchdown_lateral_mps, r.touchdown_offset_m, r.max_tilt_rad * 180.0 / M_PI);
      }
    }
  }
}

TEST_F(ClosedLoop, ShortImuDropoutsDoNotAbortTheMission) {
  PlantOptions options;
  options.noise = true;
  options.seed = 5;
  Plant plant(vehicle, options);
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  // Every second, the IMU drops out for 1 to 9 consecutive samples (always below the
  // 10-sample persistence), through ascent, hover and descent.
  const CycleHook dropouts = [](Plant& p, const FlightComputer&) {
    const std::uint64_t cycle = p.tick() / 10;
    const std::uint64_t length = 1 + ((cycle / 100) % 9);
    p.set_imu_valid(cycle % 100 >= length);
  };
  const FlightResult r = fly(plant, fc, 20.0, 90.0, {}, dropouts);
  print("imu dropouts", r);
  const std::vector<FlightMode> expected{
      FlightMode::kIdle,    FlightMode::kArmed,  FlightMode::kAscent, FlightMode::kHover,
      FlightMode::kDescent, FlightMode::kLanded, FlightMode::kIdle};
  EXPECT_EQ(r.modes, expected);
  EXPECT_FALSE(fc.faults().active(msgs::FaultCode::kImuInvalid));
  EXPECT_EQ(count_info(r, msgs::InfoCode::kImuDegraded), 0);
  EXPECT_LT(r.hover_err_max_m, 0.1);
  EXPECT_LT(r.max_tilt_rad, 0.02);
  EXPECT_LT(r.touchdown_vz_mps, 0.65);
}

// The backup's gates stay on through IMU dropouts shorter than the IMU_INVALID persistence:
// a receiver fault whose fix arrives during such a dropout is rejected, not taken.
TEST_F(ClosedLoop, ABadFixInAShortImuDropoutIsGatedByTheBackup) {
  PlantOptions options;
  options.noise = true;
  options.seed = 5;
  Plant plant(vehicle, options);
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  // From 2 s into HOVER, every second: the receiver is off by (15, 0, 8) m for the fixes
  // measured in the first 0.2 s (cycles 0 and 10, carried from cycles 5 and 15), and the IMU
  // drops out for cycles 11 to 19 (9 samples, below the 10-sample persistence), so the fix of
  // cycle 10 arrives without an IMU sample.
  double backup_error_max_m = 0.0;
  const CycleHook hook = [&backup_error_max_m](Plant& p, const FlightComputer& f) {
    const std::uint64_t cycle = (p.tick() / 10) % 100;
    const bool hover = f.mode() == FlightMode::kHover;
    const bool active = hover && p.time_s() - f.modes().mode_entry_met_s() >= 2.0 && cycle < 20;
    p.set_gnss_offset(active ? Vec3{15.0, 0.0, 8.0} : Vec3{});
    p.set_imu_valid(!(active && cycle >= 11));
    if (hover) {
      const Vec3 e = f.estimator().backup_state().position_m - p.position();
      backup_error_max_m = std::max(backup_error_max_m, norm(e));
    }
  };
  const FlightResult r = fly(plant, fc, 20.0, 90.0, {}, hook);
  print("bad fixes in short IMU dropouts", r);
  const GateStats& gates = fc.estimator().backup_gates();
  std::printf("  backup rejected %u GNSS fixes; its largest error in HOVER %.3f m\n",
              gates.gnss_rejected, backup_error_max_m);
  const std::vector<FlightMode> expected{
      FlightMode::kIdle,    FlightMode::kArmed,  FlightMode::kAscent, FlightMode::kHover,
      FlightMode::kDescent, FlightMode::kLanded, FlightMode::kIdle};
  EXPECT_EQ(r.modes, expected);
  EXPECT_EQ(count_info(r, msgs::InfoCode::kImuDegraded), 0);
  EXPECT_GE(gates.gnss_rejected, 14U);    // both bad fixes of each of the 7 to 8 windows
  EXPECT_LT(backup_error_max_m, 0.5);
}

/// Applies a sensor fault from `after_s` seconds into HOVER for `duration_s` (`apply` is
/// called every cycle with whether the fault is active).
CycleHook fault_in_hover(double after_s, double duration_s,
                         std::function<void(Plant&, bool)> apply) {
  return [after_s, duration_s, apply = std::move(apply), start = -1.0](
             Plant& plant, const FlightComputer& fc) mutable {
    if (start < 0.0 && fc.mode() == FlightMode::kHover &&
        plant.time_s() - fc.modes().mode_entry_met_s() >= after_s) {
      start = plant.time_s();
    }
    apply(plant, start >= 0.0 && plant.time_s() - start < duration_s);
  };
}

struct SensorFaultCase {
  const char* name;
  Vec3 gnss_offset_m;         ///< Receiver position error while the fault is active.
  double altimeter_offset_m;  ///< Altimeter range error while the fault is active.
  double duration_s;
  bool recovers;  ///< The filter is valid again before touchdown.
  double max_abort_lateral_m;
};

// docs/icd.md section 9.1: a sensor fault that makes the filter INVALID aborts into the
// fallback descent on the backup estimator, whose gates reject the faulty sensor, so the
// vehicle comes down where the abort began. The descent stays on the backup until touchdown
// even when the filter is valid again (the transient jump): its recovery and resets are
// reported, but the source does not switch back during the ABORT.
TEST_F(ClosedLoop, SensorFaultsInHoverAbortOnTheGatedBackup) {
  constexpr double kForever = std::numeric_limits<double>::infinity();
  const std::vector<SensorFaultCase> cases{
      {"receiver jump (15, 0, 8) m for 3 s", Vec3{15.0, 0.0, 8.0}, 0.0, 3.0, true, 1.0},
      {"receiver jump (15, 0, 8) m, permanent", Vec3{15.0, 0.0, 8.0}, 0.0, kForever, false, 1.0},
      {"altimeter +8 m, permanent", Vec3{}, 8.0, kForever, false, 1.0},
  };
  for (const SensorFaultCase& c : cases) {
    SCOPED_TRACE(c.name);
    PlantOptions options;
    options.noise = true;
    options.seed = 42;
    Plant plant(vehicle, options);
    FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                      testing::repo_site());
    const CycleHook fault = fault_in_hover(2.0, c.duration_s, [&c](Plant& p, bool active) {
      p.set_gnss_offset(active ? c.gnss_offset_m : Vec3{});
      p.set_altimeter_offset(active ? c.altimeter_offset_m : 0.0);
    });
    int abort_cycles_on_filter = 0;
    const CycleHook hook = [&fault, &abort_cycles_on_filter](Plant& p, const FlightComputer& f) {
      fault(p, f);
      if (f.mode() == FlightMode::kAbort && !f.estimator().on_backup()) {
        ++abort_cycles_on_filter;
      }
    };
    const FlightResult r = fly(plant, fc, 20.0, 90.0, {}, hook);
    print(c.name, r);
    const double cleared = first_event_met(r, [](const msgs::TelemetryEvent& e) {
      return e.kind == msgs::EventKind::kFaultCleared && e.fault == msgs::FaultCode::kNavInvalid;
    });
    std::printf("  [%s] NAV_INVALID cleared at %.2f s\n", c.name, cleared);
    const GateStats& gates = fc.estimator().backup_gates();
    std::printf("  [%s] abort began %.2f m from where the vehicle ended; NAV_RESET events %d, "
                "resets %u; backup rejected GNSS %u, altimeter %u\n",
                c.name, r.abort_lateral_m, count_info(r, msgs::InfoCode::kNavReset),
                nav_resets(fc), gates.gnss_rejected, gates.altimeter_rejected);
    ASSERT_TRUE(plant.touched_down());
    EXPECT_TRUE(r.aborted);
    EXPECT_TRUE(r.landed);
    EXPECT_EQ(std::count(r.modes.begin(), r.modes.end(), FlightMode::kAbort), 1);
    EXPECT_EQ(count_fault(r, msgs::EventKind::kFaultRaised, msgs::FaultCode::kNavInvalid), 1);
    EXPECT_EQ(count_fault(r, msgs::EventKind::kFaultRaised, msgs::FaultCode::kImuInvalid), 0);
    EXPECT_EQ(count_info(r, msgs::InfoCode::kImuDegraded), 0);  // not the IMU
    EXPECT_EQ(count_info(r, msgs::InfoCode::kHardImpact), 0);
    expect_soft_touchdown(r);
    EXPECT_LT(r.touchdown_lateral_mps, vehicle.max_touchdown_lateral_mps);
    EXPECT_LT(r.max_tilt_rad, vehicle.max_touchdown_tilt_rad);
    EXPECT_LT(r.abort_lateral_m, c.max_abort_lateral_m);
    // The whole ABORT flies the backup, also after the filter has recovered.
    EXPECT_EQ(abort_cycles_on_filter, 0);
    if (c.recovers) {
      EXPECT_EQ(count_fault(r, msgs::EventKind::kFaultCleared, msgs::FaultCode::kNavInvalid), 1);
      EXPECT_FALSE(fc.estimator().on_backup());  // the latch ends at touchdown
    }
    // The backup rejected the faulty sensor and nothing else.
    if (c.gnss_offset_m.x != 0.0) {
      EXPECT_GT(gates.gnss_rejected, 0U);
    }
    EXPECT_EQ(gates.altimeter_rejected > 0U, c.altimeter_offset_m != 0.0);
    // NAV_RESET (docs/icd.md section 7.1): the first reset of the INVALID episode, then at
    // most one a second; nav_resets counts every reset.
    double last = -kForever;
    int events = 0;
    for (std::size_t i = 0; i < r.events.size(); ++i) {
      if (r.events[i].kind == msgs::EventKind::kInfo &&
          r.events[i].code == msgs::InfoCode::kNavReset) {
        EXPECT_GE(r.event_met_s[i] - last, 1.0 - 1e-9) << "at " << r.event_met_s[i];
        last = r.event_met_s[i];
        ++events;
      }
    }
    EXPECT_GE(events, 1);
    EXPECT_GT(nav_resets(fc), static_cast<std::uint32_t>(events));
  }
}

// Review of #13: a finite but absurd IMU sample passes the IMU checks, fsw's and the filter's
// (1e300 rad/s is finite), and turns the filter's attitude, then its covariance, into NaN. The
// filter's own status stays NOMINAL until it has rejected enough GNSS fixes to reset, about
// 0.5 s, and in a GNSS outage for good: the NaN tilt cosine skips the altimeter, so nothing is
// rejected. fsw leaves the filter on the first cycle whose estimate is not finite and treats it
// as INVALID (docs/icd.md section 9.1): NAV_INVALID, the ABORT, and the fallback descent on the
// backup to touchdown.
//
// The backup takes the same sample (docs/fsw/README.md, Limits of the fallback), so how the
// flights end is checked only with GNSS. Measured on seed 42: with GNSS the vehicle lands, 5.0 m
// off the pad, because the backup passes the sample on as its body rate for one cycle and that
// puts the gimbal trim at its clamp until touchdown; in the outage it touches down at 1.2 m/s
// lateral, a HARD_IMPACT. The sample goes into the frame after a GNSS fix: in a frame that also
// brings a fix it makes the backup's velocity and position absurd as well.
TEST_F(ClosedLoop, ANonFiniteFilterEstimateIsFlownAsNavInvalid) {
  // The numbers guidance and control fly on, and the bias estimates (NavEstimator's check).
  const auto finite_estimate = [](const FlightComputer& f) {
    const NavState& s = f.estimator().filter_state();
    const nav::State& x = f.estimator().record().state;
    const auto all = [](const auto& v) {
      return std::all_of(v.begin(), v.end(), [](double e) { return std::isfinite(e); });
    };
    return is_finite(s.position_m) && is_finite(s.velocity_mps) &&
           all(std::array{s.attitude.w, s.attitude.x, s.attitude.y, s.attitude.z}) &&
           is_finite(s.body_rate_radps) && is_finite(s.accel_world_mps2) && all(x.ba) &&
           all(x.bg) && all(x.bp) && std::isfinite(x.bh);
  };
  for (const bool gnss : {true, false}) {
    const char* const name = gnss ? "gyro 1e300 rad/s" : "gyro 1e300 rad/s, GNSS out";
    SCOPED_TRACE(name);
    PlantOptions options;
    options.noise = true;
    options.seed = 42;
    Plant plant(vehicle, options);
    FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                      testing::repo_site());
    int cycle = 0;             // flight computer steps so far
    int spike = -1;            // the step on the frame with the corrupt sample
    int first_nonfinite = -1;  // the first step whose filter estimate is not finite
    int own_invalid = -1;      // the first step from the spike on that the filter calls INVALID
    std::uint32_t fixes_before = 0;  // GNSS fixes the backup has tested, as of the step before
    bool fix_at_spike = false;
    bool flagged = false;  // NavEstimator::estimate_finite() false on that step
    bool on_backup = false;
    bool nav_invalid = false;
    bool telemetry_invalid = false;
    msgs::NavStatus own_status = msgs::NavStatus::kUninitialized;
    int airborne_on_filter = 0;  // airborne steps from the spike on that fly the filter
    double outage_start = -1.0;
    const CycleHook hook = [&](Plant& p, const FlightComputer& f) {
      ++cycle;
      const std::uint32_t fixes = f.estimator().backup_gates().gnss_tested;
      const bool fix = fixes != fixes_before;  // this step's frame brought a GNSS fix
      fixes_before = fixes;
      if (first_nonfinite < 0 && !finite_estimate(f)) {
        first_nonfinite = cycle;
      }
      if (cycle == spike) {
        fix_at_spike = fix;
        flagged = !f.estimator().estimate_finite();
        on_backup = f.estimator().on_backup();
        nav_invalid = f.faults().active(msgs::FaultCode::kNavInvalid);
        telemetry_invalid = f.telemetry().nav_status == msgs::NavStatus::kInvalid;
        own_status = f.estimator().filter().status();
      }
      if (spike > 0 && cycle >= spike) {
        if (p.airborne() && !f.estimator().on_backup()) {
          ++airborne_on_filter;
        }
        if (own_invalid < 0 && f.estimator().filter().status() == msgs::NavStatus::kInvalid) {
          own_invalid = cycle;
        }
      }
      // 2 s into HOVER: the outage of the second run begins. The corrupt sample goes into the
      // frame after the next GNSS fix (with GNSS), or into the frame 0.5 s into the outage.
      if (spike < 0 && f.mode() == FlightMode::kHover &&
          p.time_s() - f.modes().mode_entry_met_s() >= 2.0) {
        if (!gnss && outage_start < 0.0) {
          p.set_gnss_enabled(false);
          outage_start = p.time_s();
        }
        if (gnss ? fix : p.time_s() - outage_start >= 0.5) {
          p.set_next_imu_rate(Vec3{1e300, 0.0, 0.0});
          spike = cycle + 1;
        }
      }
    };
    const FlightResult r = fly(plant, fc, 20.0, 90.0, {}, hook);
    print(name, r);
    std::printf(
        "  [%s] filter estimate not finite from step %d (the corrupt sample: step %d); "
        "the filter's own status INVALID %d steps later (-1: never); NAV_INVALID raised "
        "%d, IMU_INVALID %d, GNSS_LOST %d, HARD_IMPACT %d; the abort began %.2f m from "
        "where the vehicle ended\n",
        name, first_nonfinite, spike, own_invalid < 0 ? -1 : own_invalid - spike,
        count_fault(r, msgs::EventKind::kFaultRaised, msgs::FaultCode::kNavInvalid),
        count_fault(r, msgs::EventKind::kFaultRaised, msgs::FaultCode::kImuInvalid),
        count_fault(r, msgs::EventKind::kFaultRaised, msgs::FaultCode::kGnssLost),
        count_info(r, msgs::InfoCode::kHardImpact), r.abort_lateral_m);
    ASSERT_GT(spike, 0);
    EXPECT_FALSE(fix_at_spike);
    // fsw leaves the filter on the first step whose estimate is not finite, the corrupt
    // sample's, while the filter still reports itself NOMINAL.
    EXPECT_EQ(first_nonfinite, spike);
    EXPECT_TRUE(flagged);
    EXPECT_TRUE(on_backup);
    EXPECT_TRUE(nav_invalid);
    EXPECT_TRUE(telemetry_invalid);
    EXPECT_EQ(own_status, msgs::NavStatus::kNominal);
    // Its own status: INVALID 0.5 s later with GNSS (51 steps); in the outage, never.
    if (gnss) {
      EXPECT_GT(own_invalid, spike);
    } else {
      EXPECT_EQ(own_invalid, -1);
    }
    // The fallback descent: the ABORT, on the backup to touchdown.
    EXPECT_TRUE(r.aborted);
    EXPECT_EQ(count_fault(r, msgs::EventKind::kFaultRaised, msgs::FaultCode::kNavInvalid), 1);
    EXPECT_EQ(airborne_on_filter, 0);
    EXPECT_TRUE(plant.touched_down());
    // The IMU checks pass the sample.
    EXPECT_EQ(count_fault(r, msgs::EventKind::kFaultRaised, msgs::FaultCode::kImuInvalid), 0);
    EXPECT_EQ(count_info(r, msgs::InfoCode::kImuDegraded), 0);
    if (gnss) {
      EXPECT_TRUE(r.landed);
      EXPECT_EQ(count_info(r, msgs::InfoCode::kHardImpact), 0);
      EXPECT_LT(r.touchdown_lateral_mps, vehicle.max_touchdown_lateral_mps);
    }
  }
}

/// The repository's navigation parameters with measurement management on (docs/nav.md
/// section 12). The plant's units B and C carry unit A's sample: management refers them to
/// unit A's mounts, and the GNSS calibration on the pad takes out the antennas' offsets.
nav::Params managed_nav_params(const VehicleConfig& vehicle) {
  nav::Params p = testing::repo_nav_params(vehicle);
  p.management.enabled = true;
  return p;
}

bool finite3(const std::array<double, 3>& v) {
  return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

// docs/fdir.md 9.2 (fsw nav), the stage-2 case of ANonFiniteFilterEstimateIsFlownAsNavInvalid
// with management on: the 1e300 rad/s gyro sample is beyond the gyro's range (section 12.2),
// so management excludes it, in one unit or in all three, and neither the filter nor the
// backup ever reads it. The flight goes on as if nothing had happened: no NAV_INVALID, no
// abort, a landing.
TEST_F(ClosedLoop, ManagementExcludesTheAbsurdGyroSample) {
  for (const bool every_unit : {false, true}) {
    const char* const name = every_unit ? "gyro 1e300 rad/s in A, B and C, management on"
                                        : "gyro 1e300 rad/s in unit C, management on";
    SCOPED_TRACE(name);
    PlantOptions options;
    options.noise = true;
    options.seed = 42;
    Plant plant(vehicle, options);
    FlightComputer fc(vehicle, config, managed_nav_params(vehicle), sequence,
                      testing::repo_site());
    bool inject = false;     // the next frame carries the sample
    bool injected = false;   // the frame fsw just stepped on carried it
    bool checked = false;
    bool always_finite = true;
    bool backup_finite = true;
    std::array<msgs::UnitHealth, 3> health{};
    bool fused_imu = true;
    const CycleHook hook = [&](Plant& p, const FlightComputer& f) {
      always_finite = always_finite && f.estimator().estimate_finite();
      backup_finite = backup_finite && finite3(f.estimator().backup_input().imu_angular_rate_radps);
      if (injected) {
        injected = false;
        checked = true;
        health = f.estimator().management().health.at(0);
        fused_imu = f.estimator().management().fused.imu_valid;
      }
      if (!checked && !inject && f.mode() == FlightMode::kHover &&
          p.time_s() - f.modes().mode_entry_met_s() >= 2.0) {
        inject = true;
      }
    };
    const FrameHook frame_hook = [&](msgs::SensorFrame& frame, const Plant&,
                                     const FlightComputer&) {
      if (!inject) {
        return;
      }
      inject = false;
      injected = true;
      for (std::size_t u = every_unit ? 0 : 2; u < 3; ++u) {
        frame.imu_angular_rate_radps.at(3 * u) = 1e300;
      }
    };
    const FlightResult r = fly(plant, fc, 20.0, 90.0, {}, hook, frame_hook);
    print(name, r);
    ASSERT_TRUE(checked);
    // The sample is implausible: its unit (or every unit) IMPLAUSIBLE, not isolated (one
    // sample of implausible_isolate_frames).
    for (std::size_t u = 0; u < 3; ++u) {
      const bool spiked = every_unit || u == 2;
      EXPECT_EQ(health.at(u), spiked ? msgs::UnitHealth::kImplausible : msgs::UnitHealth::kOk)
          << "unit " << u;
    }
    // One unit: the median of the other two is the fused sample. All three: no IMU sample in
    // that frame, which the filter holds over (docs/nav.md section 3.1).
    EXPECT_EQ(fused_imu, !every_unit);
    EXPECT_TRUE(always_finite);
    EXPECT_TRUE(backup_finite);
    EXPECT_EQ(count_fault(r, msgs::EventKind::kFaultRaised, msgs::FaultCode::kNavInvalid), 0);
    for (const auto& kind : fc.estimator().management().health) {
      for (const msgs::UnitHealth h : kind) {
        EXPECT_NE(h, msgs::UnitHealth::kIsolated);
      }
    }
    EXPECT_FALSE(r.aborted);
    EXPECT_TRUE(r.landed);
    expect_soft_touchdown(r);
    EXPECT_EQ(count_info(r, msgs::InfoCode::kHardImpact), 0);
  }
}

// FDIR-3 (docs/fdir.md): with management on, the backup's input is the fused frame, so it
// never sees an invalid or an isolated unit's sample. In hover unit B's gyro takes a 0.05 rad/s
// bias (management isolates it by cross-comparison, section 12.4), and every 50th frame unit
// C's specific force is NaN (implausible, excluded, never isolated). Every frame the backup's
// IMU sample is the fused one, and its rate is unit A's: the median of A, B and C (A and C carry
// the same sample), then the mean of A and C or A alone, never B's.
TEST_F(ClosedLoop, TheBackupReadsTheFusedFrame) {
  PlantOptions options;
  options.noise = true;
  options.seed = 42;
  Plant plant(vehicle, options);
  FlightComputer fc(vehicle, config, managed_nav_params(vehicle), sequence, testing::repo_site());
  msgs::SensorFrame seen;  // the frame fsw stepped on last
  bool faulty = false;
  int frames = 0;
  int nan_frames = 0;
  int checked = 0;
  int mismatches = 0;
  int imu_frames = 0;
  const CycleHook hook = [&](Plant& p, const FlightComputer& f) {
    if (frames == 0) {
      return;  // the first frame is the plant's own, before frame_hook
    }
    const SensorSample& in = f.estimator().backup_input();
    const nav::ManagementRecord& m = f.estimator().management();
    ++checked;
    const bool same_imu = in.imu_valid == m.fused.imu_valid &&
                          (!in.imu_valid || (in.imu_angular_rate_radps ==
                                                 m.fused.imu_angular_rate_radps &&
                                             in.imu_specific_force_mps2 ==
                                                 m.fused.imu_specific_force_mps2));
    const bool same_gnss = in.gnss_valid == m.fused.gnss_valid &&
                           in.gnss_fix_count == m.fused.gnss_fix_count &&
                           in.gnss_position_m == m.fused.gnss_position_m;
    // The rate is unit A's, never unit B's biased one.
    const bool unit_a_rate =
        !in.imu_valid ||
        in.imu_angular_rate_radps == unit_vector(seen.imu_angular_rate_radps, 0);
    const bool finite = !in.imu_valid || (finite3(in.imu_angular_rate_radps) &&
                                          finite3(in.imu_specific_force_mps2));
    if (!(same_imu && same_gnss && unit_a_rate && finite)) {
      ++mismatches;
    }
    imu_frames += in.imu_valid ? 1 : 0;
    if (!faulty && f.mode() == FlightMode::kHover &&
        p.time_s() - f.modes().mode_entry_met_s() >= 1.0) {
      faulty = true;
    }
  };
  const FrameHook frame_hook = [&](msgs::SensorFrame& frame, const Plant&,
                                   const FlightComputer& f) {
    ++frames;
    if (faulty) {
      frame.imu_angular_rate_radps.at(3) += 0.05;
      // C's NaN samples once B is out: with B live, A and B alone would fuse to their mean.
      if (frames % 50 == 0 &&
          f.estimator().management().health.at(0).at(1) == msgs::UnitHealth::kIsolated) {
        frame.imu_specific_force_mps2.at(6) = std::numeric_limits<double>::quiet_NaN();
        ++nan_frames;
      }
    }
    seen = frame;
  };
  const FlightResult r = fly(plant, fc, 20.0, 90.0, {}, hook, frame_hook);
  print("unit B gyro bias, unit C NaN samples, management on", r);
  const nav::ManagementRecord& m = fc.estimator().management();
  EXPECT_GT(nan_frames, 10);
  EXPECT_GT(checked, 1000);
  EXPECT_EQ(imu_frames, checked);  // never two NaN frames in a row: A and C always fuse
  EXPECT_EQ(mismatches, 0);
  // Unit B isolated by cross-comparison, C never (the SENSOR_ISOLATED event reaches telemetry
  // with the fault work of docs/fdir.md 9.2, fsw FDIR).
  EXPECT_EQ(m.health.at(0).at(1), msgs::UnitHealth::kIsolated);
  EXPECT_EQ(m.isolation.at(0).at(1), msgs::IsolationReason::kCrossCompare);
  EXPECT_NE(m.health.at(0).at(2), msgs::UnitHealth::kIsolated);
  EXPECT_EQ(m.set_status.at(0), msgs::SensorSetStatus::kDuplex);
  EXPECT_FALSE(r.aborted);
  EXPECT_TRUE(r.landed);
  expect_soft_touchdown(r);
}

TEST_F(ClosedLoop, OutOfLimitsImpactIsNotReportedLanded) {
  // The engine dies in hover: ENGINE_PRESSURE, ABORT, and a 20 m fall. fsw must not call
  // that a landing.
  Plant plant(vehicle, PlantOptions{});
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  const CycleHook engine_failure = [](Plant& p, const FlightComputer& f) {
    if (f.mode() == FlightMode::kHover && p.time_s() - f.modes().mode_entry_met_s() >= 2.0) {
      p.set_engine_failed(true);
    }
  };
  const FlightResult r = fly(plant, fc, 20.0, 60.0, {}, engine_failure);
  ASSERT_TRUE(plant.touched_down());
  EXPECT_GT(plant.touchdown_speed(), 10.0);
  EXPECT_FALSE(r.landed);
  EXPECT_EQ(fc.mode(), FlightMode::kAbort);
  EXPECT_EQ(count_info(r, msgs::InfoCode::kHardImpact), 1);
  EXPECT_EQ(count_info(r, msgs::InfoCode::kImpactSinkRate), 1);
  EXPECT_EQ(count_info(r, msgs::InfoCode::kTouchdown), 0);
  // Engine off after the impact.
  const msgs::ActuatorCommand last = fc.step(plant.sense(), plant.meta());
  EXPECT_FALSE(last.engine_on);
}

/// Estimate errors fsw sees but the plant does not, injected through
/// FlightComputer::inject_estimate_error on the way down (once the vehicle has been above
/// 2 m). Heights are the true base height.
struct EstimateFaults {
  /// Horizontal velocity error while the base is in [lateral_low_m, lateral_high_m).
  double lateral_mps = 0.0;
  double lateral_low_m = 0.0;
  double lateral_high_m = 0.0;
  /// A glitch of `glitch_cycles` cycles when the base first goes below `glitch_at_m`
  /// (< 0: none): height and vertical speed offsets.
  double glitch_at_m = -1.0;
  int glitch_cycles = 0;
  double glitch_dz_m = 0.0;
  double glitch_dvz_mps = 0.0;
  /// Tilt error about body x while the base is below `tilt_below_m` (< 0: none).
  double tilt_rad = 0.0;
  double tilt_below_m = -1.0;
  /// Height (position z) error from the first time the base is below `height_below_m`
  /// (< 0: none) to the end of the flight, the ground included.
  double height_bias_m = 0.0;
  double height_below_m = -1.0;
};

/// Sets the EstimateFaults error for the coming cycle from the plant's truth.
class FaultInjector {
 public:
  explicit FaultInjector(const EstimateFaults& f) : f_(f) {}
  [[nodiscard]] EstimateError next(const Plant& plant) {
    const double base_m = plant.base_height();
    // Faults act on the way down only: armed once the vehicle has been above 2 m.
    armed_ = armed_ || base_m > 2.0;
    EstimateError e;
    if (!armed_) {
      return e;
    }
    if (base_m >= f_.lateral_low_m && base_m < f_.lateral_high_m) {
      e.velocity_mps.x = f_.lateral_mps;
    }
    if (!glitch_started_ && f_.glitch_at_m > 0.0 && base_m < f_.glitch_at_m) {
      glitch_started_ = true;
      glitch_left_ = f_.glitch_cycles;
    }
    if (glitch_left_ > 0) {
      --glitch_left_;
      e.position_m.z = f_.glitch_dz_m;
      e.velocity_mps.z = f_.glitch_dvz_mps;
    }
    if (f_.tilt_below_m > 0.0 && base_m < f_.tilt_below_m) {
      e.roll_rad = f_.tilt_rad;
    }
    biased_ = biased_ || (f_.height_below_m > 0.0 && base_m < f_.height_below_m);
    if (biased_) {
      e.position_m.z += f_.height_bias_m;
    }
    return e;
  }

 private:
  bool biased_ = false;
  EstimateFaults f_;
  bool armed_ = false;
  bool glitch_started_ = false;
  int glitch_left_ = 0;
};

std::vector<msgs::TelemetryEvent> infos(const FlightResult& r, msgs::InfoCode code) {
  std::vector<msgs::TelemetryEvent> out;
  std::copy_if(r.events.begin(), r.events.end(), std::back_inserter(out), [&](const auto& e) {
    return e.kind == msgs::EventKind::kInfo && e.code == code;
  });
  return out;
}

/// The INFO codes that follow the (single) HARD_IMPACT, in order.
std::vector<msgs::InfoCode> impact_causes_after_hard_impact(const FlightResult& r) {
  std::vector<msgs::InfoCode> out;
  bool after = false;
  for (const auto& e : r.events) {
    if (e.kind != msgs::EventKind::kInfo) {
      continue;
    }
    if (e.code == msgs::InfoCode::kHardImpact) {
      after = true;
    } else if (after && (e.code == msgs::InfoCode::kImpactSinkRate ||
                         e.code == msgs::InfoCode::kImpactHorizontalSpeed ||
                         e.code == msgs::InfoCode::kImpactTilt ||
                         e.code == msgs::InfoCode::kImpactTipOver)) {
      out.push_back(e.code);
    }
  }
  return out;
}

/// Flies the hover demo with `faults` in the estimate (and `hook` on the plant).
FlightResult fly_with(const VehicleConfig& vehicle, const FswConfig& config,
                      const std::vector<SequenceEntry>& sequence, const EstimateFaults& faults,
                      const char* name, const CycleHook& hook = {},
                      const FrameHook& frame_hook = {}) {
  Plant plant(vehicle, PlantOptions{});
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  FaultInjector injector(faults);
  // The CycleHook sees a const flight computer; the injection goes through this one.
  FlightComputer* const target = &fc;
  const CycleHook inject = [&](Plant& p, const FlightComputer& f) {
    if (hook) {
      hook(p, f);
    }
    target->inject_estimate_error(injector.next(p));
  };
  FlightResult r = fly(plant, fc, 20.0, 90.0, {}, inject, frame_hook);
  print(name, r);
  const std::string_view mode = msgs::to_string(fc.mode());
  std::printf("[%s] truth at first contact: %.2f m/s sink, %.2f m/s lateral; fsw mode %.*s\n",
              name, plant.touchdown_speed(), plant.touchdown_lateral(),
              static_cast<int>(mode.size()), mode.data());
  return r;
}

EstimateFaults lateral_over_last(double bias_mps, double below_m) {
  EstimateFaults f;
  f.lateral_mps = bias_mps;
  f.lateral_low_m = -1.0;
  f.lateral_high_m = below_m;
  return f;
}

TEST_F(ClosedLoop, LateralExcursionBrakedBeforeContactLands) {
  // fsw sees 0.6 m/s sideways between 0.9 and 0.6 m (over the 0.5 m/s limit), and nothing
  // below: braked before contact. Only the speed at contact is judged (docs/icd.md 7.1).
  EstimateFaults f;
  f.lateral_mps = 0.6;
  f.lateral_low_m = 0.6;
  f.lateral_high_m = 0.9;
  const FlightResult r = fly_with(vehicle, config, sequence, f, "lateral excursion");
  EXPECT_TRUE(r.landed);
  EXPECT_EQ(count_info(r, msgs::InfoCode::kHardImpact), 0);
  EXPECT_EQ(count_info(r, msgs::InfoCode::kTouchdown), 1);
}

TEST_F(ClosedLoop, LateralSpeedAtContactIsAHardImpact) {
  // fsw sees 0.7 m/s sideways over the last 0.3 m: HARD_IMPACT (value: sink rate), followed by
  // IMPACT_HORIZONTAL_SPEED with the speed; the sink rate was in limits, so no
  // IMPACT_SINK_RATE.
  const FlightResult r =
      fly_with(vehicle, config, sequence, lateral_over_last(0.7, 0.3), "lateral at contact");
  EXPECT_FALSE(r.landed);
  const auto hard = infos(r, msgs::InfoCode::kHardImpact);
  ASSERT_EQ(hard.size(), 1U);
  EXPECT_LT(hard[0].value, vehicle.max_touchdown_speed_mps);
  const auto lateral = infos(r, msgs::InfoCode::kImpactHorizontalSpeed);
  ASSERT_EQ(lateral.size(), 1U);
  EXPECT_GT(lateral[0].value, vehicle.max_touchdown_lateral_mps);
  EXPECT_EQ(lateral[0].event_id, hard[0].event_id + 1);
  EXPECT_EQ(impact_causes_after_hard_impact(r),
            std::vector<msgs::InfoCode>{msgs::InfoCode::kImpactHorizontalSpeed});
  EXPECT_EQ(count_info(r, msgs::InfoCode::kTouchdown), 0);
}

// Review of #17, Must fix 1: an estimate that looks arrested and low for a cycle or two while
// the vehicle is still airborne must not disable the touchdown assessment for the rest of the
// descent. Each glitch below reads the lowest foot at 0.05-0.10 m and |vz| at 0.05 m/s.

TEST_F(ClosedLoop, GlitchAtHalfAMetreThenLateralAtContactIsAHardImpact) {
  EstimateFaults f = lateral_over_last(0.7, 0.3);
  f.glitch_at_m = 0.5;
  f.glitch_cycles = 2;
  f.glitch_dz_m = -0.45;
  f.glitch_dvz_mps = 0.45;
  const FlightResult r = fly_with(vehicle, config, sequence, f, "glitch 0.5 m, lateral");
  EXPECT_FALSE(r.landed);
  EXPECT_EQ(count_info(r, msgs::InfoCode::kHardImpact), 1);
  EXPECT_EQ(impact_causes_after_hard_impact(r),
            std::vector<msgs::InfoCode>{msgs::InfoCode::kImpactHorizontalSpeed});
}

TEST_F(ClosedLoop, GlitchThenEngineOutIsAHardImpact) {
  // A 2-cycle glitch at 0.9 m, then the engine dies at 0.7 m: a 3.5 m/s fall.
  EstimateFaults f;
  f.glitch_at_m = 0.9;
  f.glitch_cycles = 2;
  f.glitch_dz_m = -0.85;
  f.glitch_dvz_mps = 0.45;
  const CycleHook engine_out = [](Plant& p, const FlightComputer& c) {
    if (c.mode() == FlightMode::kDescent && p.base_height() < 0.7) {
      p.set_engine_failed(true);
    }
  };
  const FlightResult r =
      fly_with(vehicle, config, sequence, f, "glitch 0.9 m, engine out", engine_out);
  EXPECT_FALSE(r.landed);
  EXPECT_EQ(count_info(r, msgs::InfoCode::kHardImpact), 1);
  const auto sink = infos(r, msgs::InfoCode::kImpactSinkRate);
  ASSERT_EQ(sink.size(), 1U);
  EXPECT_GT(sink[0].value, vehicle.max_touchdown_speed_mps);
  // fast_ground_contact does not evaluate the other criteria: IMPACT_SINK_RATE only.
  EXPECT_EQ(impact_causes_after_hard_impact(r),
            std::vector<msgs::InfoCode>{msgs::InfoCode::kImpactSinkRate});
}

TEST_F(ClosedLoop, BounceLikeArrestThenLateralAtContactIsAHardImpact) {
  // At 0.35 m the estimate reads 2 cycles of an arrested descent with the foot at 0.10 m (one
  // leg kissing the ground, then lifting), then 0.7 m/s sideways at the real contact.
  EstimateFaults f = lateral_over_last(0.7, 0.3);
  f.glitch_at_m = 0.35;
  f.glitch_cycles = 2;
  f.glitch_dz_m = -0.25;
  f.glitch_dvz_mps = 0.45;
  const FlightResult r = fly_with(vehicle, config, sequence, f, "bounce 0.35 m, lateral");
  EXPECT_FALSE(r.landed);
  EXPECT_EQ(count_info(r, msgs::InfoCode::kHardImpact), 1);
  EXPECT_EQ(impact_causes_after_hard_impact(r),
            std::vector<msgs::InfoCode>{msgs::InfoCode::kImpactHorizontalSpeed});
}

TEST_F(ClosedLoop, TiltAtConfirmationIsAHardImpact) {
  // The estimate shows 12 deg of tilt (limit 10) over the last 0.12 m.
  EstimateFaults f;
  f.tilt_rad = 12.0 * M_PI / 180.0;
  f.tilt_below_m = 0.12;
  const FlightResult r = fly_with(vehicle, config, sequence, f, "tilt at confirmation");
  EXPECT_FALSE(r.landed);
  const auto tilt = infos(r, msgs::InfoCode::kImpactTilt);
  ASSERT_EQ(tilt.size(), 1U);
  EXPECT_GT(tilt[0].value, vehicle.max_touchdown_tilt_rad);
  EXPECT_EQ(impact_causes_after_hard_impact(r),
            std::vector<msgs::InfoCode>{msgs::InfoCode::kImpactTilt});
}

TEST_F(ClosedLoop, SeveralCausesFollowHardImpactInCodeOrder) {
  // 0.7 m/s sideways at contact and 12 deg of tilt at confirmation: HARD_IMPACT, then
  // IMPACT_HORIZONTAL_SPEED (13), then IMPACT_TILT (14), as consecutive events.
  EstimateFaults f = lateral_over_last(0.7, 0.3);
  f.tilt_rad = 12.0 * M_PI / 180.0;
  f.tilt_below_m = 0.12;
  const FlightResult r = fly_with(vehicle, config, sequence, f, "lateral and tilt");
  EXPECT_FALSE(r.landed);
  const auto hard = infos(r, msgs::InfoCode::kHardImpact);
  ASSERT_EQ(hard.size(), 1U);
  EXPECT_EQ(impact_causes_after_hard_impact(r),
            (std::vector<msgs::InfoCode>{msgs::InfoCode::kImpactHorizontalSpeed,
                                         msgs::InfoCode::kImpactTilt}));
  EXPECT_EQ(infos(r, msgs::InfoCode::kImpactHorizontalSpeed)[0].event_id, hard[0].event_id + 1);
  EXPECT_EQ(infos(r, msgs::InfoCode::kImpactTilt)[0].event_id, hard[0].event_id + 2);
}

// A switch of the estimate source in the touchdown zone (filter to backup: NAV_INVALID, a
// non-finite filter estimate, the ABORT latch) steps the height and the vertical speed. If
// the step makes the new source look arrested and low, a latch on that cycle would freeze the
// horizontal speed of the approach, and a sideways speed at the real contact would pass. The
// switch is forced as in ANonFiniteFilterEstimateIsFlownAsNavInvalid (a 1e300 rad/s gyro
// sample) with the base 0.22 m up; on that cycle the selected estimate reads 0.12 m low and
// 0.45 m/s slower (the step), and from the next one on 0.7 m/s sideways. Allowed to latch on
// the switch cycle, fsw reports LANDED with no event.
TEST_F(ClosedLoop, NoContactIsLatchedOnASourceSwitch) {
  Plant plant(vehicle, PlantOptions{});
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  FlightComputer* const target = &fc;
  int cycle = 0;
  int spike = -1;
  bool switched_on_spike = false;
  const CycleHook hook = [&](Plant& p, const FlightComputer& f) {
    ++cycle;
    if (cycle == spike) {
      switched_on_spike = f.estimator().on_backup();
    }
    EstimateError e;
    const bool descending = f.mode() == FlightMode::kDescent ||
                            f.mode() == FlightMode::kAbort ||
                            f.mode() == FlightMode::kTerminalDescent;
    if (spike < 0 && descending && p.base_height() < 0.22) {
      p.set_next_imu_rate(Vec3{1e300, 0.0, 0.0});
      spike = cycle + 1;
      e.position_m.z = -0.12;
      e.velocity_mps.z = 0.45;
    } else if (spike > 0) {
      e.velocity_mps.x = 0.7;
    }
    target->inject_estimate_error(e);
  };
  const FlightResult r = fly(plant, fc, 20.0, 90.0, {}, hook);
  print("source switch at 0.22 m", r);
  ASSERT_GT(spike, 0);
  EXPECT_TRUE(switched_on_spike);
  EXPECT_EQ(count_fault(r, msgs::EventKind::kFaultRaised, msgs::FaultCode::kNavInvalid), 1);
  EXPECT_FALSE(r.landed);
  EXPECT_EQ(count_info(r, msgs::InfoCode::kHardImpact), 1);
  EXPECT_EQ(impact_causes_after_hard_impact(r),
            std::vector<msgs::InfoCode>{msgs::InfoCode::kImpactHorizontalSpeed});
}

TEST_F(ClosedLoop, TipOverIsAHardImpact) {
  // A plant that really tips: at the first contact the vehicle falls over onto its side in
  // 0.8 s (PlantOptions::tip_over_at_contact). With the IMU, the touchdown confirmation's
  // tilt check catches it (IMPACT_TILT): HARD_IMPACT, the engine off, never LANDED.
  PlantOptions options;
  options.tip_over_at_contact = true;
  Plant plant(vehicle, options);
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  const FlightResult r = fly(plant, fc, 20.0, 60.0);
  print("tip-over", r);
  EXPECT_FALSE(r.landed);
  EXPECT_EQ(fc.mode(), FlightMode::kAbort);
  ASSERT_EQ(infos(r, msgs::InfoCode::kHardImpact).size(), 1U);
  const std::vector<msgs::InfoCode> causes = impact_causes_after_hard_impact(r);
  EXPECT_NE(std::find(causes.begin(), causes.end(), msgs::InfoCode::kImpactTilt), causes.end());
  EXPECT_GT(tilt_angle(plant.attitude()), 1.4);
}

TEST_F(ClosedLoop, TipOverWithoutTheImuIsAHardImpact) {
  // The same tip-over with the IMU lost in hover for good: no measured tilt. The impact
  // assessment still catches it (the backup's IMU-free estimate sees the antenna sweep
  // sideways as horizontal speed at contact): HARD_IMPACT, the engine off, never LANDED.
  PlantOptions options;
  options.tip_over_at_contact = true;
  Plant plant(vehicle, options);
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  const CycleHook lose_imu = [](Plant& p, const FlightComputer& f) {
    if (f.mode() == FlightMode::kHover) {
      p.set_imu_valid(false);
    }
  };
  const FlightResult r = fly(plant, fc, 20.0, 90.0, {}, lose_imu);
  print("tip-over, IMU lost", r);
  EXPECT_FALSE(r.landed);
  EXPECT_EQ(fc.mode(), FlightMode::kAbort);
  ASSERT_EQ(infos(r, msgs::InfoCode::kHardImpact).size(), 1U);
  EXPECT_FALSE(impact_causes_after_hard_impact(r).empty());
  EXPECT_DOUBLE_EQ(plant.thrust(), 0.0);
}

TEST_F(ClosedLoop, TipOverEvidenceBeforeAnyLegContactIsNoTipOver) {
  // The tip-over check's own path, which needs the other sensors to agree, and with the legs
  // in use a leg contact too (docs/fdir.md section 3.8). The IMU is lost in hover (so no
  // measured tilt), and from 0.6 m down the frames show what a vehicle lying over shows: the
  // antenna 3.2 m low (the check needs 2.5 m) and no altimeter return. The vehicle is upright
  // in the air and no leg has closed: no fix counts, and it lands. Before the legs (#30) the
  // check fired here after 3 fixes, before touchdown.
  Plant plant(vehicle, PlantOptions{});
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  const CycleHook lose_imu = [](Plant& p, const FlightComputer& f) {
    if (f.mode() == FlightMode::kHover) {
      p.set_imu_valid(false);
    }
  };
  bool armed = false;  // the vehicle has been above 2 m
  const FrameHook lying = [&armed](msgs::SensorFrame& frame, const Plant& p,
                                   const FlightComputer&) {
    armed = armed || p.base_height() > 2.0;
    if (armed && p.base_height() < 0.6) {
      for (std::size_t u = 0; u < kFrameUnits; ++u) {
        frame.gnss_position_m.at((3 * u) + 2) -= 3.2;
      }
      frame.altimeter_valid = {};
      frame.altimeter_range_m = {};
    }
  };
  const FlightResult r = fly(plant, fc, 20.0, 90.0, {}, lose_imu, lying);
  print("tip-over evidence before contact", r);
  EXPECT_TRUE(r.landed);
  EXPECT_TRUE(infos(r, msgs::InfoCode::kImpactTipOver).empty());
  EXPECT_TRUE(infos(r, msgs::InfoCode::kHardImpact).empty());
}

TEST_F(ClosedLoop, TipOverEvidenceAfterALegContactIsAHardImpact) {
  // The same evidence from the first contact on, with one working leg switch (three read
  // open). The receiver also reports a 0.5 m/s sink, so the estimate never confirms (|vz|
  // over touchdown.speed_mps) and one leg confirms nothing on its own: after a leg contact and
  // 3 fixes, IMPACT_TIP_OVER only.
  Plant plant(vehicle, PlantOptions{});
  for (int leg = 1; leg < 4; ++leg) {
    plant.set_leg_switch(leg, false);
  }
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  const CycleHook lose_imu = [](Plant& p, const FlightComputer& f) {
    if (f.mode() == FlightMode::kHover) {
      p.set_imu_valid(false);
    }
  };
  const FrameHook lying = [](msgs::SensorFrame& frame, const Plant& p, const FlightComputer&) {
    if (p.touched_down()) {
      for (std::size_t u = 0; u < kFrameUnits; ++u) {
        frame.gnss_position_m.at((3 * u) + 2) -= 3.2;
        frame.gnss_velocity_mps.at((3 * u) + 2) = -0.5;
      }
      frame.altimeter_valid = {};
      frame.altimeter_range_m = {};
    }
  };
  const FlightResult r = fly(plant, fc, 20.0, 90.0, {}, lose_imu, lying);
  print("tip-over evidence after contact", r);
  EXPECT_FALSE(r.landed);
  const auto tip = infos(r, msgs::InfoCode::kImpactTipOver);
  ASSERT_EQ(tip.size(), 1U);
  EXPECT_GE(tip[0].value, 3.0F);
  EXPECT_EQ(impact_causes_after_hard_impact(r),
            std::vector<msgs::InfoCode>{msgs::InfoCode::kImpactTipOver});
}

TEST_F(ClosedLoop, LowGnssHeightOnAnUprightVehicleIsNoTipOver) {
  // The stage-3 relay-fault campaign's class V (77 of 131 crashes): a receiver offset with a
  // downward component put the raw antenna height 2.5 m below upright while the vehicle was
  // upright in the air, and the tip-over check cut the engine above the ground. Here the
  // antenna reads 3.2 m low from 6 m down (well above the ground: the old check fired after
  // 3 fixes, at about 5 m): the altimeter has its return and the IMU shows the vehicle
  // upright, so no fix counts, and the vehicle lands.
  bool armed = false;  // the vehicle has been above 7 m
  const FrameHook low_antenna = [&armed](msgs::SensorFrame& frame, const Plant& p,
                                         const FlightComputer&) {
    armed = armed || p.base_height() > 7.0;
    if (armed && p.base_height() < 6.0) {
      for (std::size_t u = 0; u < kFrameUnits; ++u) {
        frame.gnss_position_m.at((3 * u) + 2) -= 3.2;
      }
    }
  };
  const FlightResult r =
      fly_with(vehicle, config, sequence, EstimateFaults{}, "low antenna", {}, low_antenna);
  EXPECT_TRUE(r.landed);
  EXPECT_TRUE(infos(r, msgs::InfoCode::kImpactTipOver).empty());
  EXPECT_TRUE(infos(r, msgs::InfoCode::kHardImpact).empty());
}

TEST_F(ClosedLoop, LowGnssHeightWithTheImuLostButAnAltimeterReturnIsNoTipOver) {
  // The tip-over check's altimeter condition on its own: the IMU is lost in hover (so the
  // other condition, the tilt or a lost IMU, holds), and from 0.6 m down the antenna reads
  // 3.2 m low, but the altimeter keeps its return, as it does for an upright vehicle. No fix
  // counts and the vehicle lands; a check without the altimeter condition cuts the engine.
  const CycleHook lose_imu = [](Plant& p, const FlightComputer& f) {
    if (f.mode() == FlightMode::kHover) {
      p.set_imu_valid(false);
    }
  };
  bool armed = false;
  const FrameHook low_antenna = [&armed](msgs::SensorFrame& frame, const Plant& p,
                                         const FlightComputer&) {
    armed = armed || p.base_height() > 2.0;
    if (armed && p.base_height() < 0.6) {
      for (std::size_t u = 0; u < kFrameUnits; ++u) {
        frame.gnss_position_m.at((3 * u) + 2) -= 3.2;
      }
    }
  };
  const FlightResult r = fly_with(vehicle, config, sequence, EstimateFaults{},
                                  "low antenna, IMU lost, altimeter return", lose_imu, low_antenna);
  EXPECT_TRUE(infos(r, msgs::InfoCode::kImpactTipOver).empty());
  EXPECT_TRUE(infos(r, msgs::InfoCode::kHardImpact).empty());
  EXPECT_TRUE(r.landed);
}

TEST_F(ClosedLoop, LowGnssHeightAndNoAltimeterReturnOnAnUprightVehicleIsNoTipOver) {
  // The tip-over check's tilt condition on its own: from 0.6 m down the antenna reads 3.2 m
  // low and the altimeter has no return (so the altimeter condition holds), but the IMU is
  // valid and shows the vehicle upright. No fix counts and the vehicle lands; a check
  // without the tilt condition cuts the engine.
  bool armed = false;
  const FrameHook low_antenna = [&armed](msgs::SensorFrame& frame, const Plant& p,
                                         const FlightComputer&) {
    armed = armed || p.base_height() > 2.0;
    if (armed && p.base_height() < 0.6) {
      for (std::size_t u = 0; u < kFrameUnits; ++u) {
        frame.gnss_position_m.at((3 * u) + 2) -= 3.2;
      }
      frame.altimeter_valid = {};
      frame.altimeter_range_m = {};
    }
  };
  const FlightResult r = fly_with(vehicle, config, sequence, EstimateFaults{},
                                  "low antenna, no altimeter, upright", {}, low_antenna);
  EXPECT_TRUE(infos(r, msgs::InfoCode::kImpactTipOver).empty());
  EXPECT_TRUE(infos(r, msgs::InfoCode::kHardImpact).empty());
  EXPECT_TRUE(r.landed);
}

TEST_F(ClosedLoop, AShortHeightGlitchBelowTheStallHeightIsNoTouchdown) {
  // The stalled-descent rule's hold time: at 0.8 m the estimate jumps 0.65 m up and its sink
  // rate 0.5 m/s up for 0.4 s. Meanwhile the rule's geometric conditions hold in the air (the
  // estimate below 1.5 m and 0.5 m above the reference, |vz| near zero): longer than 0.1 s,
  // shorter than the 1 s hold. The thrust, cut back, gathers less than the 0.59 m/s deficit in
  // that time, so the deficit alone also keeps the engine on (#30's per-cycle thrust test held
  // for 0.21 s). The vehicle must land, not fall from 0.8 m.
  EstimateFaults faults;
  faults.glitch_at_m = 0.8;
  faults.glitch_cycles = 40;
  faults.glitch_dz_m = 0.65;
  faults.glitch_dvz_mps = 0.5;
  const FlightResult r = fly_with(vehicle, config, sequence, faults, "height glitch at 0.8 m");
  EXPECT_TRUE(r.landed);
  EXPECT_TRUE(infos(r, msgs::InfoCode::kHardImpact).empty());
  EXPECT_LT(r.touchdown_vz_mps, 0.8);
  EXPECT_GT(r.air_stall_geometric_max_s, 0.15);  // past a 0.1 s hold
  EXPECT_EQ(r.air_stall_max_s, 0.0);  // the deficit never reached the margin in the air
}

TEST_F(ClosedLoop, AnEngineThatCannotDescendIsNoTouchdown) {
  // The review's counterexample to "the stall rule never confirms in the air": an engine
  // whose minimum thrust exceeds the weight cannot descend. Here, from 1.45 m down in the
  // descent, the engine will not throttle below 3 % over the weight (the chamber pressure
  // shows it): the vehicle stops in the air below 1.5 m, slower than 0.25 m/s, while the
  // reference runs on below it. The rule's geometry holds for more than its hold time; its
  // thrust condition does not, so the engine stays on and the vehicle stays in the air (cutting
  // it would drop the vehicle). The flight ends 10 s after the engine sticks.
  Plant plant(vehicle, PlantOptions{});
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  double floor = -1.0;
  double stuck_at_s = -1.0;
  bool stopped = false;
  const CycleHook stuck = [&](Plant& p, const FlightComputer& f) {
    if (floor < 0.0 && f.mode() == FlightMode::kDescent && p.base_height() < 1.45) {
      stuck_at_s = p.time_s();
      floor = 0.0;
    }
    if (stuck_at_s > 0.0) {
      // 3 % over the weight until the descent stops, then 0.3 % over it: the vehicle hangs.
      stopped = stopped || p.velocity().z > -0.05;
      floor = (stopped ? 1.003 : 1.03) * p.mass() * vehicle.g0_mps2 / vehicle.max_thrust_n;
      p.set_throttle_floor(floor);
    }
  };
  // The nominal flight lands at 36.8 s; the engine sticks about 1 s before.
  const FlightResult r = fly(plant, fc, 20.0, 46.0, {}, stuck);
  print("engine floor over the weight", r);
  ASSERT_GT(stuck_at_s, 0.0);
  EXPECT_GT(plant.time_s() - stuck_at_s, 9.0);
  EXPECT_LT(r.max_height_m, 20.5);  // it hung near the ground, it did not climb away
  EXPECT_GT(r.air_stall_geometric_max_s, config.touchdown.stall_time_s);
  EXPECT_LT(r.air_stall_max_s, config.touchdown.stall_time_s);
  EXPECT_FALSE(r.landed);
  EXPECT_FALSE(plant.touched_down());
  EXPECT_EQ(fc.mode(), FlightMode::kDescent);
  EXPECT_GT(plant.thrust(), 0.0);
  EXPECT_TRUE(infos(r, msgs::InfoCode::kHardImpact).empty());
}

TEST_F(ClosedLoop, AbortJustAfterLiftoffLandsOnTheGround) {
  // ABORT 1 m above the pad while climbing: the vertical speed crosses zero below 1.5 m in a
  // descending mode, the low-speed state the stalled-descent rule watches. The descent
  // restarts from the measured state and lands; no touchdown is confirmed in the air.
  Plant plant(vehicle, PlantOptions{});
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  FlightComputer* const target = &fc;
  bool sent = false;
  const CycleHook abort_low = [&](Plant& p, const FlightComputer& f) {
    if (!sent && f.mode() == FlightMode::kAscent && p.base_height() > 1.0) {
      msgs::Command abort{};
      abort.cmd_seq = 1;
      abort.opcode = msgs::CommandOpcode::kAbort;
      target->enqueue_uplink(abort);
      sent = true;
    }
  };
  const FlightResult r = fly(plant, fc, 20.0, 60.0, {}, abort_low);
  print("abort at 1 m in the climb", r);
  ASSERT_TRUE(sent);
  EXPECT_TRUE(r.aborted);
  EXPECT_TRUE(r.landed);
  EXPECT_TRUE(infos(r, msgs::InfoCode::kHardImpact).empty());
  EXPECT_LT(r.touchdown_vz_mps, vehicle.max_touchdown_speed_mps);
}

/// What ends the hover in the arrest flights: the operator's ABORT, or a fault.
enum class ArrestTrigger { kCommand, kEnginePressure, kAttitudeLimit, kImuLoss };

struct ArrestRun {
  double abort_s = -1.0;     ///< ABORT entered (truth time)
  double stopped_s = -1.0;   ///< true horizontal speed first below 0.2 m/s after it
  double arrest_end_s = -1.0;
  double arrest_end_est_mps = -1.0;   ///< estimated horizontal speed when the arrest ended
  double arrest_end_true_mps = -1.0;  ///< true horizontal speed then
  double entry_sink_mps = 0.0;        ///< true sink rate at the abort
  double abort_height_m = 0.0;
  double min_height_in_arrest_m = 1e9;
  double max_tilt_rad = 0.0;  ///< true, from the abort to touchdown
  double contact_s = -1.0;
  double landed_s = -1.0;
  double used_kg = 0.0;       ///< propellant from the abort to the end
  double left_kg = 0.0;
  double stop_m = 0.0;        ///< horizontal distance from the abort to the touchdown
  bool limited = false;       ///< the arrest was limited (AbortArrest::limited)
  std::vector<msgs::TelemetryEvent> events;
};

/// A push (a world-frame force fsw does not model) takes the hovering vehicle to 7.6 m/s, the
/// largest horizontal speed at an abort in the stage-3 relay-fault campaign, and with
/// `sink_mps` > 0 to that sink rate as well; then `trigger` ends the hover.
ArrestRun fly_arrest(const VehicleConfig& vehicle, const FswConfig& config,
                     const std::vector<SequenceEntry>& sequence, ArrestTrigger trigger,
                     double sink_mps = 0.0) {
  ArrestRun r;
  Plant plant(vehicle, PlantOptions{});
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  msgs::Command abort{};
  abort.cmd_seq = 1;
  abort.opcode = msgs::CommandOpcode::kAbort;
  const double push_n = 6.0 * plant.mass();         // net of the hover hold's 1.5 m/s^2
  const double down_n = -14.0 * plant.mass();       // past the vertical loop's authority
  double hover_since = -1.0;
  bool released = false;
  int tilt_error_cycles = 0;
  Vec3 abort_at;
  double abort_propellant_kg = 0.0;
  bool was_arresting = false;
  msgs::SensorFrame frame = plant.sense();
  while (plant.time_s() < 120.0 && r.landed_s < 0.0) {
    if (tilt_error_cycles > 0) {
      // ATTITUDE_LIMIT: the estimated tilt over faults.max_tilt_rad for one cycle (the fault
      // has no persistence).
      EstimateError e;
      e.roll_rad = 0.4;
      fc.inject_estimate_error(e);
      --tilt_error_cycles;
    } else {
      fc.inject_estimate_error(EstimateError{});
    }
    const msgs::ActuatorCommand cmd = fc.step(frame, plant.meta());
    while (const std::optional<msgs::TelemetryEvent> e = fc.events().pop()) {
      r.events.push_back(*e);
    }
    const double vh = std::hypot(plant.velocity().x, plant.velocity().y);
    if (fc.mode() == FlightMode::kHover && hover_since < 0.0) {
      hover_since = plant.time_s();
    }
    if (!released && hover_since >= 0.0 && plant.time_s() > hover_since + 2.0) {
      const bool fast = vh >= 7.6;
      const bool sinking = sink_mps <= 0.0 || -plant.velocity().z >= sink_mps;
      plant.set_external_force(Vec3{fast ? 0.0 : push_n, 0.0, sinking ? 0.0 : down_n});
      if (fast && sinking) {
        released = true;
        plant.set_external_force(Vec3{});
        r.entry_sink_mps = -plant.velocity().z;
        switch (trigger) {
          case ArrestTrigger::kCommand:
            fc.enqueue_uplink(abort);
            break;
          case ArrestTrigger::kEnginePressure:
            plant.set_pressure_scale(0.5);  // the chamber pressure reads half: ENGINE_PRESSURE
            break;
          case ArrestTrigger::kAttitudeLimit:
            tilt_error_cycles = 1;
            break;
          case ArrestTrigger::kImuLoss:
            plant.set_imu_valid(false);
            break;
        }
      }
    }
    if (r.abort_s < 0.0 && fc.mode() == FlightMode::kAbort) {
      r.abort_s = plant.time_s();
      abort_at = plant.position();
      r.abort_height_m = plant.base_height();
      abort_propellant_kg = plant.mass() - vehicle.dry_mass_kg;
    }
    if (r.abort_s >= 0.0) {
      r.max_tilt_rad = std::max(r.max_tilt_rad, tilt_angle(plant.attitude()));
      r.limited = r.limited || fc.arrest_limited();
      if (r.stopped_s < 0.0) {
        r.min_height_in_arrest_m = std::min(r.min_height_in_arrest_m, plant.base_height());
        if (vh < 0.2) {
          r.stopped_s = plant.time_s();
        }
      }
      if (was_arresting && !fc.arresting() && r.arrest_end_s < 0.0) {
        r.arrest_end_s = plant.time_s();
        r.arrest_end_est_mps = std::hypot(fc.nav().velocity_mps.x, fc.nav().velocity_mps.y);
        r.arrest_end_true_mps = vh;
      }
      if (r.contact_s < 0.0 && plant.touched_down()) {
        r.contact_s = plant.time_s();
      }
      if (fc.mode() == FlightMode::kLanded) {
        r.landed_s = plant.time_s();
      }
    }
    was_arresting = fc.arresting();
    plant.advance(cmd);
    frame = plant.sense();
  }
  r.stop_m = std::hypot(plant.position().x - abort_at.x, plant.position().y - abort_at.y);
  r.left_kg = plant.mass() - vehicle.dry_mass_kg;
  r.used_kg = abort_propellant_kg - r.left_kg;
  std::printf("[arrest 7.6 m/s, %s, sink %.1f m/s] at %.1f m: arrest ended in %.2f s at %.2f m/s "
              "estimated (%.2f true), truth below 0.2 m/s %.2f s after the abort, %.1f m of "
              "height lost, peak tilt %.1f deg, %s; landed %.1f m on, %.1f kg used after the "
              "abort, %.1f kg left; touchdown %.2f m/s down, %.2f m/s lateral\n",
              trigger == ArrestTrigger::kCommand          ? "ABORT command"
              : trigger == ArrestTrigger::kEnginePressure ? "ENGINE_PRESSURE"
              : trigger == ArrestTrigger::kAttitudeLimit  ? "ATTITUDE_LIMIT"
                                                           : "IMU lost",
              r.entry_sink_mps, r.abort_height_m, r.arrest_end_s - r.abort_s, r.arrest_end_est_mps,
              r.arrest_end_true_mps, r.stopped_s - r.abort_s,
              r.abort_height_m - r.min_height_in_arrest_m, r.max_tilt_rad * 180.0 / std::numbers::pi,
              r.limited ? "limited" : "full", r.stop_m, r.used_kg, r.left_kg,
              plant.touchdown_speed(), plant.touchdown_lateral());
  // No touchdown confirmed in the air: LANDED only after the plant's contact.
  if (r.landed_s > 0.0) {
    EXPECT_GT(r.contact_s, 0.0);
    EXPECT_GE(r.landed_s, r.contact_s);
  }
  EXPECT_LT(plant.touchdown_speed(), vehicle.max_touchdown_speed_mps);
  EXPECT_LT(plant.touchdown_lateral(), vehicle.max_touchdown_lateral_mps);
  for (const msgs::TelemetryEvent& e : r.events) {
    EXPECT_NE(e.code, msgs::InfoCode::kHardImpact);
  }
  return r;
}

bool raised(const ArrestRun& r, msgs::FaultCode fault) {
  return std::any_of(r.events.begin(), r.events.end(), [&](const msgs::TelemetryEvent& e) {
    return e.kind == msgs::EventKind::kFaultRaised && e.fault == fault;
  });
}

TEST_F(ClosedLoop, ArrestFromTheLargestDivertSpeedStaysInLimits) {
  // ABORT by command at 7.6 m/s in a 20 m hover. ABORT arrests first: a velocity null at up
  // to 2.5 m/s^2 with the tracker's 16 deg tilt, the descent slowed to 1 m/s, and then the
  // stage-1 abort descent from where it stopped. The bounds are the shipped values', not the
  // loaded configuration's, so a changed [abort] table fails here.
  const ArrestRun r = fly_arrest(vehicle, config, sequence, ArrestTrigger::kCommand);
  ASSERT_GT(r.abort_s, 0.0);
  ASSERT_GT(r.landed_s, 0.0);
  EXPECT_FALSE(r.limited);
  // The arrest ends on the exit speed (0.2 m/s, estimated), not before and not long after:
  // 2.0 s saturated plus ln(2.5 / 0.2) = 2.5 s exponential, less the attitude loop's lag.
  EXPECT_GT(r.arrest_end_est_mps, 0.15);
  EXPECT_LT(r.arrest_end_est_mps, 0.2);
  EXPECT_LT(r.arrest_end_true_mps, 0.3);
  EXPECT_GT(r.arrest_end_s - r.abort_s, 3.0);
  EXPECT_LT(r.arrest_end_s - r.abort_s, 5.0);
  EXPECT_LT(r.stopped_s - r.abort_s, 5.5);
  // Tilt: at most the arrest's 0.28 rad plus the attitude loop's overshoot, below the
  // ATTITUDE_LIMIT fault (0.35 rad), which must not be raised; and more than the hover hold's
  // 0.15 rad, which a hover-tilt arrest would keep to.
  EXPECT_LT(r.max_tilt_rad, 0.28 + 0.03);
  EXPECT_GT(r.max_tilt_rad, 0.2);
  EXPECT_FALSE(raised(r, msgs::FaultCode::kAttitudeLimit));
  EXPECT_FALSE(raised(r, msgs::FaultCode::kPropellantLow));
  // Propellant: the arrest and the descent from 20 m, with the reserve left over.
  EXPECT_LT(r.used_kg, 120.0);
  EXPECT_GT(r.left_kg, vehicle.propellant_reserve_kg);
  // Where the vehicle stopped (no swing back to the abort point): about
  // (7.6^2 - 2.5^2) / (2 x 2.5) + 2.5 / 1 = 12.8 m plus the lag.
  EXPECT_GT(r.stop_m, 10.0);
  EXPECT_LT(r.stop_m, 25.0);
}

TEST_F(ClosedLoop, ArrestFromDivertSpeedWhileSinkingStaysInLimits) {
  // The campaign's worst abort state is 7.6 m/s horizontally while sinking at up to 6 m/s
  // (report 8.1). The same push, and one downwards until the vehicle sinks at 5 m/s, then
  // the ABORT command: the arrest brakes the sink to 1 m/s at 2 m/s^2 meanwhile.
  const ArrestRun r = fly_arrest(vehicle, config, sequence, ArrestTrigger::kCommand, 5.0);
  ASSERT_GT(r.abort_s, 0.0);
  ASSERT_GT(r.landed_s, 0.0);
  EXPECT_GT(r.entry_sink_mps, 5.0);
  EXPECT_FALSE(r.limited);
  // Height lost until the vehicle is stopped: the sink braked at 2 m/s^2 from 5+ m/s (about
  // 6 m) and the 1 m/s descent through the rest of the arrest.
  EXPECT_LT(r.abort_height_m - r.min_height_in_arrest_m, 14.0);
  EXPECT_LT(r.max_tilt_rad, 0.28 + 0.03);
  EXPECT_FALSE(raised(r, msgs::FaultCode::kAttitudeLimit));
  EXPECT_GT(r.left_kg, vehicle.propellant_reserve_kg);
}

TEST_F(ClosedLoop, ArrestAfterEnginePressureKeepsToTheHoverLimits) {
  // The chamber pressure reads half of what it is: ENGINE_PRESSURE aborts at 7.6 m/s. With
  // an engine that cannot be trusted the arrest asks no more than the stage-1 ABORT did: the
  // hover hold's 0.15 rad tilt and lateral acceleration, and the stage-1 descent rate limit.
  // (A real thrust shortfall that large, the engine 34 % short, crashes from a hover at rest
  // too: the stage-1 ABORT cannot hold it, arrest or not; docs/fsw/README.md, "Limits".)
  const ArrestRun r = fly_arrest(vehicle, config, sequence, ArrestTrigger::kEnginePressure);
  ASSERT_GT(r.abort_s, 0.0);
  ASSERT_GT(r.landed_s, 0.0);
  EXPECT_TRUE(raised(r, msgs::FaultCode::kEnginePressure));
  EXPECT_TRUE(r.limited);
  EXPECT_LT(r.max_tilt_rad, 0.15 + 0.03);
  EXPECT_GT(r.left_kg, 0.0);
}

TEST_F(ClosedLoop, ArrestAfterAttitudeLimitKeepsToTheHoverLimits) {
  // ATTITUDE_LIMIT (an estimated tilt over 0.35 rad for one cycle) aborts at 7.6 m/s: the
  // arrest then keeps to the hover hold's tilt, latched until it ends, though the fault
  // clears 0.5 s later.
  const ArrestRun r = fly_arrest(vehicle, config, sequence, ArrestTrigger::kAttitudeLimit);
  ASSERT_GT(r.abort_s, 0.0);
  ASSERT_GT(r.landed_s, 0.0);
  EXPECT_TRUE(raised(r, msgs::FaultCode::kAttitudeLimit));
  EXPECT_TRUE(r.limited);
  EXPECT_LT(r.max_tilt_rad, 0.15 + 0.03);
  EXPECT_GT(r.left_kg, vehicle.propellant_reserve_kg);
}

TEST_F(ClosedLoop, ArrestAfterImuLossIsLimited) {
  // The IMU lost at 7.6 m/s: IMU_INVALID aborts, and without a measured attitude the arrest
  // keeps to the hover hold's limits. Whether it then lands within the limits is the stage-2
  // IMU-loss limit (docs/fsw/README.md, "Limits of stage 2"), so only the limit is checked.
  const ArrestRun r = fly_arrest(vehicle, config, sequence, ArrestTrigger::kImuLoss);
  ASSERT_GT(r.abort_s, 0.0);
  EXPECT_TRUE(raised(r, msgs::FaultCode::kImuInvalid));
  EXPECT_TRUE(r.limited);
}

TEST_F(ClosedLoop, TheArrestRestartsWithTheFallbackDescent) {
  // ABORT by command at rest (no arrest), then a push while ABORT flies the filter, then a
  // receiver jump: NAV_INVALID starts the fallback descent and the ABORT profile restarts from
  // the backup's estimate. The vehicle is moving at more than 0.5 m/s there, so the restart
  // arrests it (icd.md section 9.1) instead of holding the point where it was.
  Plant plant(vehicle, PlantOptions{});
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  msgs::Command abort{};
  abort.cmd_seq = 1;
  abort.opcode = msgs::CommandOpcode::kAbort;
  double hover_since = -1.0;
  double abort_s = -1.0;
  bool arrested_at_abort = false;
  bool jumped = false;
  bool switched = false;
  bool arrested_at_switch = false;
  double speed_at_switch = 0.0;
  bool landed = false;
  msgs::SensorFrame frame = plant.sense();
  while (plant.time_s() < 90.0 && !landed) {
    const bool on_backup = fc.estimator().on_backup();
    const msgs::ActuatorCommand cmd = fc.step(frame, plant.meta());
    while (fc.events().pop()) {
    }
    if (fc.mode() == FlightMode::kHover && hover_since < 0.0) {
      hover_since = plant.time_s();
    }
    if (abort_s < 0.0 && hover_since >= 0.0 && plant.time_s() > hover_since + 2.0) {
      fc.enqueue_uplink(abort);
      abort_s = plant.time_s();
    }
    if (abort_s > 0.0 && fc.mode() == FlightMode::kAbort) {
      arrested_at_abort = arrested_at_abort || (!jumped && fc.arresting());
      const double vh = std::hypot(plant.velocity().x, plant.velocity().y);
      if (!jumped) {
        plant.set_external_force(Vec3{6.0 * plant.mass(), 0.0, 0.0});
        if (vh > 2.0) {
          jumped = true;
          plant.set_gnss_offset(Vec3{15.0, 0.0, 8.0});
        }
      }
      if (!switched && !on_backup && fc.estimator().on_backup()) {
        switched = true;
        plant.set_external_force(Vec3{});
        arrested_at_switch = fc.arresting();
        speed_at_switch = std::hypot(fc.nav().velocity_mps.x, fc.nav().velocity_mps.y);
      }
    }
    landed = fc.mode() == FlightMode::kLanded;
    plant.advance(cmd);
    frame = plant.sense();
  }
  std::printf("[arrest restart] fallback at %.2f m/s estimated: arrest %d; landed %d, "
              "touchdown %.2f m/s down %.2f m/s lateral\n",
              speed_at_switch, arrested_at_switch ? 1 : 0, landed ? 1 : 0,
              plant.touchdown_speed(), plant.touchdown_lateral());
  EXPECT_FALSE(arrested_at_abort);  // the ABORT began at rest
  ASSERT_TRUE(switched);
  EXPECT_GT(speed_at_switch, 0.5);
  EXPECT_TRUE(arrested_at_switch);
  EXPECT_TRUE(landed);
  EXPECT_LT(plant.touchdown_lateral(), vehicle.max_touchdown_lateral_mps);
}

TEST_F(ClosedLoop, AHeightEstimateBiasedHighLandsOnTheStalledDescent) {
  // The stage-3 relay-fault campaign's class L2: with the altimeter rejected for good, the
  // GNSS-only height read 0.35-0.9 m high on the ground, so the height-based touchdown
  // (base below 0.15 m) never confirmed and the engine ran on. Here the estimated height is
  // 0.6 m high from 3 m down: the ground stops the descent, the reference runs on below the
  // estimate, and the stalled-descent rule confirms touchdown about stall_time_s later.
  EstimateFaults faults;
  faults.height_bias_m = 0.6;
  faults.height_below_m = 3.0;
  const FlightResult r = fly_with(vehicle, config, sequence, faults, "height biased high");
  ASSERT_TRUE(r.landed);
  EXPECT_TRUE(infos(r, msgs::InfoCode::kHardImpact).empty());
  expect_soft_touchdown(r);
}

struct UnderReadCase {
  const char* name;
  double offset_m;  ///< Altimeter range error, sustained from the onset to the end.
  double onset_m;   ///< On the way down, from this true base height (< 0: 2 s into HOVER).
  double ramp_s = 0.0;  ///< The error grows linearly to offset_m over this time (0: a step).
};

// Issue #18 (FDIR-11, docs/fdir.md section 3.8): a sustained altimeter under-read near the
// ground. The estimate reaches the ground while the vehicle is still up to 0.4 m above it, and
// the stage-2 confirmation (height below 0.15 m, |vz| below 0.25 m/s for 5 cycles) can hold
// there; on the estimate alone the engine was cut in the air. With the legs the engine is cut
// only once two legs have closed: the descent goes on at the terminal sink rate below the
// estimated zero until they do, and the touchdown is in limits.
TEST_F(ClosedLoop, AltimeterUnderReadTouchesDownOnTheLegs) {
  const std::vector<UnderReadCase> cases{
      {"altimeter -0.4 m from 0.8 m on the way down", -0.4, 0.8},
      {"altimeter -0.4 m from 0.5 m on the way down", -0.4, 0.5},
      {"altimeter -0.4 m from 2 s into HOVER", -0.4, -1.0},
      {"S1", -0.2, 0.8}, {"S2", -0.3, 0.8}, {"S3", -0.3, 0.6},
      {"R1", -0.4, 1.5, 1.0}, {"R2", -0.4, 2.0, 2.0}, {"R3", -0.4, 1.0, 0.5},
      {"R4", -0.4, 3.0, 4.0}, {"R5", -0.4, 6.0, 10.0},
  };
  for (const UnderReadCase& c : cases) {
    SCOPED_TRACE(c.name);
    PlantOptions options;
    options.noise = true;
    options.seed = 18;
    Plant plant(vehicle, options);
    FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                      testing::repo_site());
    const CycleHook in_hover =
        fault_in_hover(2.0, std::numeric_limits<double>::infinity(), [&c](Plant& p, bool on) {
          if (on) {
            p.set_altimeter_offset(c.offset_m);
          }
        });
    bool armed = false;  // the vehicle has been above 2 m
    double onset_s = -1.0;
    const CycleHook hook = [&](Plant& p, const FlightComputer& f) {
      if (c.onset_m < 0.0) {
        in_hover(p, f);
        return;
      }
      armed = armed || p.base_height() > 2.0;
      if (onset_s < 0.0 && armed && p.base_height() < c.onset_m) {
        onset_s = p.time_s();
      }
      if (onset_s >= 0.0) {
        const double grown = c.ramp_s > 0.0 ? std::min(1.0, (p.time_s() - onset_s) / c.ramp_s) : 1.0;
        p.set_altimeter_offset(grown * c.offset_m);
      }
    };
    const FlightResult r = fly(plant, fc, 20.0, 90.0, {}, hook);
    print(c.name, r);
    std::printf("  [%s] first contact %.2f s, LANDED %.2f s (%.0f ms later), base %.3f m "
                "(estimate %.3f m); TOUCHDOWN_DISAGREE %d\n",
                c.name, r.first_contact_s, r.landed_time_s,
                (r.landed_time_s - r.first_contact_s) * 1e3, r.landed_truth_height_m,
                r.landed_est_height_m,
                count_fault(r, msgs::EventKind::kFaultRaised,
                            msgs::FaultCode::kTouchdownDisagree));
    ASSERT_TRUE(plant.touched_down());
    ASSERT_TRUE(r.landed);
    EXPECT_GE(r.landed_time_s, r.first_contact_s);  // never LANDED above the ground
    EXPECT_LT(r.landed_truth_height_m, 0.01);
    EXPECT_EQ(count_info(r, msgs::InfoCode::kHardImpact), 0);
    expect_soft_touchdown(r);
    EXPECT_EQ(count_info(r, msgs::InfoCode::kLegContact), 1);
  }
}

// The same under-read taken up by the estimate: the estimated height reads 0.4 m low from
// 0.8 m base height down, for good (a filter that has fused the short ranges, docs/fdir.md
// section 3.8). Nothing downstream of the estimate can tell; the legs can.
TEST_F(ClosedLoop, EstimateReadingLowNearTheGroundTouchesDownOnTheLegs) {
  const std::vector<std::pair<double, double>> cases{{0.8, -0.4}, {0.5, -0.4}, {0.3, -0.2}};
  for (const auto& [at, dz] : cases) {
    SCOPED_TRACE(at);
    EstimateFaults f;
    f.glitch_at_m = at;
    f.glitch_cycles = std::numeric_limits<int>::max();
    f.glitch_dz_m = dz;
    Plant plant(vehicle, PlantOptions{});
    FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                      testing::repo_site());
    FaultInjector injector(f);
    FlightComputer* const target = &fc;
    const CycleHook inject = [&](Plant& p, const FlightComputer&) {
      target->inject_estimate_error(injector.next(p));
    };
    const FlightResult r = fly(plant, fc, 20.0, 90.0, {}, inject);
    print("estimate low", r);
    std::printf("  [from %.1f m, %+.1f m] first contact %.2f s, LANDED %.2f s, base then %.3f m; truth sink "
                "at contact %.2f m/s; HARD_IMPACT %d; TOUCHDOWN_DISAGREE %d\n",
                at, dz, r.first_contact_s, r.landed_time_s, r.landed_truth_height_m,
                r.touchdown_vz_mps, count_info(r, msgs::InfoCode::kHardImpact),
                count_fault(r, msgs::EventKind::kFaultRaised,
                            msgs::FaultCode::kTouchdownDisagree));
    ASSERT_TRUE(r.landed);
    EXPECT_GE(r.landed_time_s, r.first_contact_s);
    EXPECT_LT(r.landed_truth_height_m, 0.01);
    EXPECT_EQ(count_info(r, msgs::InfoCode::kHardImpact), 0);
    // The descent goes on through the estimated zero (guidance), braked a little by the step.
    EXPECT_GT(r.touchdown_vz_mps, 0.3);
    EXPECT_LT(r.touchdown_vz_mps, 0.65);
  }
}

// FDIR-11 (docs/fdir.md section 3.8): an estimate that reads the vehicle arrested on the
// ground while it is still in the air. The stage-2 confirmation holds on it (height below
// 0.15 m and |vz| below 0.25 m/s for 5 cycles), and on the estimate alone the engine was cut
// there: a fall from the height of the glitch, reported as LANDED. With the legs the engine
// burns on until two legs have closed.
struct ArrestedGlitchCase {
  const char* name;
  double at_m;  ///< True base height at the start of the glitch.
  int cycles;
  bool disagree;  ///< Long enough for TOUCHDOWN_DISAGREE (touchdown_disagree_s).
};

TEST_F(ClosedLoop, EstimateArrestedInTheAirDoesNotCutTheEngine) {
  const std::vector<ArrestedGlitchCase> cases{
      {"0.1 s at 0.6 m", 0.6, 10, false},
      {"0.1 s at 1.0 m", 1.0, 10, false},
      {"0.7 s at 1.5 m", 1.5, 70, true},
  };
  for (const ArrestedGlitchCase& c : cases) {
    SCOPED_TRACE(c.name);
    EstimateFaults f;
    f.glitch_at_m = c.at_m;
    f.glitch_cycles = c.cycles;
    f.glitch_dz_m = 0.05 - c.at_m;  // the base at 0.05 m...
    f.glitch_dvz_mps = 0.5;         // ...and the descent arrested
    const FlightResult r = fly_with(vehicle, config, sequence, f, c.name);
    std::printf("  [%s] first contact %.2f s, LANDED %.2f s, base then %.3f m; truth sink at "
                "contact %.2f m/s; HARD_IMPACT %d; TOUCHDOWN_DISAGREE %d\n",
                c.name, r.first_contact_s, r.landed_time_s, r.landed_truth_height_m,
                r.touchdown_vz_mps, count_info(r, msgs::InfoCode::kHardImpact),
                count_fault(r, msgs::EventKind::kFaultRaised,
                            msgs::FaultCode::kTouchdownDisagree));
    ASSERT_TRUE(r.landed);
    EXPECT_GE(r.landed_time_s, r.first_contact_s);
    EXPECT_LT(r.landed_truth_height_m, 0.01);
    EXPECT_EQ(count_info(r, msgs::InfoCode::kHardImpact), 0);
    EXPECT_LT(r.touchdown_vz_mps, vehicle.max_touchdown_speed_mps);
    EXPECT_EQ(count_fault(r, msgs::EventKind::kFaultRaised, msgs::FaultCode::kTouchdownDisagree),
              c.disagree ? 1 : 0);
  }
}

struct LegFaultCase {
  const char* name;
  std::uint32_t stuck_open;    ///< Legs whose switch reads open throughout (bit k: leg k).
  std::uint32_t stuck_closed;  ///< Legs whose switch reads closed throughout, from the pad.
};

// Leg-switch faults that leave two working legs (docs/fdir.md section 6.2, L3; section 3.8):
// the touchdown is confirmed on the working legs, at the same contact as with all four. A
// switch closed since the pad has never read open in this flight, so it never counts.
TEST_F(ClosedLoop, TwoWorkingLegsConfirmTheTouchdown) {
  const std::vector<LegFaultCase> cases{
      {"all four legs", 0U, 0U},
      {"leg 0 stuck open (L3)", 0b0001U, 0U},
      {"legs 0 and 1 stuck open", 0b0011U, 0U},
      {"legs 0 and 2 stuck closed from the pad", 0U, 0b0101U},
  };
  for (const LegFaultCase& c : cases) {
    SCOPED_TRACE(c.name);
    PlantOptions options;
    options.noise = true;
    options.seed = 5;
    Plant plant(vehicle, options);
    for (int leg = 0; leg < 4; ++leg) {
      const std::uint32_t bit = 1U << static_cast<unsigned>(leg);
      if ((c.stuck_open & bit) != 0U) {
        plant.set_leg_switch(leg, false);
      } else if ((c.stuck_closed & bit) != 0U) {
        plant.set_leg_switch(leg, true);
      }
    }
    FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                      testing::repo_site());
    const FlightResult r = fly(plant, fc, 20.0, 90.0);
    std::printf("  [%s] first contact %.2f s, LANDED %.2f s (%.0f ms later)\n", c.name,
                r.first_contact_s, r.landed_time_s, (r.landed_time_s - r.first_contact_s) * 1e3);
    ASSERT_TRUE(r.landed);
    EXPECT_GE(r.landed_time_s, r.first_contact_s);
    EXPECT_LT(r.landed_time_s - r.first_contact_s, 0.2);
    EXPECT_EQ(count_info(r, msgs::InfoCode::kHardImpact), 0);
    EXPECT_EQ(count_info(r, msgs::InfoCode::kLegContact), 1);
    EXPECT_EQ(count_fault(r, msgs::EventKind::kFaultRaised, msgs::FaultCode::kTouchdownDisagree),
              0);
    expect_soft_touchdown(r);
  }
}

// One switch closes and the others do not: the signature of relay flight 325 and of 15
// precision_nominal flights, where the first contact rocks the vehicle onto one leg and the
// engine, at most 10 % under the weight at its floor, leaves the other switches short of
// their closure. The estimate route needs one closed leg, so the vehicle lands at the first
// contact, as main does (docs/fdir.md section 3.8), with no TOUCHDOWN_DISAGREE.
TEST_F(ClosedLoop, ALightContactOnOneLegLandsAtOnce) {
  for (int working = 0; working < 4; ++working) {
    SCOPED_TRACE(working);
    PlantOptions options;
    options.noise = true;
    options.seed = 5;
    Plant plant(vehicle, options);
    for (int leg = 0; leg < 4; ++leg) {
      if (leg != working) {
        plant.set_leg_switch(leg, false);
      }
    }
    FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                      testing::repo_site());
    const FlightResult r = fly(plant, fc, 20.0, 90.0);
    std::printf("  [only leg %d closes] first contact %.2f s, LANDED %.2f s (%.0f ms later)\n",
                working, r.first_contact_s, r.landed_time_s,
                (r.landed_time_s - r.first_contact_s) * 1e3);
    ASSERT_TRUE(r.landed);
    EXPECT_GE(r.landed_time_s, r.first_contact_s);
    EXPECT_LT(r.landed_time_s - r.first_contact_s, 0.2);
    EXPECT_EQ(count_info(r, msgs::InfoCode::kHardImpact), 0);
    EXPECT_EQ(count_info(r, msgs::InfoCode::kLegContact), 1);
    EXPECT_EQ(count_fault(r, msgs::EventKind::kFaultRaised, msgs::FaultCode::kTouchdownDisagree),
              0);
    expect_soft_touchdown(r);
  }
}

// Catalogue case L4 (docs/fdir.md section 6.2): every switch stuck open, so no leg closes.
// The estimate confirms on the ground; after touchdown_disagree_s without a leg,
// TOUCHDOWN_DISAGREE, and the stalled-descent confirmation (F3) then stands in for the legs:
// the reference runs on below the ground, the thrust drops under the weight, and after
// stall_time_s the touchdown is confirmed, about 2 s after contact.
TEST_F(ClosedLoop, SwitchesStuckOpenTouchDownOnTheStalledDescent) {
  for (const std::uint32_t open : {0b1111U}) {
    SCOPED_TRACE(open);
    PlantOptions options;
    options.noise = true;
    options.seed = 6;
    Plant plant(vehicle, options);
    for (int leg = 0; leg < 4; ++leg) {
      if ((open & (1U << static_cast<unsigned>(leg))) != 0U) {
        plant.set_leg_switch(leg, false);
      }
    }
    FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                      testing::repo_site());
    const FlightResult r = fly(plant, fc, 20.0, 90.0);
    std::printf("  [stuck open 0x%x] first contact %.2f s, LANDED %.2f s (%.2f s later)\n",
                static_cast<unsigned>(open), r.first_contact_s, r.landed_time_s,
                r.landed_time_s - r.first_contact_s);
    ASSERT_TRUE(r.landed);
    EXPECT_GE(r.landed_time_s, r.first_contact_s);
    EXPECT_LT(r.landed_time_s - r.first_contact_s, 4.0);
    EXPECT_EQ(count_info(r, msgs::InfoCode::kHardImpact), 0);
    EXPECT_EQ(count_fault(r, msgs::EventKind::kFaultRaised, msgs::FaultCode::kTouchdownDisagree),
              1);
    EXPECT_EQ(count_info(r, msgs::InfoCode::kLegContact), 0);
    expect_soft_touchdown(r);
  }
}

/// The long-hover case (LongHoverRunsLowOnPropellantAndDescendsEarly) with `propellant_kg`
/// loaded: PROPELLANT_LOW ends the 60 s hover and the vehicle lands light (49 kg left at
/// touchdown). Without `long_hover_commanded`, the hover demo's own hover. `stuck_open` legs
/// read open throughout; `faults` act on the estimate.
struct LowPropellantRun {
  FlightResult r;
  double contact_kg = -1.0;  ///< propellant at the first contact
  double left_kg = 0.0;      ///< propellant at the end
};

LowPropellantRun fly_low_propellant(const VehicleConfig& vehicle, const FswConfig& config,
                                    const std::vector<SequenceEntry>& sequence,
                                    double propellant_kg, std::uint32_t stuck_open,
                                    const EstimateFaults& faults, const char* name,
                                    bool long_hover_commanded = true) {
  std::vector<SequenceEntry> long_hover = sequence;
  for (SequenceEntry& entry : long_hover) {
    if (long_hover_commanded && entry.command.opcode == msgs::CommandOpcode::kLaunch) {
      entry.command.hover_duration_s = 60.0;
    }
  }
  VehicleConfig light = vehicle;
  light.propellant_kg = propellant_kg;
  Plant plant(light, PlantOptions{});
  for (int leg = 0; leg < 4; ++leg) {
    if ((stuck_open & (1U << static_cast<unsigned>(leg))) != 0U) {
      plant.set_leg_switch(leg, false);
    }
  }
  FlightComputer fc(light, config, testing::repo_nav_params(light), long_hover,
                    testing::repo_site());
  FaultInjector injector(faults);
  FlightComputer* const target = &fc;
  LowPropellantRun run;
  const CycleHook hook = [&](Plant& p, const FlightComputer&) {
    if (run.contact_kg < 0.0 && p.touched_down()) {
      run.contact_kg = p.mass() - light.dry_mass_kg;
    }
    target->inject_estimate_error(injector.next(p));
  };
  run.r = fly(plant, fc, 20.0, 120.0, {}, hook);
  run.left_kg = plant.mass() - light.dry_mass_kg;
  std::printf("  [%s, %.0f kg loaded] first contact %.2f s with %.1f kg, LANDED %.2f s (%.0f ms "
              "later), %.1f kg left; HARD_IMPACT %d, TOUCHDOWN_DISAGREE %d\n",
              name, propellant_kg, run.r.first_contact_s, run.contact_kg, run.r.landed_time_s,
              (run.r.landed_time_s - run.r.first_contact_s) * 1e3, run.left_kg,
              count_info(run.r, msgs::InfoCode::kHardImpact),
              count_fault(run.r, msgs::EventKind::kFaultRaised,
                          msgs::FaultCode::kTouchdownDisagree));
  return run;
}

// Issue #18 review, must-fix: L4 (every switch stuck open) on a PROPELLANT_LOW descent. Only
// the stalled-descent confirmation (F3) is left after TOUCHDOWN_DISAGREE, and at these
// masses the throttle floor's 8 kN is over 0.94 of the weight: #30's per-cycle thrust test
// never held, and the engine burnt the propellant on the ground (250 kg loaded: contact at
// 55.29 s, no LANDED). The deficit integrated over the stall window confirms (docs/fdir.md
// section 3.8), with the 40 kg reserve left. 215 and 230 kg loaded on the hover demo land
// with about 78 and 91 kg, above the 868 kg crossover, as before.
TEST_F(ClosedLoop, SwitchesStuckOpenOnALowPropellantDescentTouchDown) {
  for (const auto& [loaded, long_hover] :
       {std::pair{250.0, true}, std::pair{230.0, false}, std::pair{215.0, false}}) {
    SCOPED_TRACE(loaded);
    const LowPropellantRun run =
        fly_low_propellant(vehicle, config, sequence, loaded, 0b1111U, EstimateFaults{},
                           long_hover ? "L4, PROPELLANT_LOW" : "L4, light", long_hover);
    ASSERT_TRUE(run.r.landed);
    EXPECT_GE(run.r.landed_time_s, run.r.first_contact_s);
    EXPECT_LT(run.r.landed_time_s - run.r.first_contact_s, 3.0);
    EXPECT_GT(run.left_kg, vehicle.propellant_reserve_kg - 5.0);
    EXPECT_EQ(count_info(run.r, msgs::InfoCode::kHardImpact), 0);
    EXPECT_EQ(count_fault(run.r, msgs::EventKind::kFaultRaised,
                          msgs::FaultCode::kTouchdownDisagree),
              1);
    expect_soft_touchdown(run.r);
  }
}

// The same gap from the estimate (review nit 6): an estimate 1.2 m high at contact excludes
// every leg that closes (closed while the estimate reads 1 m or more), so with fewer than
// legs_required legs available F3 decides alone, on a light vehicle.
TEST_F(ClosedLoop, LegsExcludedUnderAnEstimateHighTouchDownOnALightVehicle) {
  EstimateFaults faults;
  faults.height_bias_m = 1.2;
  faults.height_below_m = 3.0;
  const LowPropellantRun run = fly_low_propellant(vehicle, config, sequence, 250.0, 0U, faults,
                                                  "estimate 1.2 m high, low propellant");
  ASSERT_TRUE(run.r.landed);
  EXPECT_GE(run.r.landed_time_s, run.r.first_contact_s);
  EXPECT_LT(run.r.landed_time_s - run.r.first_contact_s, 3.0);
  EXPECT_LT(run.contact_kg, 68.0);  // below #30's crossover
  EXPECT_GT(run.left_kg, vehicle.propellant_reserve_kg - 5.0);
  EXPECT_EQ(count_info(run.r, msgs::InfoCode::kHardImpact), 0);
  expect_soft_touchdown(run.r);
}

// On a light vehicle, the estimate down in the air with working legs (the arrested glitch
// that raises TOUCHDOWN_DISAGREE, and the estimate reading 0.4 m low for good): after the
// disagreement F3 may decide alone, and it must not confirm in the air (fly() checks every
// cycle); the vehicle lands on its legs.
TEST_F(ClosedLoop, AnEstimateDownInTheAirOnALightVehicleIsNoCut) {
  EstimateFaults arrested;
  arrested.glitch_at_m = 1.5;
  arrested.glitch_cycles = 70;
  arrested.glitch_dz_m = 0.05 - 1.5;
  arrested.glitch_dvz_mps = 0.5;
  EstimateFaults low;
  low.glitch_at_m = 0.8;
  low.glitch_cycles = std::numeric_limits<int>::max();
  low.glitch_dz_m = -0.4;
  for (const auto& [faults, name, disagree] :
       {std::tuple{arrested, "arrested 0.7 s at 1.5 m", true},
        std::tuple{low, "0.4 m low from 0.8 m", false}}) {
    SCOPED_TRACE(name);
    const LowPropellantRun run =
        fly_low_propellant(vehicle, config, sequence, 250.0, 0U, faults, name);
    ASSERT_TRUE(run.r.landed);
    EXPECT_GE(run.r.landed_time_s, run.r.first_contact_s);  // never LANDED in the air
    EXPECT_LT(run.r.landed_truth_height_m, 0.01);
    EXPECT_LT(run.contact_kg, 68.0);
    EXPECT_EQ(count_info(run.r, msgs::InfoCode::kHardImpact), 0);
    EXPECT_EQ(count_fault(run.r, msgs::EventKind::kFaultRaised,
                          msgs::FaultCode::kTouchdownDisagree),
              disagree ? 1 : 0);
    EXPECT_LT(run.r.touchdown_vz_mps, vehicle.max_touchdown_speed_mps);
  }
}

/// MET of the first HARD_IMPACT, or -1.
double hard_impact_met(const FlightResult& r) {
  return first_event_met(r, [](const msgs::TelemetryEvent& e) {
    return e.kind == msgs::EventKind::kInfo && e.code == msgs::InfoCode::kHardImpact;
  });
}

/// The plant's lowest foot above the ground [m] (the rigid plant stops the base, not the feet).
double lowest_foot(const Plant& p) {
  double lowest = std::numeric_limits<double>::infinity();
  for (int leg = 0; leg < 4; ++leg) {
    lowest = std::min(lowest, p.foot_height(leg));
  }
  return lowest;
}

/// Prints the impact causes that followed HARD_IMPACT.
void print_causes(const FlightResult& r) {
  for (const msgs::InfoCode c : impact_causes_after_hard_impact(r)) {
    std::printf("  cause %d\n", static_cast<int>(c));
  }
}

// Issue #18 review, item 2: one switch that closes in the air (stuck, or a glitch) below
// 1 m while the vehicle leans past 10 deg cut the engine after 0.3 s as leaning on the legs.
// An arrest leans up to atan(arrest_accel_limit / g), 14 deg: a side push takes the
// descending vehicle sideways, ABORT at 1.8 m starts the arrest, and leg 0 reads closed from
// 1.0 m down. The engine is not cut before the vehicle reaches the ground.
TEST_F(ClosedLoop, OneSwitchClosedWhileLeaningInTheAirIsNoCut) {
  Plant plant(vehicle, PlantOptions{});
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  FlightComputer* const target = &fc;
  msgs::Command abort{};
  abort.cmd_seq = 1;
  abort.opcode = msgs::CommandOpcode::kAbort;
  bool armed = false;  // the vehicle has been above 4 m
  bool aborted = false;
  double leaning_s = 0.0;
  std::vector<double> foot_m;  // the lowest true foot, per cycle
  const CycleHook hook = [&](Plant& p, const FlightComputer& f) {
    armed = armed || p.base_height() > 4.0;
    const double h = p.base_height();
    const bool pushed = armed && !aborted && h < 2.6;
    p.set_external_force(Vec3{pushed ? 0.6 * p.mass() * 9.80665 : 0.0, 0.0, 0.0});
    foot_m.push_back(lowest_foot(p));
    if (armed && !aborted && h < 1.8) {
      std::printf("  ABORT at %.2f m, %.2f m/s sideways\n", h,
                  std::hypot(p.velocity().x, p.velocity().y));
      aborted = true;
      target->enqueue_uplink(abort);
    }
    if (armed && h < 1.0) {
      p.set_leg_switch(0, true);
      if (!p.touched_down() && tilt_angle(f.nav().attitude) > vehicle.max_touchdown_tilt_rad) {
        leaning_s += 0.01;
      }
    }
  };
  const FlightResult r = fly(plant, fc, 20.0, 90.0, {}, hook);
  print("one switch closed while leaning", r);
  std::printf("  estimate leaning past 10 deg below 1 m in the air for %.2f s; first contact "
              "%.2f s, HARD_IMPACT %.2f s\n",
              leaning_s, r.first_contact_s, hard_impact_met(r));
  print_causes(r);
  EXPECT_GT(leaning_s, 0.3);  // long enough for the leaning-on-the-legs count
  const double cut = hard_impact_met(r);
  const double foot_at_cut =
      cut < 0.0 ? 0.0 : foot_m.at(static_cast<std::size_t>(std::lround(cut / 0.01)));
  std::printf("  lowest foot at the cut %.3f m\n", foot_at_cut);
  EXPECT_LT(foot_at_cut, config.touchdown.height_m) << "engine cut in the air at " << cut;
}

// Item 2, the sink: one switch closed below 1 m during a 2 m/s sink (a push down from 2.5 m
// to 1.9 m, then the vertical loop brakes) cut the engine at once as a fast ground contact.
// Now the engine is cut only with the estimate at the ground (the true lowest foot within
// touchdown.height_m of it): the sink in the zone still makes that a hard impact
// (ImpactMonitor keeps the zone's largest sink).
TEST_F(ClosedLoop, OneSwitchClosedInAFastDescentIsNoCut) {
  Plant plant(vehicle, PlantOptions{});
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  bool armed = false;
  double sink_below_1m = 0.0;
  std::vector<double> foot_m;  // the lowest true foot, per cycle
  const CycleHook hook = [&](Plant& p, const FlightComputer&) {
    armed = armed || p.base_height() > 3.0;
    const double h = p.base_height();
    foot_m.push_back(lowest_foot(p));
    const bool pushed = armed && h < 2.5 && h > 1.9;
    p.set_external_force(Vec3{0.0, 0.0, pushed ? -14.0 * p.mass() : 0.0});
    if (armed && h < 1.0) {
      p.set_leg_switch(0, true);
      if (!p.touched_down()) {
        sink_below_1m = std::max(sink_below_1m, -p.velocity().z);
      }
    }
  };
  const FlightResult r = fly(plant, fc, 20.0, 90.0, {}, hook);
  print("one switch closed in a fast descent", r);
  std::printf("  sink below 1 m up to %.2f m/s; first contact %.2f s, HARD_IMPACT %.2f s\n",
              sink_below_1m, r.first_contact_s, hard_impact_met(r));
  print_causes(r);
  EXPECT_GT(sink_below_1m, vehicle.max_touchdown_speed_mps);
  const double cut = hard_impact_met(r);
  const double foot_at_cut =
      cut < 0.0 ? 0.0 : foot_m.at(static_cast<std::size_t>(std::lround(cut / 0.01)));
  std::printf("  lowest foot at the cut %.3f m\n", foot_at_cut);
  EXPECT_LT(foot_at_cut, config.touchdown.height_m) << "engine cut in the air at " << cut;
}

// Items 2 and 3: a real tip onto one leg with the estimate right. One switch works (three
// read open); from the first contact the estimate shows 15 deg of tilt and a 0.5 m/s sink,
// so it never confirms and nothing but leaning on the legs (with the estimated lowest foot on
// the ground) can cut: HARD_IMPACT with IMPACT_TILT within 0.5 s.
TEST_F(ClosedLoop, LeaningOnOneLegOnTheGroundIsAHardImpact) {
  Plant plant(vehicle, PlantOptions{});
  for (int leg = 1; leg < 4; ++leg) {
    plant.set_leg_switch(leg, false);
  }
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  FlightComputer* const target = &fc;
  const CycleHook hook = [&](Plant& p, const FlightComputer&) {
    EstimateError e;
    if (p.touched_down()) {
      e.roll_rad = 15.0 * M_PI / 180.0;
      e.velocity_mps.z = -0.5;
    }
    target->inject_estimate_error(e);
  };
  const FlightResult r = fly(plant, fc, 20.0, 90.0, {}, hook);
  print("leaning on one leg", r);
  const double cut = hard_impact_met(r);
  std::printf("  first contact %.2f s, HARD_IMPACT %.2f s\n", r.first_contact_s, cut);
  EXPECT_FALSE(r.landed);
  ASSERT_GT(cut, 0.0);
  EXPECT_GE(cut, r.first_contact_s);
  EXPECT_LT(cut - r.first_contact_s, 0.5);
  EXPECT_EQ(impact_causes_after_hard_impact(r),
            std::vector<msgs::InfoCode>{msgs::InfoCode::kImpactTilt});
}

// Items 2 and 3: a hard contact under an estimate 0.6 m high. The estimated base never goes
// below touchdown.height_m, so only the legs show the contact: two legs closed with a sink
// past the limit in the zone cut the engine as a fast ground contact, at once.
TEST_F(ClosedLoop, AHardContactUnderAnEstimateHighIsAHardImpactAtOnce) {
  // From the contact on, the estimate also shows a 0.5 m/s sink: neither the stage-2
  // confirmation nor the two-leg stopped-descent route (nor F3) can stand in for the cut.
  EstimateFaults faults;
  faults.height_bias_m = 0.6;
  faults.height_below_m = 3.0;
  Plant plant(vehicle, PlantOptions{});
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  FaultInjector injector(faults);
  FlightComputer* const target = &fc;
  bool armed = false;
  const CycleHook hook = [&](Plant& p, const FlightComputer&) {
    armed = armed || p.base_height() > 3.0;
    const bool pushed = armed && !p.touched_down() && p.base_height() < 1.5;
    p.set_external_force(Vec3{0.0, 0.0, pushed ? -14.0 * p.mass() : 0.0});
    EstimateError e = injector.next(p);
    if (p.touched_down()) {
      e.velocity_mps.z = -0.5;
    }
    target->inject_estimate_error(e);
  };
  const FlightResult r = fly(plant, fc, 20.0, 90.0, {}, hook);
  print("hard contact, estimate high", r);
  const double cut = hard_impact_met(r);
  std::printf("  first contact %.2f s at %.2f m/s, HARD_IMPACT %.2f s (%.0f ms later)\n",
              r.first_contact_s, r.touchdown_vz_mps, cut, (cut - r.first_contact_s) * 1e3);
  EXPECT_GT(r.touchdown_vz_mps, vehicle.max_touchdown_speed_mps);
  EXPECT_FALSE(r.landed);
  ASSERT_GT(cut, 0.0);
  EXPECT_GE(cut, r.first_contact_s);
  EXPECT_LT(cut - r.first_contact_s, 0.1);
  const auto causes = impact_causes_after_hard_impact(r);
  ASSERT_FALSE(causes.empty());
  EXPECT_EQ(causes.front(), msgs::InfoCode::kImpactSinkRate);
}

/// L4 on the long-hover PROPELLANT_LOW descent with the reserve set to `reserve_kg` (fsw and
/// plant alike), so the vehicle reaches the ground with about reserve_kg + 9.6 kg. What
/// follows the contact.
struct LightL4Run {
  FlightResult r;
  double contact_kg = -1.0;
  double lift_off_s = -1.0;     ///< the base first leaves the ground after the contact
  double lift_max_m = 0.0;      ///< the highest base after the contact
  double flameout_s = -1.0;     ///< the propellant is gone
  double fall_mps = 0.0;        ///< the largest sink after the lift-off
  double left_kg = 0.0;
};

LightL4Run fly_light_l4(const VehicleConfig& vehicle, const FswConfig& config,
                        const std::vector<SequenceEntry>& sequence, double reserve_kg) {
  std::vector<SequenceEntry> long_hover = sequence;
  for (SequenceEntry& entry : long_hover) {
    if (entry.command.opcode == msgs::CommandOpcode::kLaunch) {
      entry.command.hover_duration_s = 60.0;
    }
  }
  VehicleConfig light = vehicle;
  light.propellant_kg = 250.0;
  light.propellant_reserve_kg = reserve_kg;
  Plant plant(light, PlantOptions{});
  for (int leg = 0; leg < 4; ++leg) {
    plant.set_leg_switch(leg, false);
  }
  FlightComputer fc(light, config, testing::repo_nav_params(light), long_hover,
                    testing::repo_site());
  LightL4Run run;
  const CycleHook hook = [&](Plant& p, const FlightComputer&) {
    if (run.contact_kg < 0.0 && p.touched_down()) {
      run.contact_kg = p.mass() - light.dry_mass_kg;
    }
    if (run.contact_kg >= 0.0) {
      if (run.lift_off_s < 0.0 && p.base_height() > 0.001) {
        run.lift_off_s = p.time_s();
      }
      run.lift_max_m = std::max(run.lift_max_m, p.base_height());
      if (run.lift_off_s >= 0.0) {
        run.fall_mps = std::max(run.fall_mps, -p.velocity().z);
      }
    }
    if (run.flameout_s < 0.0 && p.flamed_out()) {
      run.flameout_s = p.time_s();
    }
  };
  run.r = fly(plant, fc, 20.0, 120.0, {}, hook);
  run.left_kg = plant.mass() - light.dry_mass_kg;
  std::printf("  [L4, reserve %.0f kg] contact %.2f s with %.1f kg; LANDED %.2f s; HARD_IMPACT "
              "%d; lift-off %.2f s, up to %.2f m; flameout %.2f s; fall %.2f m/s; %.1f kg left\n",
              reserve_kg, run.r.first_contact_s, run.contact_kg, run.r.landed_time_s,
              count_info(run.r, msgs::InfoCode::kHardImpact), run.lift_off_s, run.lift_max_m,
              run.flameout_s, run.fall_mps, run.left_kg);
  return run;
}

// The F3 limit on a light vehicle (docs/fdir.md section 3.8), pinned on both sides. In closed
// loop the deficit gathers only once the reference has run 0.5 m below the estimate and the
// throttle has come down to its floor, so the boundary lies between 35.7 and 37.6 kg of
// propellant at contact (about 34 kg at the floor from the contact on). Just above it, the
// touchdown is confirmed on the stalled descent.
TEST_F(ClosedLoop, SwitchesStuckOpenJustAboveTheF3LimitTouchDown) {
  const LightL4Run run = fly_light_l4(vehicle, config, sequence, 28.0);
  EXPECT_GT(run.contact_kg, 36.5);
  EXPECT_LT(run.contact_kg, 39.0);
  ASSERT_TRUE(run.r.landed);
  EXPECT_GE(run.r.landed_time_s, run.r.first_contact_s);
  EXPECT_LT(run.r.landed_time_s - run.r.first_contact_s, 6.5);
  EXPECT_EQ(count_info(run.r, msgs::InfoCode::kHardImpact), 0);
  EXPECT_LT(run.lift_off_s, 0.0);
  EXPECT_GT(run.left_kg, 15.0);
}

// Below the limit the engine burns on at its floor on the ground until the weight falls to
// the floor's thrust (815.8 kg); then the floor lifts the vehicle off, it climbs below 1 m,
// the propellant runs out, and it falls back at about 3.8 m/s: HARD_IMPACT, never LANDED.
TEST_F(ClosedLoop, SwitchesStuckOpenBelowTheF3LimitBurnOutAndFall) {
  const LightL4Run run = fly_light_l4(vehicle, config, sequence, 24.0);
  EXPECT_GT(run.contact_kg, 32.0);
  EXPECT_LT(run.contact_kg, 35.0);
  EXPECT_FALSE(run.r.landed);
  EXPECT_EQ(count_info(run.r, msgs::InfoCode::kTouchdown), 0);
  ASSERT_GT(run.lift_off_s, run.r.first_contact_s);
  EXPECT_GT(run.lift_max_m, 0.5);
  EXPECT_LT(run.lift_max_m, 1.0);
  ASSERT_GT(run.flameout_s, run.lift_off_s);
  EXPECT_GT(run.fall_mps, vehicle.max_touchdown_speed_mps);
  EXPECT_EQ(count_info(run.r, msgs::InfoCode::kHardImpact), 1);
  EXPECT_LT(run.left_kg, 0.1);
}

TEST_F(ClosedLoop, TenMinutesOnThePadKeepTheMassEstimate) {
  // Review finding: clamped chamber-pressure noise used to drain the mass estimate on the pad
  // (4.9 kg in 600 s). With the engine off nothing may be integrated.
  PlantOptions options;
  options.noise = true;
  options.seed = 9;
  Plant plant(vehicle, options);
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), {}, testing::repo_site());
  for (int i = 0; i < 60'000; ++i) {
    plant.advance(fc.step(plant.sense(), plant.meta()));
  }
  EXPECT_EQ(fc.mode(), FlightMode::kIdle);
  EXPECT_DOUBLE_EQ(fc.mass_kg(), vehicle.wet_mass_kg());
  EXPECT_DOUBLE_EQ(plant.mass(), vehicle.wet_mass_kg());
}

TEST_F(ClosedLoop, MassEstimateTracksTheBurn) {
  Plant plant(vehicle, PlantOptions{});
  FlightComputer fc(vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site());
  const FlightResult r = fly(plant, fc, 20.0, 90.0);
  ASSERT_TRUE(r.landed);
  EXPECT_NEAR(fc.mass_kg(), plant.mass(), 0.5);
}

}  // namespace
}  // namespace hoverslam
