// LAND_AT end to end: the complete flight computer (navigation filter, modes, LAND_AT
// guidance, control, FDIR) against the test plant. The command checks of docs/icd.md section
// 8.1 in their order, the DIVERT and TERMINAL_DESCENT rules of section 9 (with an injected
// nav status, and with the filter's own INVALID in TERMINAL_DESCENT), the abandon path, the
// telemetry and GuidancePlan contents, and the landing accuracy quoted in
// docs/fsw/guidance.md.

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <memory>
#include <optional>
#include <string_view>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "hoverslam/command_sequence.hpp"
#include "hoverslam/config.hpp"
#include "hoverslam/estimator.hpp"
#include "hoverslam/flight_computer.hpp"
#include "hoverslam/guidance/land_at.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "support/plant.hpp"
#include "support/repo_config.hpp"

namespace hoverslam {
namespace {

using msgs::FlightMode;
using msgs::NackReason;
using testing::Plant;
using testing::PlantOptions;

constexpr std::uint8_t kTargetPad = 2;  // TP-1 of config/site.toml, (40, 30)

msgs::Command command(std::uint32_t seq, msgs::CommandOpcode op) {
  msgs::Command c{};
  c.cmd_seq = seq;
  c.opcode = op;
  return c;
}

msgs::Command launch(std::uint32_t seq, float altitude_m = 20.0F) {
  msgs::Command c = command(seq, msgs::CommandOpcode::kLaunch);
  c.target_altitude_m = altitude_m;
  c.hover_duration_s = 60.0F;
  return c;
}

msgs::Command land_at(std::uint32_t seq, std::uint8_t pad) {
  msgs::Command c = command(seq, msgs::CommandOpcode::kLandAt);
  c.pad_id = pad;
  return c;
}

/// Everything a flight needs, on the heap (the planner's workspace is large).
struct Rig {
  VehicleConfig vehicle = testing::repo_vehicle();
  FswConfig config = testing::repo_fsw_config();
  SiteConfig site = testing::repo_site();
  std::unique_ptr<Plant> plant;
  std::unique_ptr<FlightComputer> fc;
  msgs::SensorFrame frame{};
  std::vector<msgs::TelemetryEvent> events;
  std::uint32_t seq = 0;

  explicit Rig(const PlantOptions& options = {}, std::optional<VehicleConfig> plant_vehicle = {},
               std::optional<SiteConfig> custom_site = {},
               std::optional<VehicleConfig> fc_vehicle = {}) {
    if (custom_site.has_value()) {
      site = *custom_site;
    }
    if (fc_vehicle.has_value()) {
      vehicle = *fc_vehicle;
    }
    plant = std::make_unique<Plant>(plant_vehicle.value_or(vehicle), options);
    const std::vector<SequenceEntry> none;
    // The filter aligns on the repository's launch pad, where the plant starts, whatever
    // `site` the flight computer is given.
    fc = std::make_unique<FlightComputer>(vehicle, config, testing::repo_nav_params(vehicle), none,
                                          site);
    frame = plant->sense();
  }

  double t() const { return plant->time_s(); }

  void cycle() {
    const msgs::ActuatorCommand cmd = fc->step(frame, plant->meta());
    while (const std::optional<msgs::TelemetryEvent> e = fc->events().pop()) {
      events.push_back(*e);
    }
    expect_no_touchdown_in_the_air();
    plant->advance(cmd);
    frame = plant->sense();
  }

  /// Every LAND_AT flight: LANDED only after the plant has touched the ground (the
  /// stalled-descent rule, or any other, never confirms a touchdown in the air).
  void expect_no_touchdown_in_the_air() {
    if (fc->mode() == FlightMode::kLanded && !plant->touched_down() && !reported_air_touchdown) {
      reported_air_touchdown = true;
      ADD_FAILURE() << "touchdown confirmed in the air at " << t() << " s, base height "
                    << plant->base_height() << " m";
    }
  }
  bool reported_air_touchdown = false;

  void run_for(double s) {
    const double until = t() + s;
    while (t() < until - 1e-9) {
      cycle();
    }
  }

  /// Sends `c` and runs one cycle; returns its CMD_ACK / CMD_NACK event.
  msgs::TelemetryEvent send(const msgs::Command& c) {
    const std::size_t before = events.size();
    fc->enqueue_uplink(c);
    cycle();
    for (std::size_t i = before; i < events.size(); ++i) {
      const msgs::TelemetryEvent& e = events[i];
      if ((e.kind == msgs::EventKind::kCmdAck || e.kind == msgs::EventKind::kCmdNack) &&
          e.cmd_seq == c.cmd_seq) {
        return e;
      }
    }
    ADD_FAILURE() << "no ack or nack for cmd_seq " << c.cmd_seq;
    return {};
  }

  /// IDLE -> ARMED -> LAUNCH to 20 m, then `hover_s` seconds in HOVER.
  void climb_and_hover(double hover_s = 3.0) {
    run_for(1.0);
    EXPECT_EQ(send(command(++seq, msgs::CommandOpcode::kArm)).kind, msgs::EventKind::kCmdAck);
    run_for(1.0);
    EXPECT_EQ(send(launch(++seq)).kind, msgs::EventKind::kCmdAck);
    const double until = t() + 30.0;
    while (fc->mode() != FlightMode::kHover && t() < until) {
      cycle();
    }
    ASSERT_EQ(fc->mode(), FlightMode::kHover);
    run_for(hover_s);
  }

  [[nodiscard]] std::vector<msgs::TelemetryEvent> infos(msgs::InfoCode code) const {
    std::vector<msgs::TelemetryEvent> out;
    for (const msgs::TelemetryEvent& e : events) {
      if (e.kind == msgs::EventKind::kInfo && e.code == code) {
        out.push_back(e);
      }
    }
    return out;
  }
};

/// One LAND_AT flight from a 20 m hover over the launch pad.
struct LandRun {
  bool landed = false;
  bool hard_impact = false;
  std::vector<FlightMode> modes;
  double miss_m = -1.0;            ///< Truth base centre to pad centre at touchdown.
  double touchdown_vz_mps = 0.0;   ///< Truth peak sink rate, base below 0.5 m.
  double touchdown_lat_mps = 0.0;  ///< Truth peak horizontal speed there.
  double propellant_kg = 0.0;      ///< Truth, from LAND_AT to touchdown.
  double first_plan_s = -1.0;      ///< LAND_AT ack to the first plan flown.
  double hold_drift_m = 0.0;       ///< Truth horizontal drift while the first plan computes.
  double gate_miss_m = -1.0;       ///< Truth, entering TERMINAL_DESCENT.
  double max_tilt_rad = 0.0;
  double divert_s = 0.0;  ///< LAND_AT to TERMINAL_DESCENT.
  double total_s = 0.0;   ///< LAND_AT to touchdown.
  double first_contact_s = -1.0;      ///< MET of the plant's first ground contact.
  double landed_s = -1.0;             ///< MET of the first LANDED cycle.
  double landed_truth_height_m = 0.0;  ///< True base height then.
  std::vector<double> step_us;
  /// Planned gate arrival (plan start + time of flight) of each plan flown, in order.
  std::vector<double> plan_end_s;
};

using Hook = std::function<void(Rig&)>;

LandRun fly_land_at(Rig& rig, std::uint8_t pad_id, const Hook& hook = {}) {
  LandRun r;
  rig.climb_and_hover();
  const Vec3 start = rig.plant->position();
  const double start_mass = rig.plant->mass();
  const msgs::TelemetryEvent ack = rig.send(land_at(++rig.seq, pad_id));
  EXPECT_EQ(ack.kind, msgs::EventKind::kCmdAck) << msgs::to_string(ack.nack_reason);
  const double t0 = rig.t();
  const Pad* pad = rig.site.pad(pad_id);
  std::uint32_t last_plan_id = 0;
  while (rig.t() < t0 + 90.0) {
    if (hook) {
      hook(rig);
    }
    const auto c0 = std::chrono::steady_clock::now();
    const msgs::ActuatorCommand cmd = rig.fc->step(rig.frame, rig.plant->meta());
    const auto c1 = std::chrono::steady_clock::now();
    const FlightMode mode = rig.fc->mode();
    if (mode == FlightMode::kDivert || mode == FlightMode::kTerminalDescent) {
      r.step_us.push_back(std::chrono::duration<double, std::micro>(c1 - c0).count());
    }
    while (const std::optional<msgs::TelemetryEvent> e = rig.fc->events().pop()) {
      rig.events.push_back(*e);
      if (e->kind == msgs::EventKind::kInfo && e->code == msgs::InfoCode::kHardImpact) {
        r.hard_impact = true;
      }
    }
    if (r.modes.empty() || r.modes.back() != mode) {
      r.modes.push_back(mode);
      if (mode == FlightMode::kTerminalDescent && pad != nullptr) {
        r.divert_s = rig.t() - t0;
        r.gate_miss_m = std::hypot(rig.plant->position().x - pad->position_m.x,
                                   rig.plant->position().y - pad->position_m.y);
      }
    }
    if (const std::uint32_t id = rig.fc->land_at().plan_id(); id != 0 && id != last_plan_id) {
      last_plan_id = id;
      const guidance::PdgPlan& p = rig.fc->land_at().divert().active_plan();
      r.plan_end_s.push_back(p.t0_s + p.trajectory.tf_s);
    }
    if (r.first_plan_s < 0.0) {
      if (rig.fc->telemetry().guidance_plan_id != 0) {
        r.first_plan_s = rig.t() - t0;
      } else if (mode == FlightMode::kDivert) {
        r.hold_drift_m = std::max(r.hold_drift_m, std::hypot(rig.plant->position().x - start.x,
                                                             rig.plant->position().y - start.y));
      }
    }
    const double h = rig.plant->base_height();
    if (h < 0.5 && (mode == FlightMode::kTerminalDescent || mode == FlightMode::kDescent ||
                    mode == FlightMode::kAbort)) {
      r.touchdown_vz_mps = std::max(r.touchdown_vz_mps, -rig.plant->velocity().z);
      r.touchdown_lat_mps = std::max(r.touchdown_lat_mps,
                                     std::hypot(rig.plant->velocity().x, rig.plant->velocity().y));
    }
    r.max_tilt_rad = std::max(r.max_tilt_rad, tilt_angle(rig.plant->attitude()));
    rig.expect_no_touchdown_in_the_air();
    if (mode == FlightMode::kLanded && !r.landed) {
      r.landed = true;
      r.landed_s = rig.t();
      r.landed_truth_height_m = h;
      r.total_s = rig.t() - t0;
      r.propellant_kg = start_mass - rig.plant->mass();
      if (pad != nullptr) {
        r.miss_m = std::hypot(rig.plant->position().x - pad->position_m.x,
                              rig.plant->position().y - pad->position_m.y);
      }
    }
    rig.plant->advance(cmd);
    if (r.first_contact_s < 0.0 && rig.plant->touched_down()) {
      r.first_contact_s = rig.t();
    }
    rig.frame = rig.plant->sense();
    if (r.landed && mode == FlightMode::kIdle) {
      break;
    }
    if (r.hard_impact && h < 0.05) {
      break;
    }
  }
  return r;
}

double percentile(std::vector<double> v, double p) {
  if (v.empty()) {
    return 0.0;
  }
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, static_cast<std::size_t>(p * static_cast<double>(v.size())))];
}

void print(const char* name, const LandRun& r) {
  std::printf(
      "[%s] landed %d, miss %.2f m (gate %.2f m), touchdown %.2f m/s down %.2f m/s lateral, "
      "propellant %.1f kg, first plan %.2f s (hold drift %.2f m), divert %.1f s, total %.1f s, "
      "max tilt %.1f deg, step p50 %.0f us p99 %.0f us max %.0f us, gate arrival moved "
      "%+.2f s over %zu re-plans\n",
      name, r.landed ? 1 : 0, r.miss_m, r.gate_miss_m, r.touchdown_vz_mps, r.touchdown_lat_mps,
      r.propellant_kg, r.first_plan_s, r.hold_drift_m, r.divert_s, r.total_s,
      r.max_tilt_rad * 180.0 / M_PI, percentile(r.step_us, 0.5), percentile(r.step_us, 0.99),
      percentile(r.step_us, 1.0),
      r.plan_end_s.empty() ? 0.0 : r.plan_end_s.back() - r.plan_end_s.front(),
      r.plan_end_s.empty() ? std::size_t{0} : r.plan_end_s.size() - 1);
}

bool visited(const LandRun& r, FlightMode m) {
  return std::find(r.modes.begin(), r.modes.end(), m) != r.modes.end();
}

void expect_good_landing(const LandRun& r, const VehicleConfig& v) {
  ASSERT_TRUE(r.landed);
  EXPECT_FALSE(r.hard_impact);
  EXPECT_TRUE(visited(r, FlightMode::kDivert));
  EXPECT_TRUE(visited(r, FlightMode::kTerminalDescent));
  EXPECT_FALSE(visited(r, FlightMode::kDescent));
  EXPECT_FALSE(visited(r, FlightMode::kAbort));
  EXPECT_LT(r.miss_m, 1.0);
  EXPECT_LT(r.touchdown_vz_mps, v.max_touchdown_speed_mps);
  EXPECT_LT(r.touchdown_lat_mps, v.max_touchdown_lateral_mps);
  EXPECT_LT(r.max_tilt_rad, 17.0 * M_PI / 180.0);
  // The hover is held while the first plan is computed (docs/fsw/guidance.md).
  EXPECT_GT(r.first_plan_s, 0.0);
  EXPECT_LT(r.first_plan_s, 0.6);
  EXPECT_LT(r.hold_drift_m, 0.3);
}

// --- Landing accuracy ---------------------------------------------------------------------

TEST(LandAt, NoiseFreeLandingOnTheTargetPad) {
  Rig rig;
  const LandRun r = fly_land_at(rig, kTargetPad);
  print("noise-free", r);
  expect_good_landing(r, rig.vehicle);
  EXPECT_LT(r.miss_m, 0.3);
  EXPECT_EQ(rig.infos(msgs::InfoCode::kTouchdown).size(), 1U);
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kDivertAbandoned).empty());
  // target_pad_id stays set after landing, the plan does not (icd.md sections 7 and 9).
  ASSERT_EQ(rig.fc->mode(), FlightMode::kIdle);
  const msgs::TelemetryState s = rig.fc->telemetry();
  EXPECT_EQ(s.target_pad_id, kTargetPad);
  EXPECT_EQ(s.guidance_plan_id, 0U);
  EXPECT_EQ(s.guidance_status, msgs::GuidanceStatus::kNone);
  EXPECT_FALSE(s.predicted_touchdown_valid);
  msgs::GuidancePlan plan{};
  EXPECT_FALSE(rig.fc->guidance_plan(plan));
}

/// Review M1: the gimbal trim is an angle, so a 10 mm lateral CoM offset (4.0 mrad of gimbal
/// at any thrust) gives a trim that stays near 4.0 mrad through the divert's throttle swings.
/// With the earlier torque estimate it reached 6.5 mrad in DIVERT.
// Issue #18 in TERMINAL_DESCENT (docs/fdir.md catalogue case S11 with one altimeter, FDIR-11):
// the altimeter reads short from 0.8 m base height down, for good. The navigation filter
// rejects the short ranges and goes INVALID, and fsw flies the fallback descent on the gated
// backup over the pad (docs/icd.md section 9.1); the touchdown comes at the real contact, in
// limits, never LANDED above the ground.
TEST(LandAt, AltimeterUnderReadInTerminalDescentTouchesDownOnTheLegs) {
  for (const double offset_m : {-0.4, -0.2}) {
    SCOPED_TRACE(offset_m);
    Rig rig;
    bool armed = false;  // the vehicle has been above 2 m
    const LandRun r = fly_land_at(rig, kTargetPad, [&armed, offset_m](Rig& g) {
      armed = armed || g.plant->base_height() > 2.0;
      if (armed && g.plant->base_height() < 0.8) {
        g.plant->set_altimeter_offset(offset_m);
      }
    });
    print("altimeter under-read", r);
    std::printf("  [%+.1f m] first contact %.2f s, LANDED %.2f s, base then %.3f m, ABORT %d"
                "\n", offset_m, r.first_contact_s, r.landed_s, r.landed_truth_height_m,
                visited(r, FlightMode::kAbort) ? 1 : 0);
    ASSERT_TRUE(r.landed);
    EXPECT_FALSE(r.hard_impact);
    EXPECT_GE(r.landed_s, r.first_contact_s);  // never LANDED above the ground
    EXPECT_LT(r.landed_truth_height_m, 0.01);
    EXPECT_LT(r.miss_m, 1.0);
    EXPECT_LT(r.touchdown_vz_mps, rig.vehicle.max_touchdown_speed_mps);
    EXPECT_LT(r.touchdown_lat_mps, rig.vehicle.max_touchdown_lateral_mps);
  }
}

// The same under-read taken up by the estimate (a filter that has fused the short ranges):
// the estimated height reads low from 0.8 m base height down, for good.
TEST(LandAt, EstimateReadingLowInTerminalDescentTouchesDownOnTheLegs) {
  for (const double dz : {-0.4, -0.2}) {
    SCOPED_TRACE(dz);
    Rig rig;
    bool armed = false;
    const LandRun r = fly_land_at(rig, kTargetPad, [&armed, dz](Rig& g) {
      armed = armed || g.plant->base_height() > 2.0;
      EstimateError e;
      if (armed && g.plant->base_height() < 0.8) {
        e.position_m.z = dz;
      }
      g.fc->inject_estimate_error(e);
    });
    print("estimate low", r);
    std::printf("  [%+.1f m] first contact %.2f s, LANDED %.2f s, base then %.3f m, HARD_IMPACT %d"
                "\n", dz, r.first_contact_s, r.landed_s, r.landed_truth_height_m,
                r.hard_impact ? 1 : 0);
    expect_good_landing(r, rig.vehicle);
    EXPECT_GE(r.landed_s, r.first_contact_s);
    EXPECT_LT(r.landed_truth_height_m, 0.01);
  }
}

TEST(LandAt, TrimStaysAtTheCoMOffsetAngleThroughTheDivert) {
  PlantOptions o;
  o.com_offset_m = Vec3{0.01, 0.0, 0.0};
  Rig rig(o);
  const double needed = -o.com_offset_m.x / rig.vehicle.gimbal_point_body_m.z;  // body y
  struct Span {
    double trim_min = 1.0;
    double trim_max = -1.0;
    double thrust_min = 1e9;
    double thrust_max = 0.0;
  };
  std::array<Span, 2> spans{};  // DIVERT, TERMINAL_DESCENT (above 0.3 m)
  double at_land_at = 0.0;
  bool first = true;
  const LandRun r = fly_land_at(rig, kTargetPad, [&](Rig& g) {
    if (first) {
      at_land_at = g.fc->attitude().trim_rad()[1];  // learned in the climb and hover
      first = false;
    }
    const FlightMode m = g.fc->mode();
    const int i = m == FlightMode::kDivert                                            ? 0
                  : m == FlightMode::kTerminalDescent && g.plant->base_height() > 0.3 ? 1
                                                                                      : -1;
    if (i < 0) {
      return;
    }
    Span& s = spans.at(static_cast<std::size_t>(i));
    const double trim = g.fc->attitude().trim_rad()[1];
    s.trim_min = std::min(s.trim_min, trim);
    s.trim_max = std::max(s.trim_max, trim);
    s.thrust_min = std::min(s.thrust_min, g.plant->thrust_n());
    s.thrust_max = std::max(s.thrust_max, g.plant->thrust_n());
  });
  print("10 mm CoM offset", r);
  expect_good_landing(r, rig.vehicle);
  std::printf("[trim vs throttle] at LAND_AT %.2f mrad (needed %.2f)\n", at_land_at * 1e3,
              needed * 1e3);
  EXPECT_NEAR(at_land_at, needed, 0.3e-3);
  const std::array<const char*, 2> names{"DIVERT", "TERMINAL_DESCENT"};
  for (std::size_t i = 0; i < spans.size(); ++i) {
    const Span& s = spans.at(i);
    std::printf(
        "[trim vs throttle] %-16s thrust %5.0f-%5.0f N, trim %.2f-%.2f mrad (needed "
        "%.2f)\n",
        names.at(i), s.thrust_min, s.thrust_max, s.trim_min * 1e3, s.trim_max * 1e3, needed * 1e3);
    EXPECT_GT(s.thrust_max - s.thrust_min, 1000.0) << names.at(i);  // the throttle moved
    EXPECT_GT(s.trim_min, needed - 0.8e-3) << names.at(i);
    EXPECT_LT(s.trim_max, needed + 0.8e-3) << names.at(i);
  }
}

/// Wind, sensor noise and engine dispersions over several seeds: the terminal descent nulls
/// the lateral error over the pad. The 10-seed statistics with the sim are in the SIL report
/// (docs/fsw/guidance.md); these seeds keep the unit suite fast.
TEST(LandAt, WindNoiseAndDispersionsLandOnThePad) {
  std::vector<double> misses;
  const std::array<Vec3, 4> winds{
      {{3.0, 0.0, 0.0}, {-2.0, 3.0, 0.0}, {0.0, -4.0, 0.0}, {2.5, 2.5, 0.0}}};
  for (std::size_t i = 0; i < winds.size(); ++i) {
    PlantOptions o;
    o.noise = true;
    o.seed = 100 + i;
    o.wind_mps = winds[i];
    VehicleConfig pv = testing::repo_vehicle();
    pv.max_thrust_n *= (i % 2 == 0) ? 0.97 : 1.03;
    pv.isp_s *= (i % 2 == 0) ? 0.98 : 1.02;
    Rig rig(o, pv);
    const LandRun r = fly_land_at(rig, kTargetPad);
    char name[64];
    std::snprintf(name, sizeof(name), "seed %zu, wind %.1f m/s", 100 + i, norm(winds[i]));
    print(name, r);
    expect_good_landing(r, rig.vehicle);
    misses.push_back(r.miss_m);
  }
  EXPECT_LT(percentile(misses, 0.5), 0.3);
  EXPECT_LT(percentile(misses, 1.0), 1.0);
}

/// A constant GNSS position bias is estimated on the launch pad (docs/nav.md 7.5): before
/// launch the pad prior and the ZUPTs hold the position, so the fixes estimate b_p. Guidance
/// puts the estimate on the pad, and the estimate is the truth plus the bias minus b_p, so the
/// vehicle lands off the pad by b_p's error only. Four bounds, as in docs/fsw/guidance.md:
/// b_p's horizontal error; the miss of the estimate (truth plus bias minus b_p, minus the pad),
/// guidance's own error, bounded tightly per flight and in the median; and the truth miss.
TEST(LandAt, GnssBiasIsEstimatedOnTheLaunchPad) {
  const std::array<Vec3, 4> biases{
      {{0.31, -0.53, 0.52}, {-0.6, 0.4, -0.3}, {0.15, 0.7, 0.0}, {-0.45, -0.45, 1.0}}};
  std::vector<double> guidance_misses;
  for (std::size_t i = 0; i < biases.size(); ++i) {
    PlantOptions o;
    o.noise = true;
    o.seed = 200 + i;
    o.wind_mps = Vec3{2.0, 1.0, 0.0};
    o.gnss_bias_m = biases[i];
    Rig rig(o);
    std::array<double, 3> bp{};  // the filter's b_p when fsw enters LANDED
    bool landed = false;
    const LandRun r = fly_land_at(rig, kTargetPad, [&](Rig& g) {
      if (!landed && g.fc->mode() == FlightMode::kLanded) {
        bp = g.fc->estimator().record().state.bp;
        landed = true;
      }
    });
    ASSERT_TRUE(r.landed);
    ASSERT_TRUE(landed);
    const Vec3 p = rig.plant->position();
    const Vec3& b = biases[i];
    const double bp_error = std::hypot(bp[0] - b.x, bp[1] - b.y);
    const double guidance_miss = std::hypot(p.x + b.x - bp[0] - 40.0, p.y + b.y - bp[1] - 30.0);
    std::printf(
        "[gnss bias %.2f m] b_p error %.2f m, truth miss %.2f m, guidance-relative miss %.2f m "
        "(%.2f m without b_p)\n",
        std::hypot(b.x, b.y), bp_error, r.miss_m, guidance_miss,
        std::hypot(p.x + b.x - 40.0, p.y + b.y - 30.0));
    EXPECT_LT(bp_error, 0.3);
    EXPECT_LT(guidance_miss, 0.3);
    EXPECT_LT(r.miss_m, 0.4);
    guidance_misses.push_back(guidance_miss);
  }
  EXPECT_LT(percentile(guidance_misses, 0.5), 0.2);
}

TEST(LandAt, ReturnToTheLaunchPadAndRelaunchFromTheTarget) {
  // LAND_AT names the launch pad too; and LAUNCH from the target pad is allowed.
  Rig rig;
  LandRun r = fly_land_at(rig, kTargetPad);
  ASSERT_TRUE(r.landed);
  ASSERT_EQ(rig.fc->mode(), FlightMode::kIdle);
  r = fly_land_at(rig, 1);
  print("TP-1 -> LP-1", r);
  expect_good_landing(r, rig.vehicle);
  EXPECT_EQ(rig.fc->telemetry().target_pad_id, 1);
}

// --- Telemetry and GuidancePlan ------------------------------------------------------------

TEST(LandAt, TelemetryAndPlanWhileDiverting) {
  Rig rig;
  rig.climb_and_hover();
  ASSERT_EQ(rig.send(land_at(++rig.seq, kTargetPad)).kind, msgs::EventKind::kCmdAck);
  ASSERT_EQ(rig.fc->mode(), FlightMode::kDivert);
  // While the first plan is computed: no plan, status NONE, the pad is set.
  msgs::TelemetryState s = rig.fc->telemetry();
  EXPECT_EQ(s.target_pad_id, kTargetPad);
  EXPECT_EQ(s.guidance_plan_id, 0U);
  EXPECT_EQ(s.guidance_status, msgs::GuidanceStatus::kNone);
  EXPECT_EQ(s.time_to_go_s, 0.0F);
  msgs::GuidancePlan plan{};
  EXPECT_FALSE(rig.fc->guidance_plan(plan));
  // Internally the time to go counts down through the hold (begin + latency - now, then the
  // solved plan's time of flight once it waits for its start), before telemetry shows it.
  const double hold_start = rig.fc->land_at().time_to_go_s();
  rig.cycle();
  EXPECT_NEAR(rig.fc->land_at().time_to_go_s(), hold_start - 0.01, 1e-6);
  while (rig.fc->telemetry().guidance_plan_id == 0 && rig.t() < 60.0) {
    rig.cycle();
  }
  EXPECT_NEAR(rig.fc->land_at().time_to_go_s(),
              rig.fc->land_at().divert().active_plan().trajectory.tf_s +
                  rig.fc->land_at().terminal_duration_s(),
              0.02);
  s = rig.fc->telemetry();
  EXPECT_EQ(s.guidance_plan_id, 1U);
  EXPECT_TRUE(s.guidance_status == msgs::GuidanceStatus::kSolved ||
              s.guidance_status == msgs::GuidanceStatus::kSuboptimal);
  ASSERT_TRUE(s.predicted_touchdown_valid);
  EXPECT_NEAR(s.predicted_touchdown_m[0], 40.0F, 0.1F);
  EXPECT_NEAR(s.predicted_touchdown_m[1], 30.0F, 0.1F);
  const float first_ttg = s.time_to_go_s;
  EXPECT_GT(first_ttg, 10.0F);

  ASSERT_TRUE(rig.fc->guidance_plan(plan));
  EXPECT_EQ(plan.plan_id, s.guidance_plan_id);
  EXPECT_EQ(plan.target_pad_id, kTargetPad);
  EXPECT_EQ(plan.status, s.guidance_status);
  ASSERT_GE(plan.point_count, 2);
  ASSERT_LE(plan.point_count, 20);
  // Starts at the hover (base 20 m above the launch pad), ends on the pad at u = 0.
  EXPECT_FLOAT_EQ(plan.time_s[0], 0.0F);
  EXPECT_NEAR(plan.position_e_m[0], 0.0F, 0.5F);
  EXPECT_NEAR(plan.position_u_m[0], 20.0F, 0.5F);
  const std::size_t last = plan.point_count - 1U;
  EXPECT_NEAR(plan.position_e_m[last], 40.0F, 0.1F);
  EXPECT_NEAR(plan.position_n_m[last], 30.0F, 0.1F);
  EXPECT_FLOAT_EQ(plan.position_u_m[last], 0.0F);
  for (std::size_t i = 1; i < plan.point_count; ++i) {
    EXPECT_GT(plan.time_s[i], plan.time_s[i - 1]);
  }
  for (std::size_t i = plan.point_count; i < 20; ++i) {
    EXPECT_EQ(plan.time_s[i], 0.0F);
  }
  // The plan time origin is the plan start, at or before now.
  EXPECT_LE(plan.plan_met_us, rig.plant->meta().met_us);
  // The time to go counts down.
  rig.run_for(1.0);
  EXPECT_NEAR(rig.fc->telemetry().time_to_go_s, first_ttg - 1.0F, 0.2F);
  // A re-plan increments the plan id.
  rig.run_for(3.0);
  EXPECT_GT(rig.fc->telemetry().guidance_plan_id, 1U);
}

// --- Command checks (icd.md section 7.1 order) ---------------------------------------------

TEST(LandAt, UnknownPadIsNackedAndTheHoverCarriesOn) {
  Rig rig;
  rig.climb_and_hover();
  const msgs::TelemetryEvent e = rig.send(land_at(++rig.seq, 9));
  EXPECT_EQ(e.kind, msgs::EventKind::kCmdNack);
  EXPECT_EQ(e.nack_reason, NackReason::kUnknownPad);
  EXPECT_EQ(rig.fc->mode(), FlightMode::kHover);
  EXPECT_EQ(rig.fc->telemetry().target_pad_id, 0);
}

TEST(LandAt, UnreachablePadIsNackedWithTheReasonBits) {
  SiteConfig site = testing::repo_site();
  site.pads.push_back(Pad{3, "FAR", Vec3{8000.0, 0.0, 0.0}, 3.0});
  Rig rig({}, {}, site);
  rig.climb_and_hover();
  const msgs::TelemetryEvent e = rig.send(land_at(++rig.seq, 3));
  EXPECT_EQ(e.kind, msgs::EventKind::kCmdNack);
  EXPECT_EQ(e.nack_reason, NackReason::kTargetUnreachable);
  EXPECT_NE(static_cast<int>(e.value) & guidance::kPdgUnreachable, 0);
  EXPECT_EQ(rig.fc->mode(), FlightMode::kHover);
  // A duplicate re-emits the original outcome, value included.
  const msgs::TelemetryEvent again = rig.send(land_at(rig.seq, 3));
  EXPECT_EQ(again.nack_reason, NackReason::kTargetUnreachable);
  EXPECT_EQ(again.value, e.value);
}

TEST(LandAt, InvalidInModeComesBeforeEveryOtherCheck) {
  Rig rig;
  rig.climb_and_hover();
  ASSERT_EQ(rig.send(land_at(++rig.seq, kTargetPad)).kind, msgs::EventKind::kCmdAck);
  // A divert cannot be retargeted, even to an unknown pad with a fault active.
  rig.fc->set_fault(msgs::FaultCode::kLoopOverrun, true, 0.0F);
  const msgs::TelemetryEvent e = rig.send(land_at(++rig.seq, 9));
  EXPECT_EQ(e.nack_reason, NackReason::kInvalidInMode);
  EXPECT_EQ(rig.fc->mode(), FlightMode::kDivert);
}

TEST(LandAt, FaultActiveIsCheckedBeforeThePadAndNav) {
  Rig rig;
  rig.climb_and_hover();
  rig.fc->inject_nav_status(msgs::NavStatus::kDegraded);
  rig.fc->set_fault(msgs::FaultCode::kLoopOverrun, true, 0.0F);
  // A warning alone does not refuse it ...
  EXPECT_EQ(rig.send(land_at(++rig.seq, 9)).nack_reason, NackReason::kUnknownPad);
  // ... a flight fault does, before the pad and nav checks.
  rig.fc->set_fault(msgs::FaultCode::kGnssLost, true, 0.0F);
  const std::uint32_t mask = rig.fc->faults().active_mask();
  ASSERT_NE(mask, 0U);
  const msgs::TelemetryEvent e = rig.send(land_at(++rig.seq, 9));
  EXPECT_EQ(e.nack_reason, NackReason::kFaultActive);
  EXPECT_EQ(static_cast<std::uint32_t>(e.value), mask);
  EXPECT_EQ(rig.fc->mode(), FlightMode::kHover);
}

TEST(LandAt, RefusedOnANavMonitorFlagAndOnLowRedundancy) {
  // NAV_MONITOR refuses LAND_AT only, SENSOR_REDUNDANCY_LOW LAUNCH and LAND_AT (fdir.md 3.6
  // and 3.7); ALTIMETER_DISAGREE is a warning and refuses neither.
  EXPECT_EQ(kLandAtBlockingFaultMask,
            kCommandBlockingFaultMask | fault_bit(msgs::FaultCode::kNavMonitor));
  EXPECT_EQ(kLandAtBlockingFaultMask & fault_bit(msgs::FaultCode::kAltimeterDisagree), 0U);
  for (const msgs::FaultCode code :
       {msgs::FaultCode::kNavMonitor, msgs::FaultCode::kSensorRedundancyLow,
        msgs::FaultCode::kAltimeterDisagree}) {
    Rig rig;
    rig.climb_and_hover();
    rig.fc->set_fault(code, true, 1.0F);
    const msgs::TelemetryEvent e = rig.send(land_at(++rig.seq, kTargetPad));
    if (code == msgs::FaultCode::kAltimeterDisagree) {
      EXPECT_EQ(e.kind, msgs::EventKind::kCmdAck);
      EXPECT_EQ(rig.fc->mode(), FlightMode::kDivert);
    } else {
      EXPECT_EQ(e.nack_reason, NackReason::kFaultActive) << msgs::to_string(code);
      EXPECT_NE(static_cast<std::uint32_t>(e.value) & fault_bit(code), 0U);
      EXPECT_EQ(rig.fc->mode(), FlightMode::kHover);
    }
  }
}

TEST(LandAt, NavNotReadyUnlessNominal) {
  for (const msgs::NavStatus st :
       {msgs::NavStatus::kAligning, msgs::NavStatus::kDegraded, msgs::NavStatus::kInvalid}) {
    Rig rig;
    rig.climb_and_hover(1.0);
    rig.fc->inject_nav_status(st);
    // UNKNOWN_PAD comes first.
    EXPECT_EQ(rig.send(land_at(++rig.seq, 9)).nack_reason, NackReason::kUnknownPad);
    EXPECT_EQ(rig.send(land_at(++rig.seq, kTargetPad)).nack_reason, NackReason::kNavNotReady)
        << msgs::to_string(st);
    EXPECT_EQ(rig.fc->mode(), FlightMode::kHover);
  }
}

TEST(LandAt, LandAtDuringTheClimbAbandonsIt) {
  Rig rig;
  rig.run_for(1.0);
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kArm)).kind, msgs::EventKind::kCmdAck);
  rig.run_for(1.0);
  // Still climbing at full speed toward 30 m. (From lower down the vehicle would be under
  // the gate's glide-slope cone and the divert would be abandoned, see below.)
  ASSERT_EQ(rig.send(launch(++rig.seq, 30.0F)).kind, msgs::EventKind::kCmdAck);
  while (rig.plant->base_height() < 18.0 && rig.t() < 30.0) {
    rig.cycle();
  }
  ASSERT_EQ(rig.fc->mode(), FlightMode::kAscent);
  ASSERT_EQ(rig.send(land_at(++rig.seq, kTargetPad)).kind, msgs::EventKind::kCmdAck);
  EXPECT_EQ(rig.fc->mode(), FlightMode::kDivert);
  while (rig.fc->mode() != FlightMode::kIdle && rig.t() < 120.0) {
    rig.cycle();
  }
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kHoverStart).empty());
  EXPECT_EQ(rig.infos(msgs::InfoCode::kTouchdown).size(), 1U);
  EXPECT_LT(std::hypot(rig.plant->position().x - 40.0, rig.plant->position().y - 30.0), 1.0);
}

// --- LAUNCH checks -------------------------------------------------------------------------

TEST(Launch, OneSlowCycleDoesNotBlockIt) {
  // A single slow cycle raises LOOP_OVERRUN (a warning, active for 1 s). It must not refuse
  // LAUNCH: in afap SIL on a shared host that is a host artifact (review M1).
  for (const double after_s : {0.0, 0.5, 0.99}) {
    Rig rig;
    rig.run_for(1.0);
    ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kArm)).kind,
              msgs::EventKind::kCmdAck);
    CycleTiming slow;
    slow.last_us = 12000;
    rig.fc->set_timing(slow);
    rig.cycle();
    rig.fc->set_timing(CycleTiming{});
    rig.run_for(after_s);
    ASSERT_TRUE(rig.fc->faults().active(msgs::FaultCode::kLoopOverrun));
    EXPECT_EQ(rig.send(launch(++rig.seq)).kind, msgs::EventKind::kCmdAck) << after_s;
    EXPECT_EQ(rig.fc->mode(), FlightMode::kAscent);
  }
}

TEST(Launch, RefusedWhileAFlightFaultIsActive) {
  // The blocking set: the abort faults, NAV_INVALID and the two abort-class disagreements
  // among them, PROPELLANT_LOW and SENSOR_REDUNDANCY_LOW (icd.md 8.1 and 9, fdir.md 3.6).
  EXPECT_NE(kAbortFaultMask & fault_bit(msgs::FaultCode::kNavInvalid), 0U);
  EXPECT_EQ(kCommandBlockingFaultMask, kAbortFaultMask |
                                           fault_bit(msgs::FaultCode::kPropellantLow) |
                                           fault_bit(msgs::FaultCode::kSensorRedundancyLow));
  for (const msgs::FaultCode code :
       {msgs::FaultCode::kLoopOverrun, msgs::FaultCode::kAltimeterInvalid,
        msgs::FaultCode::kLockstepLost, msgs::FaultCode::kAltimeterDisagree,
        msgs::FaultCode::kNavMonitor, msgs::FaultCode::kPlannerOverrun}) {
    EXPECT_EQ(kCommandBlockingFaultMask & fault_bit(code), 0U) << msgs::to_string(code);
  }
  for (const msgs::FaultCode code :
       {msgs::FaultCode::kImuInvalid, msgs::FaultCode::kGnssLost, msgs::FaultCode::kEnginePressure,
        msgs::FaultCode::kAttitudeLimit, msgs::FaultCode::kNavInvalid,
        msgs::FaultCode::kPropellantLow, msgs::FaultCode::kImuDisagree,
        msgs::FaultCode::kGnssDisagree, msgs::FaultCode::kSensorRedundancyLow,
        msgs::FaultCode::kNavMonitor}) {
    // NAV_MONITOR refuses LAND_AT only (fdir.md 3.7): LAUNCH goes.
    const bool blocks = code != msgs::FaultCode::kNavMonitor;
    Rig rig;
    rig.run_for(1.0);
    ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kArm)).kind,
              msgs::EventKind::kCmdAck);
    rig.fc->set_fault(msgs::FaultCode::kLoopOverrun, true, 0.0F);
    rig.fc->set_fault(code, true, 0.0F);
    const std::uint32_t mask = rig.fc->faults().active_mask();
    const msgs::TelemetryEvent e = rig.send(launch(++rig.seq));
    if (!blocks) {
      EXPECT_EQ(e.kind, msgs::EventKind::kCmdAck) << msgs::to_string(code);
      continue;
    }
    EXPECT_EQ(e.nack_reason, NackReason::kFaultActive) << msgs::to_string(code);
    // The value is the whole active_faults mask, warnings included.
    EXPECT_EQ(static_cast<std::uint32_t>(e.value), mask);
    EXPECT_NE(static_cast<std::uint32_t>(e.value) & fault_bit(msgs::FaultCode::kLoopOverrun), 0U);
    EXPECT_EQ(rig.fc->mode(), FlightMode::kArmed);
    rig.fc->set_fault(code, false, 0.0F);
    EXPECT_EQ(rig.send(launch(++rig.seq)).kind, msgs::EventKind::kCmdAck) << msgs::to_string(code);
  }
}

TEST(Launch, RefusedUnlessNavIsNominal) {
  for (const msgs::NavStatus st : {msgs::NavStatus::kUninitialized, msgs::NavStatus::kAligning,
                                   msgs::NavStatus::kDegraded, msgs::NavStatus::kInvalid}) {
    Rig rig;
    rig.run_for(1.0);
    ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kArm)).kind,
              msgs::EventKind::kCmdAck);
    rig.fc->inject_nav_status(st);
    EXPECT_EQ(rig.fc->telemetry().nav_status, st);
    EXPECT_EQ(rig.send(launch(++rig.seq)).nack_reason, NackReason::kNavNotReady)
        << msgs::to_string(st);
    EXPECT_EQ(rig.fc->mode(), FlightMode::kArmed);
    rig.fc->inject_nav_status(std::nullopt);
    EXPECT_EQ(rig.send(launch(++rig.seq)).kind, msgs::EventKind::kCmdAck);
  }
}

TEST(Launch, RefusedWhenThePositionEstimateIsOffEveryPad) {
  // A GNSS offset present on the pad shifts the estimate and the filter cannot see it
  // (docs/nav.md 7.4). Seen from the estimate, the vehicle is not on a pad: here the pads
  // are moved instead, which looks the same to the check.
  const double margin = testing::repo_fsw_config().divert.launch_pad_margin_m;
  for (const double offset : {3.0 + margin + 0.5, 3.0 + margin - 0.5}) {
    SiteConfig site = testing::repo_site();
    for (Pad& p : site.pads) {
      p.position_m.x += offset;
    }
    Rig rig({}, {}, site);
    rig.run_for(1.0);
    ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kArm)).kind,
              msgs::EventKind::kCmdAck);
    const msgs::TelemetryEvent e = rig.send(launch(++rig.seq));
    if (offset > 3.0 + margin) {
      EXPECT_EQ(e.nack_reason, NackReason::kNavNotReady);
      EXPECT_NEAR(e.value, offset, 0.2F);  // distance to the nearest pad centre
      EXPECT_EQ(rig.fc->mode(), FlightMode::kArmed);
    } else {
      EXPECT_EQ(e.kind, msgs::EventKind::kCmdAck);
    }
  }
}

// --- DIVERT and TERMINAL_DESCENT rules (icd.md section 9) ----------------------------------

/// Flies until `pred` holds or `max_s` passes; returns whether it held.
bool run_until(Rig& rig, const std::function<bool()>& pred, double max_s) {
  const double until = rig.t() + max_s;
  while (rig.t() < until) {
    if (pred()) {
      return true;
    }
    rig.cycle();
  }
  return pred();
}

TEST(LandAt, AStartBelowTheGlideConeIsRefusedAtTheAck) {
  // 100 m away and only 12 m above the gate: below the gate's 10 deg cone. Climbing into the
  // cone would take a long, high (above LAUNCH's ceiling) and costly path, so a first plan
  // refuses it, and the acceptance check refuses it the same way (docs/fsw/guidance.md).
  SiteConfig site = testing::repo_site();
  site.pads.push_back(Pad{3, "LOW", Vec3{100.0, 0.0, 0.0}, 3.0});
  Rig rig({}, {}, site);
  rig.climb_and_hover();
  const msgs::TelemetryEvent e = rig.send(land_at(++rig.seq, 3));
  EXPECT_EQ(e.nack_reason, NackReason::kTargetUnreachable);
  EXPECT_EQ(static_cast<int>(e.value), guidance::kPdgGlideSlope);
  EXPECT_EQ(rig.fc->mode(), FlightMode::kHover);
}

/// The repo vehicle with `propellant_kg` loaded (fsw and plant alike).
VehicleConfig with_propellant(double propellant_kg) {
  VehicleConfig v = testing::repo_vehicle();
  v.propellant_kg = propellant_kg;
  return v;
}

TEST(LandAt, PlanInfeasibleAfterTheFastCheckAbandonsAndDescendsWhereItIs) {
  // 160 kg loaded: about 909 kg at LAND_AT. The acceptance check's propellant bound (a
  // necessary condition) passes, but the full plan needs more than the final-mass floor
  // allows (docs/fsw/guidance.md).
  const VehicleConfig v = with_propellant(160.0);
  Rig rig({}, v, {}, v);
  rig.climb_and_hover();
  const Vec3 start = rig.plant->position();
  ASSERT_EQ(rig.send(land_at(++rig.seq, kTargetPad)).kind, msgs::EventKind::kCmdAck);
  ASSERT_TRUE(run_until(
      rig, [&] { return rig.fc->land_at_command().abandon != guidance::AbandonReason::kNone; },
      5.0));
  EXPECT_EQ(rig.fc->mode(), FlightMode::kDivert);  // the next cycle leaves it
  const guidance::PdgPlan* plan = rig.fc->land_at().divert().last_completed();
  ASSERT_NE(plan, nullptr);
  EXPECT_FALSE(plan->feasible);
  EXPECT_NE(plan->reasons & guidance::kPdgPropellant, 0);
  EXPECT_EQ(rig.fc->telemetry().guidance_status, msgs::GuidanceStatus::kInfeasible);
  rig.cycle();
  EXPECT_EQ(rig.fc->mode(), FlightMode::kDescent);
  const auto abandoned = rig.infos(msgs::InfoCode::kDivertAbandoned);
  ASSERT_EQ(abandoned.size(), 1U);
  EXPECT_EQ(static_cast<int>(abandoned[0].value),
            static_cast<int>(guidance::AbandonReason::kInfeasible));
  EXPECT_EQ(rig.fc->telemetry().guidance_plan_id, 0U);
  ASSERT_TRUE(run_until(rig, [&] { return rig.fc->mode() == FlightMode::kLanded; }, 60.0));
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kHardImpact).empty());
  EXPECT_LT(std::hypot(rig.plant->position().x - start.x, rig.plant->position().y - start.y), 0.5);
}

// --- Planner overrun (real-time pacing; docs/fsw/guidance.md, "Planner thread and handoff") ---

/// FAULT_RAISED events of `code`.
std::vector<msgs::TelemetryEvent> faults_raised(const Rig& rig, msgs::FaultCode code) {
  std::vector<msgs::TelemetryEvent> out;
  for (const msgs::TelemetryEvent& e : rig.events) {
    if (e.kind == msgs::EventKind::kFaultRaised && e.fault == code) {
      out.push_back(e);
    }
  }
  return out;
}

TEST(LandAt, AFirstPlanNotReadyAtItsHandoffAbandonsTheDivert) {
  Rig rig;
  rig.climb_and_hover();
  rig.fc->set_wait_for_plans(false);  // real-time pacing
  rig.fc->hold_planner_for_test(true);
  const Vec3 start = rig.plant->position();
  ASSERT_EQ(rig.send(land_at(++rig.seq, kTargetPad)).kind, msgs::EventKind::kCmdAck);
  const double posted = rig.t() - 0.01;  // the request went out in the ack's cycle
  ASSERT_TRUE(run_until(
      rig, [&] { return rig.fc->land_at_command().abandon != guidance::AbandonReason::kNone; },
      2.0));
  // Exactly at the handoff cycle, K = first_plan_handoff_cycles after the request.
  const double k_s = rig.config.divert.first_plan_handoff_cycles * 0.01;
  EXPECT_NEAR(rig.t() - 0.01 - posted, k_s, 1e-6);
  EXPECT_EQ(rig.fc->land_at_command().planner_overrun, 1);
  EXPECT_EQ(rig.fc->land_at().divert().overruns(), 1);
  EXPECT_EQ(rig.fc->land_at().divert().last_completed(), nullptr);
  rig.cycle();
  EXPECT_EQ(rig.fc->mode(), FlightMode::kDescent);
  const auto abandoned = rig.infos(msgs::InfoCode::kDivertAbandoned);
  ASSERT_EQ(abandoned.size(), 1U);
  EXPECT_EQ(static_cast<int>(abandoned[0].value),
            static_cast<int>(guidance::AbandonReason::kPlannerOverrun));
  const auto overrun = faults_raised(rig, msgs::FaultCode::kPlannerOverrun);
  ASSERT_EQ(overrun.size(), 1U);
  EXPECT_EQ(overrun[0].severity, msgs::Severity::kWarning);
  EXPECT_EQ(overrun[0].value, 1.0F);
  EXPECT_FALSE(rig.fc->faults().abort_required());
  rig.fc->hold_planner_for_test(false);
  ASSERT_TRUE(run_until(rig, [&] { return rig.fc->mode() == FlightMode::kLanded; }, 60.0));
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kHardImpact).empty());
  EXPECT_LT(std::hypot(rig.plant->position().x - start.x, rig.plant->position().y - start.y), 0.5);
  EXPECT_FALSE(rig.fc->faults().active(msgs::FaultCode::kPlannerOverrun));  // cleared after 1 s
}

TEST(LandAt, AReplanNotReadyAtItsHandoffKeepsTheActivePlan) {
  Rig rig;
  rig.climb_and_hover();
  rig.fc->set_wait_for_plans(false);  // real-time pacing; the first plan is ready (inline)
  ASSERT_EQ(rig.send(land_at(++rig.seq, kTargetPad)).kind, msgs::EventKind::kCmdAck);
  ASSERT_TRUE(run_until(rig, [&] { return rig.fc->land_at().plan_id() != 0; }, 2.0));
  const std::uint32_t first_plan = rig.fc->land_at().plan_id();
  rig.fc->hold_planner_for_test(true);
  ASSERT_TRUE(
      run_until(rig, [&] { return rig.fc->land_at_command().planner_overrun != 0; }, 5.0));
  EXPECT_EQ(rig.fc->land_at_command().planner_overrun, 2);
  EXPECT_EQ(rig.fc->land_at_command().abandon, guidance::AbandonReason::kNone);
  EXPECT_EQ(rig.fc->land_at().plan_id(), first_plan);  // kept
  rig.cycle();
  EXPECT_EQ(rig.fc->mode(), FlightMode::kDivert);
  const auto overrun = faults_raised(rig, msgs::FaultCode::kPlannerOverrun);
  ASSERT_EQ(overrun.size(), 1U);
  EXPECT_EQ(overrun[0].value, 2.0F);
  rig.fc->hold_planner_for_test(false);
  // The next re-plan, 2 s on, is taken again; the flight lands on the pad.
  ASSERT_TRUE(run_until(rig, [&] { return rig.fc->land_at().plan_id() != first_plan; }, 3.0));
  ASSERT_TRUE(run_until(rig, [&] { return rig.fc->mode() == FlightMode::kLanded; }, 60.0));
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kDivertAbandoned).empty());
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kHardImpact).empty());
  EXPECT_EQ(rig.fc->land_at().divert().overruns(), 1);
}

TEST(LandAt, ThePlanWaitIsReportedOnlyInTheCycleThatTookThePlan) {
  // As fast as possible with the planner thread: the handoff cycle waits for its plan, and the
  // executive subtracts LandAtCommand::plan_wait_ns from that cycle's time. Any other cycle
  // must report 0, or its own time would be hidden from the cycle statistics.
  Rig rig;
  ASSERT_TRUE(rig.fc->start_planner_thread());
  rig.climb_and_hover();
  rig.fc->set_wait_for_plans(true);
  rig.fc->hold_planner_for_test(true);  // the first plan does not start before its handoff
  ASSERT_EQ(rig.send(land_at(++rig.seq, kTargetPad)).kind, msgs::EventKind::kCmdAck);
  const int k = rig.config.divert.first_plan_handoff_cycles;
  for (int i = 1; i < k; ++i) {  // cycles N + 1 .. N + K - 1
    rig.cycle();
    EXPECT_EQ(rig.fc->plan_wait_ns(), 0) << "cycle N + " << i;
  }
  // Released 20 ms into the handoff cycle's wait (or after 2 s, should it come earlier).
  std::atomic<bool> at_handoff{false};
  std::thread release([&rig, &at_handoff] {
    for (int i = 0; i < 2000 && !at_handoff.load(); ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    rig.fc->hold_planner_for_test(false);
  });
  at_handoff.store(true);
  rig.cycle();  // N + K: takes the first plan
  release.join();
  ASSERT_NE(rig.fc->land_at().plan_id(), 0U);
  EXPECT_GE(rig.fc->plan_wait_ns(), 20'000'000);
  int handoffs = 1;
  int cycles = 0;
  while (rig.fc->mode() == FlightMode::kDivert && cycles < 6000) {
    const std::uint32_t plan = rig.fc->land_at().plan_id();
    const int rejected = rig.fc->land_at().divert().replans_rejected();
    rig.cycle();
    ++cycles;
    const bool took = rig.fc->land_at().plan_id() != plan ||
                      rig.fc->land_at().divert().replans_rejected() != rejected;
    handoffs += took ? 1 : 0;
    if (!took) {
      ASSERT_EQ(rig.fc->plan_wait_ns(), 0) << "a wait reported " << cycles
                                           << " cycles after the first plan, with no handoff";
    }
  }
  EXPECT_EQ(rig.fc->mode(), FlightMode::kTerminalDescent);
  EXPECT_GE(handoffs, 3);
  EXPECT_GT(cycles, 500);
  rig.fc->stop_planner_thread();
}

/// FAULT_RAISED events of `code`, with the flight mode at the time.
std::vector<FlightMode> raised_in(const Rig& rig, msgs::FaultCode code,
                                  const std::vector<FlightMode>& modes) {
  std::vector<FlightMode> out;
  for (std::size_t i = 0; i < rig.events.size(); ++i) {
    const msgs::TelemetryEvent& e = rig.events[i];
    if (e.kind == msgs::EventKind::kFaultRaised && e.fault == code) {
      out.push_back(i < modes.size() ? modes[i] : FlightMode::kIdle);
    }
  }
  return out;
}

TEST(LandAt, PropellantLowInDivertEndsItInDescent) {
  // The engine gives 25 % less thrust than fsw's model: to fly the plan it burns more than
  // the plan says (by fsw's own mass estimate, from the chamber pressure). Once the propellant left
  // falls below the divert requirement (reserve + the plan's remaining propellant + the terminal
  // descent), the fault monitor raises PROPELLANT_LOW and DIVERT ends in DESCENT (icd.md section
  // 9).
  const VehicleConfig v = with_propellant(300.0);
  VehicleConfig weak = v;
  weak.max_thrust_n *= 0.75;
  Rig rig({}, weak, {}, v);
  rig.run_for(1.0);
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kArm)).kind, msgs::EventKind::kCmdAck);
  rig.run_for(1.0);
  ASSERT_EQ(rig.send(launch(++rig.seq)).kind, msgs::EventKind::kCmdAck);
  // The weak engine climbs slowly; LAND_AT goes up 30 s after LAUNCH, still in ASCENT.
  rig.run_for(30.0);
  ASSERT_EQ(rig.fc->mode(), FlightMode::kAscent);
  ASSERT_FALSE(rig.fc->faults().active(msgs::FaultCode::kPropellantLow));
  ASSERT_EQ(rig.send(land_at(++rig.seq, kTargetPad)).kind, msgs::EventKind::kCmdAck);
  std::vector<FlightMode> modes(rig.events.size(), FlightMode::kHover);
  FlightMode before = rig.fc->mode();
  bool divert_to_descent = false;
  const double until = rig.t() + 90.0;
  while (rig.t() < until && rig.fc->mode() != FlightMode::kLanded &&
         rig.fc->mode() != FlightMode::kIdle) {
    rig.cycle();
    modes.resize(rig.events.size(), rig.fc->mode());
    divert_to_descent = divert_to_descent ||
                        (before == FlightMode::kDivert && rig.fc->mode() == FlightMode::kDescent);
    before = rig.fc->mode();
  }
  EXPECT_TRUE(divert_to_descent);
  const auto raised = raised_in(rig, msgs::FaultCode::kPropellantLow, modes);
  ASSERT_EQ(raised.size(), 1U);
  const auto descent = rig.infos(msgs::InfoCode::kPropellantDescent);
  ASSERT_EQ(descent.size(), 1U);
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kDivertAbandoned).empty());
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kHardImpact).empty());
  EXPECT_EQ(rig.infos(msgs::InfoCode::kTouchdown).size(), 1U);
  std::printf("[propellant low] propellant at DESCENT %.1f kg, landed %.1f m from TP-1\n",
              static_cast<double>(descent[0].value),
              std::hypot(rig.plant->position().x - 40.0, rig.plant->position().y - 30.0));
}

TEST(LandAt, PropellantLowAtDivertSpeedIsCoveredByTheReserve) {
  // The arrest is not in the DIVERT propellant requirement (reserve + the plan's propellant
  // left + the terminal descent from the gate, + 1 s). PROPELLANT_LOW at the divert's highest
  // speed is the worst case for it: DESCENT then arrests from there and descends where the
  // vehicle stops, instead of flying the plan's braking and the terminal descent. The fault
  // is handed to the monitor at the first cycle faster than 5 m/s with a plan, so the vehicle
  // has all its propellant; the requirement at that moment and the propellant DESCENT burns
  // from there to touchdown show what the reserve has to cover.
  Rig rig;
  double needed_less_reserve_kg = -1.0;
  double mass_at_fault_kg = 0.0;
  double speed_at_fault_mps = 0.0;
  bool arrested = false;
  const VehicleConfig& v = rig.vehicle;
  const LandRun r = fly_land_at(rig, kTargetPad, [&](Rig& g) {
    const double vh = std::hypot(g.plant->velocity().x, g.plant->velocity().y);
    double plan_left_kg = 0.0;
    if (needed_less_reserve_kg < 0.0 && g.fc->mode() == FlightMode::kDivert && vh > 5.0 &&
        g.fc->land_at().plan_propellant_left_kg(g.t(), plan_left_kg)) {
      const double flow_kg_s = g.plant->mass() / v.isp_s;  // hover flow, thrust = weight
      needed_less_reserve_kg =
          plan_left_kg + (flow_kg_s * (g.fc->land_at().terminal_duration_s() + 1.0));
      mass_at_fault_kg = g.plant->mass();
      speed_at_fault_mps = vh;
      g.fc->set_fault(msgs::FaultCode::kPropellantLow, true, 0.0F);
    }
    arrested = arrested || g.fc->arresting();
  });
  ASSERT_GT(needed_less_reserve_kg, 0.0);
  ASSERT_TRUE(r.landed);
  EXPECT_TRUE(visited(r, FlightMode::kDescent));
  EXPECT_TRUE(arrested);
  const double used_kg = mass_at_fault_kg - rig.plant->mass();
  const double from_reserve_kg = used_kg - needed_less_reserve_kg;
  std::printf("[propellant low at %.1f m/s] requirement less the reserve %.1f kg, DESCENT used "
              "%.1f kg to touchdown: %.1f kg from the %.0f kg reserve\n",
              speed_at_fault_mps, needed_less_reserve_kg, used_kg, from_reserve_kg,
              v.propellant_reserve_kg);
  // The reserve covers the arrest and the descent, with half of it to spare.
  EXPECT_LT(from_reserve_kg, 0.5 * v.propellant_reserve_kg);
}

TEST(LandAt, AHeightBiasedHighInTerminalDescentLandsOnTheStalledDescent) {
  // The stalled-descent rule in TERMINAL_DESCENT, against LAND_AT guidance's own reference
  // (which runs on below the pad): from 3 m down the estimated height reads 0.6 m high, the
  // height-based detector never sees the base below 0.15 m, and the ground stops the descent.
  // The rule confirms touchdown, in TERMINAL_DESCENT, on the pad.
  Rig rig;
  bool biased = false;
  const LandRun r = fly_land_at(rig, kTargetPad, [&](Rig& g) {
    biased = biased || (g.fc->mode() == FlightMode::kTerminalDescent &&
                        g.plant->base_height() < 3.0);
    EstimateError e;
    if (biased) {
      e.position_m.z = 0.6;
    }
    g.fc->inject_estimate_error(e);
  });
  ASSERT_TRUE(biased);
  EXPECT_TRUE(r.landed);
  EXPECT_FALSE(r.hard_impact);
  EXPECT_FALSE(visited(r, FlightMode::kAbort));
  EXPECT_LT(r.miss_m, 1.0);
  EXPECT_LT(r.touchdown_vz_mps, 0.7);
}

TEST(LandAt, PropellantLowInTerminalDescentChangesNothing) {
  // In TERMINAL_DESCENT the stage-1 requirement applies; the fault is raised and the
  // descent onto the pad goes on (icd.md section 9).
  Rig rig;
  const LandRun r = fly_land_at(rig, kTargetPad, [](Rig& g) {
    if (g.fc->mode() == FlightMode::kTerminalDescent &&
        !g.fc->faults().active(msgs::FaultCode::kPropellantLow)) {
      // Hand the monitor a terminal-descent requirement the vehicle cannot meet.
      g.fc->set_fault(msgs::FaultCode::kPropellantLow, true, 0.0F);
    }
  });
  EXPECT_TRUE(r.landed);
  EXPECT_FALSE(visited(r, FlightMode::kDescent));
  EXPECT_LT(r.miss_m, 1.0);
}

TEST(LandAt, ALateDivertThatKeepsTheReserveRaisesNoPropellantLow) {
  // The review's repro (S8): LAND_AT from the 20 m hover at 935, 930 and 925 kg (seed 3,
  // wind (2, 1) m/s). The plans end near the 875 kg floor; the terminal descent's requirement
  // falls with the profile's time to go, so the landing keeps the reserve without raising
  // PROPELLANT_LOW, and the vehicle can launch again.
  const VehicleConfig v = with_propellant(200.0);
  PlantOptions o;
  o.noise = true;
  o.seed = 3;
  o.wind_mps = Vec3{2.0, 1.0, 0.0};
  for (const double mass_kg : {935.0, 930.0, 925.0}) {
    Rig rig(o, v, {}, v);
    rig.climb_and_hover(0.0);
    ASSERT_TRUE(run_until(rig, [&] { return rig.fc->mass_kg() <= mass_kg; }, 60.0)) << mass_kg;
    ASSERT_EQ(rig.fc->mode(), FlightMode::kHover) << mass_kg;
    ASSERT_EQ(rig.send(land_at(++rig.seq, kTargetPad)).kind, msgs::EventKind::kCmdAck) << mass_kg;
    bool terminal = false;
    ASSERT_TRUE(run_until(
        rig,
        [&] {
          terminal = terminal || rig.fc->mode() == FlightMode::kTerminalDescent;
          return rig.fc->mode() == FlightMode::kIdle;
        },
        90.0))
        << mass_kg;
    const double left_kg = rig.plant->mass() - v.dry_mass_kg;
    const double miss_m =
        std::hypot(rig.plant->position().x - 40.0, rig.plant->position().y - 30.0);
    std::printf("[late divert] LAND_AT at %.0f kg: landed %.2f m from TP-1 with %.1f kg left\n",
                mass_kg, miss_m, left_kg);
    EXPECT_TRUE(terminal) << mass_kg;
    EXPECT_LT(miss_m, 1.0) << mass_kg;
    EXPECT_GT(left_kg, v.propellant_reserve_kg) << mass_kg;
    EXPECT_TRUE(rig.infos(msgs::InfoCode::kHardImpact).empty()) << mass_kg;
    EXPECT_FALSE(rig.fc->faults().active(msgs::FaultCode::kPropellantLow)) << mass_kg;
    for (const msgs::TelemetryEvent& e : rig.events) {
      EXPECT_FALSE(e.kind == msgs::EventKind::kFaultRaised &&
                   e.fault == msgs::FaultCode::kPropellantLow)
          << mass_kg;
    }
    // Nothing latched: the vehicle launches again from TP-1.
    ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kArm)).kind,
              msgs::EventKind::kCmdAck);
    rig.run_for(0.5);
    EXPECT_EQ(rig.send(launch(++rig.seq)).kind, msgs::EventKind::kCmdAck) << mass_kg;
  }
}

TEST(LandAt, NavDegradedInDivertAbandonsTheTarget) {
  Rig rig;
  rig.climb_and_hover();
  ASSERT_EQ(rig.send(land_at(++rig.seq, kTargetPad)).kind, msgs::EventKind::kCmdAck);
  rig.run_for(3.0);  // flying the plan
  ASSERT_EQ(rig.fc->mode(), FlightMode::kDivert);
  const Vec3 where = rig.plant->position();
  const double v0 = std::hypot(rig.plant->velocity().x, rig.plant->velocity().y);
  rig.fc->inject_nav_status(msgs::NavStatus::kDegraded);
  rig.cycle();
  EXPECT_EQ(rig.fc->mode(), FlightMode::kDescent);
  const auto abandoned = rig.infos(msgs::InfoCode::kDivertAbandoned);
  ASSERT_EQ(abandoned.size(), 1U);
  EXPECT_EQ(static_cast<int>(abandoned[0].value),
            static_cast<int>(guidance::AbandonReason::kNavDegraded));
  ASSERT_TRUE(run_until(rig, [&] { return rig.fc->mode() == FlightMode::kLanded; }, 60.0));
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kHardImpact).empty());
  // It was moving when it gave up: DESCENT arrests the horizontal velocity first and lands
  // where the vehicle stopped, not back at the point where it gave up (the stage-2 hover hold
  // flew back there and could touch down on the swing; docs/fsw/README.md, "Abort"). So the
  // bound is the arrest's stopping distance from the speed at the abandon: a = -gain v
  // clamped to a_max stops from v0 in (v0^2 - v1^2) / (2 a_max) + v1 / gain, v1 = a_max /
  // gain, plus about 1.5 s at v0 while the tilt reverses (the plan's tilt still drives the
  // vehicle on at the abandon, then the attitude loop's lag) and 2 m of drift in the descent:
  // 15.5 m from 5.9 m/s here. It must also not fly back toward the abandon point. The gain
  // and the limit are the shipped values (fsw.toml [abort]), not the loaded ones, so the bound
  // does not move with the parameters it tests.
  constexpr double kGainPerS = 1.0;     // arrest_gain_per_s
  constexpr double kAccelMps2 = 2.5;    // arrest_accel_limit_mps2
  const double v1 = std::min(v0, kAccelMps2 / kGainPerS);
  const double stop_m = ((v0 * v0 - v1 * v1) / (2.0 * kAccelMps2)) + (v1 / kGainPerS);
  const double moved =
      std::hypot(rig.plant->position().x - where.x, rig.plant->position().y - where.y);
  std::printf("[abandon] v0 %.2f m/s, stopping distance %.2f m, landed %.2f m from the abandon\n",
              v0, stop_m, moved);
  EXPECT_GT(v0, 1.0);
  EXPECT_LT(moved, stop_m + (1.5 * v0) + 2.0);
  EXPECT_GT(moved, 0.5 * stop_m);  // it stopped ahead, it did not fly back
  EXPECT_GT(std::hypot(rig.plant->position().x - 40.0, rig.plant->position().y - 30.0), 5.0);
}

TEST(LandAt, NavInvalidInDivertAborts) {
  Rig rig;
  rig.climb_and_hover();
  ASSERT_EQ(rig.send(land_at(++rig.seq, kTargetPad)).kind, msgs::EventKind::kCmdAck);
  rig.run_for(3.0);
  rig.fc->inject_nav_status(msgs::NavStatus::kInvalid);
  rig.cycle();
  EXPECT_EQ(rig.fc->mode(), FlightMode::kAbort);
  EXPECT_EQ(rig.fc->telemetry().guidance_plan_id, 0U);
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kDivertAbandoned).empty());
}

TEST(LandAt, NavDegradedInTerminalDescentKeepsLandingOnThePad) {
  Rig rig;
  const LandRun r = fly_land_at(rig, kTargetPad, [](Rig& g) {
    if (g.fc->mode() == FlightMode::kTerminalDescent) {
      g.fc->inject_nav_status(msgs::NavStatus::kDegraded);
    }
  });
  EXPECT_TRUE(r.landed);
  EXPECT_FALSE(visited(r, FlightMode::kDescent));
  EXPECT_LT(r.miss_m, 1.0);
}

TEST(LandAt, NavInvalidInTerminalDescentFliesTheFallbackToTouchdown) {
  // The filter's own INVALID, not an injected status: a (15, 0, 8) m receiver jump 1 s into
  // TERMINAL_DESCENT. The filter rejects the jumped fixes, resets to them after
  // gnss_reject_limit, and the altimeter refuses to confirm the reset (docs/nav.md 7.4), so
  // the filter stays INVALID. NAV_INVALID is in the abort set: TERMINAL_DESCENT -> ABORT, the
  // plan dropped, and the fallback descent on the gated backup to touchdown (icd.md 9.1).
  PlantOptions o;
  o.noise = true;
  o.seed = 3;
  o.wind_mps = Vec3{2.0, 1.0, 0.0};
  Rig rig(o);
  double terminal_since = -1.0;
  int abort_cycles = 0;
  int abort_cycles_on_filter = 0;
  Vec3 abort_start{};
  double abort_height_m = 0.0;
  msgs::TelemetryState at_abort{};
  const LandRun r = fly_land_at(rig, kTargetPad, [&](Rig& g) {
    const FlightMode m = g.fc->mode();
    if (m == FlightMode::kTerminalDescent && terminal_since < 0.0) {
      terminal_since = g.t();
    }
    if (terminal_since >= 0.0 && g.t() - terminal_since >= 1.0) {
      g.plant->set_gnss_offset(Vec3{15.0, 0.0, 8.0});
    }
    if (m == FlightMode::kAbort) {
      if (abort_cycles == 0) {
        abort_start = g.plant->position();
        abort_height_m = g.plant->base_height();
        at_abort = g.fc->telemetry();
      }
      ++abort_cycles;
      abort_cycles_on_filter += g.fc->estimator().on_backup() ? 0 : 1;
    }
  });
  print("nav invalid in terminal descent", r);
  std::printf("[nav invalid in terminal descent] abort at %.2f m base height, %d ABORT cycles, "
              "%.2f m from the abort start at touchdown\n",
              abort_height_m, abort_cycles,
              std::hypot(rig.plant->position().x - abort_start.x,
                         rig.plant->position().y - abort_start.y));
  ASSERT_GE(r.modes.size(), 3U);
  const auto td = std::find(r.modes.begin(), r.modes.end(), FlightMode::kTerminalDescent);
  ASSERT_NE(td, r.modes.end());
  ASSERT_NE(td + 1, r.modes.end());
  EXPECT_EQ(*(td + 1), FlightMode::kAbort);  // straight from TERMINAL_DESCENT
  EXPECT_FALSE(visited(r, FlightMode::kDescent));
  ASSERT_TRUE(r.landed);
  EXPECT_FALSE(r.hard_impact);
  // The abort is the filter's: INVALID after a reset, NAV_INVALID raised, no IMU loss.
  EXPECT_EQ(at_abort.nav_status, msgs::NavStatus::kInvalid);
  EXPECT_GE(at_abort.nav_resets, 1U);
  EXPECT_NE(at_abort.active_faults & fault_bit(msgs::FaultCode::kNavInvalid), 0U);
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kImuDegraded).empty());
  // The plan is dropped; the target pad is kept until the next LAUNCH.
  EXPECT_EQ(at_abort.guidance_status, msgs::GuidanceStatus::kNone);
  EXPECT_EQ(at_abort.guidance_plan_id, 0U);
  EXPECT_EQ(rig.fc->telemetry().target_pad_id, kTargetPad);
  // The fallback descent: on the backup from the first ABORT cycle to touchdown, holding the
  // horizontal position where it began, over the pad (0.70 m from it at touchdown).
  EXPECT_GT(abort_cycles, 0);
  EXPECT_EQ(abort_cycles_on_filter, 0);
  EXPECT_LT(std::hypot(rig.plant->position().x - abort_start.x,
                       rig.plant->position().y - abort_start.y),
            1.0);
  EXPECT_LT(r.miss_m, 1.0);
  const VehicleConfig& v = rig.vehicle;
  EXPECT_LT(r.touchdown_vz_mps, v.max_touchdown_speed_mps);
  EXPECT_LT(r.touchdown_lat_mps, v.max_touchdown_lateral_mps);
}

TEST(LandAt, ImuLossInDivertOrTerminalDescentAborts) {
  for (const FlightMode when : {FlightMode::kDivert, FlightMode::kTerminalDescent}) {
    Rig rig;
    rig.climb_and_hover();
    ASSERT_EQ(rig.send(land_at(++rig.seq, kTargetPad)).kind, msgs::EventKind::kCmdAck);
    ASSERT_TRUE(run_until(
        rig, [&] { return rig.fc->mode() == when && rig.fc->telemetry().guidance_plan_id != 0; },
        60.0));
    bool lost = false;
    const double until = rig.t() + 60.0;
    while (rig.t() < until && rig.fc->mode() != FlightMode::kLanded && !lost) {
      rig.frame.imu_valid = {};
      rig.cycle();
      lost = rig.fc->mode() == FlightMode::kAbort;
    }
    EXPECT_TRUE(lost) << msgs::to_string(when);
    EXPECT_EQ(rig.infos(msgs::InfoCode::kImuDegraded).size(), 1U);
    EXPECT_EQ(rig.fc->telemetry().guidance_plan_id, 0U);
    EXPECT_EQ(rig.fc->telemetry().target_pad_id, kTargetPad);
  }
}

// IMU loss 3 s into TERMINAL_DESCENT with a lateral CoM offset along body x (docs/fsw/README.md,
// "IMU loss with a lateral CoM offset"); the study behind the table there. Run with
// --gtest_also_run_disabled_tests.
TEST(LandAt, DISABLED_ImuLossCoMOffsetStudy) {
  for (const double offset_mm : {0.0, 5.0, 10.0, 15.0, 20.0}) {
    for (const std::uint64_t seed : {1U, 2U, 3U}) {
      PlantOptions o;
      o.noise = true;
      o.seed = seed;
      o.wind_mps = Vec3{2.0, 1.0, 0.0};
      o.com_offset_m = Vec3{offset_mm * 1e-3, 0.0, 0.0};
      Rig rig(o);
      double terminal_s = -1.0;
      const LandRun r = fly_land_at(rig, kTargetPad, [&terminal_s](Rig& g) {
        if (g.fc->mode() == FlightMode::kTerminalDescent && terminal_s < 0.0) {
          terminal_s = g.t();
        }
        if (terminal_s >= 0.0 && g.t() - terminal_s >= 3.0) {
          g.frame.imu_valid = {};
        }
      });
      const double miss_m =
          std::hypot(rig.plant->position().x - 40.0, rig.plant->position().y - 30.0);
      std::printf(
          "[imu loss TD+3, %2.0f mm, seed %d] LANDED %d, HARD_IMPACT %d, touchdown %.2f m/s "
          "vertical %.2f m/s lateral, %.2f m from TP-1\n",
          offset_mm, static_cast<int>(seed), r.landed ? 1 : 0, r.hard_impact ? 1 : 0,
          r.touchdown_vz_mps, r.touchdown_lat_mps, miss_m);
    }
  }
}

TEST(LandAt, ImuLossMidDivertOutcomes) {
  // The response follows icd.md section 9 (ABORT, plan dropped, the fallback descent without
  // the IMU: attitude control on the backup's IMU-free estimate, plus the held gimbal trim).
  // Without the IMU there is no measured attitude, so the descent cannot fly the tilt that
  // cancels a horizontal velocity: a loss early in DIVERT ends off the pad, the known limit
  // (docs/fsw/README.md, Limits), in a hard landing or, with a lateral speed under the
  // HARD_IMPACT limit, a soft one. The limited arrest (the hover tilt and rates, #30) brakes
  // the vehicle nearer the loss point: the -9 s and -6 s cases land hard 12 m and 4 m from
  // TP-1 (without it 47 m hard and 17 m soft), and the -3 s case lands 0.74 m from TP-1
  // (without it 1.9 m, soft). A loss in TERMINAL_DESCENT once the vehicle
  // has settled over the pad lands. Between the two, from the last second of DIVERT to about
  // 2 s into TERMINAL_DESCENT, the vehicle is still braking the divert: touchdowns there
  // measured up to 0.66 m/s lateral on the 15-state filter, around the 0.5 m/s limit, and
  // either outcome occurs, so no case is pinned there.
  // The losses are timed from the TERMINAL_DESCENT entry of the same flight without a loss
  // (test plant, seed 3, wind (2, 1) m/s), so each case stays in its phase when the divert's
  // duration changes.
  // The +3 s case depends on the plan family the divert flies. With this planner it lands
  // about 0.3 m from TP-1, but a planner that takes the later family (TERMINAL_DESCENT 0.8 s
  // later, the vehicle still braking at the loss) has been seen to end it in HARD_IMPACT. A
  // failure here with a changed touchdown lateral speed is a plan-family change before it is
  // an estimator regression: check the divert's gate arrival first.
  PlantOptions o;
  o.noise = true;
  o.seed = 3;
  o.wind_mps = Vec3{2.0, 1.0, 0.0};
  double terminal_after_s = -1.0;  // LAND_AT to TERMINAL_DESCENT without a loss
  {
    Rig rig(o);
    rig.climb_and_hover();
    ASSERT_EQ(rig.send(land_at(++rig.seq, kTargetPad)).kind, msgs::EventKind::kCmdAck);
    const double t0 = rig.t();
    ASSERT_TRUE(
        run_until(rig, [&] { return rig.fc->mode() == FlightMode::kTerminalDescent; }, 60.0));
    terminal_after_s = rig.t() - t0;
  }
  struct Expect {
    double from_terminal_s;  ///< the loss, from the TERMINAL_DESCENT entry
    FlightMode phase;        ///< the mode the loss falls in
    bool on_pad;             ///< landed (no HARD_IMPACT) within 1 m of TP-1
  };
  for (const Expect& x : {Expect{-9.0, FlightMode::kDivert, false},
                          Expect{-6.0, FlightMode::kDivert, false},
                          Expect{-3.0, FlightMode::kDivert, true},
                          Expect{3.0, FlightMode::kTerminalDescent, true},
                          Expect{5.0, FlightMode::kTerminalDescent, true}}) {
    Rig rig(o);
    rig.climb_and_hover();
    ASSERT_EQ(rig.send(land_at(++rig.seq, kTargetPad)).kind, msgs::EventKind::kCmdAck);
    rig.run_for(terminal_after_s + x.from_terminal_s);
    ASSERT_EQ(rig.fc->mode(), x.phase) << x.from_terminal_s;
    const bool outcome_known = run_until(
        rig,
        [&] {
          rig.frame.imu_valid = {};
          return rig.fc->mode() == FlightMode::kLanded || rig.fc->mode() == FlightMode::kIdle ||
                 !rig.infos(msgs::InfoCode::kHardImpact).empty();
        },
        120.0);
    ASSERT_TRUE(outcome_known) << x.from_terminal_s;
    const bool hard = !rig.infos(msgs::InfoCode::kHardImpact).empty();
    const double miss_m =
        std::hypot(rig.plant->position().x - 40.0, rig.plant->position().y - 30.0);
    const std::string_view phase = msgs::to_string(x.phase);
    std::printf("[imu loss] TERMINAL_DESCENT %+.0f s (LAND_AT + %.1f s, in %.*s): %s, %.2f m "
                "from TP-1, touchdown %.2f m/s lateral\n",
                x.from_terminal_s, terminal_after_s + x.from_terminal_s,
                static_cast<int>(phase.size()), phase.data(), hard ? "HARD_IMPACT" : "LANDED",
                miss_m, rig.plant->touchdown_lateral());
    EXPECT_EQ(!hard && miss_m < 1.0, x.on_pad) << x.from_terminal_s;
  }
}

}  // namespace
}  // namespace hoverslam
