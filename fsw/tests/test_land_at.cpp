// LAND_AT end to end: the complete flight computer (estimator, modes, LAND_AT guidance,
// control, FDIR) against the test plant. The command checks of docs/icd.md section 8.1 in
// their order, the DIVERT and TERMINAL_DESCENT rules of section 9 (nav status injected until
// the stage-2 filter reports one), the abandon path, the telemetry and GuidancePlan contents,
// and the landing accuracy quoted in docs/fsw/guidance.md.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <memory>
#include <optional>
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
  std::unique_ptr<CascadedEstimator> est;
  std::unique_ptr<FlightComputer> fc;
  msgs::SensorFrame frame{};
  std::vector<msgs::TelemetryEvent> events;
  std::uint32_t seq = 0;

  explicit Rig(const PlantOptions& options = {}, std::optional<VehicleConfig> plant_vehicle = {},
               std::optional<SiteConfig> custom_site = {}) {
    if (custom_site.has_value()) {
      site = *custom_site;
    }
    plant = std::make_unique<Plant>(plant_vehicle.value_or(vehicle), options);
    est = std::make_unique<CascadedEstimator>(vehicle, config.estimator);
    const std::vector<SequenceEntry> none;
    fc = std::make_unique<FlightComputer>(vehicle, config, *est, none, site);
    frame = plant->sense();
  }

  double t() const { return plant->time_s(); }

  void cycle() {
    const msgs::ActuatorCommand cmd = fc->step(frame, plant->meta());
    while (const std::optional<msgs::TelemetryEvent> e = fc->events().pop()) {
      events.push_back(*e);
    }
    plant->advance(cmd);
    frame = plant->sense();
  }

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
  std::vector<double> step_us;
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
    if (mode == FlightMode::kLanded && !r.landed) {
      r.landed = true;
      r.total_s = rig.t() - t0;
      r.propellant_kg = start_mass - rig.plant->mass();
      if (pad != nullptr) {
        r.miss_m = std::hypot(rig.plant->position().x - pad->position_m.x,
                              rig.plant->position().y - pad->position_m.y);
      }
    }
    rig.plant->advance(cmd);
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
      "max tilt %.1f deg, step p50 %.0f us p99 %.0f us max %.0f us\n",
      name, r.landed ? 1 : 0, r.miss_m, r.gate_miss_m, r.touchdown_vz_mps, r.touchdown_lat_mps,
      r.propellant_kg, r.first_plan_s, r.hold_drift_m, r.divert_s, r.total_s,
      r.max_tilt_rad * 180.0 / M_PI, percentile(r.step_us, 0.5), percentile(r.step_us, 0.99),
      percentile(r.step_us, 1.0));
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
  EXPECT_LT(r.first_plan_s, 0.5);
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

/// A constant GNSS position bias is invisible to the filter (docs/nav.md 7.4): guidance puts
/// the estimate on the pad, so the vehicle lands off the pad by the bias. Two bounds, as in
/// docs/fsw/guidance.md: the guidance-relative miss (truth plus bias, minus the pad) is
/// guidance's own error and is bounded tightly; the truth miss is bounded with margin over
/// the SIL seeds (largest 0.87 m with the sim's 0.3 m per axis bias dispersion).
TEST(LandAt, GnssBiasMovesTheTouchdownAndNothingElse) {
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
    const LandRun r = fly_land_at(rig, kTargetPad);
    ASSERT_TRUE(r.landed);
    const Vec3 p = rig.plant->position();
    const double guidance_miss = std::hypot(p.x + biases[i].x - 40.0, p.y + biases[i].y - 30.0);
    const double bias_h = std::hypot(biases[i].x, biases[i].y);
    std::printf("[gnss bias %.2f m] truth miss %.2f m, guidance-relative miss %.2f m\n", bias_h,
                r.miss_m, guidance_miss);
    EXPECT_LT(guidance_miss, 0.3);
    EXPECT_LT(r.miss_m, 1.2);
    EXPECT_NEAR(r.miss_m, bias_h, 0.3);  // the truth miss is the bias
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
  while (rig.fc->telemetry().guidance_plan_id == 0 && rig.t() < 60.0) {
    rig.cycle();
  }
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
  const std::uint32_t mask = rig.fc->faults().active_mask();
  ASSERT_NE(mask, 0U);
  const msgs::TelemetryEvent e = rig.send(land_at(++rig.seq, 9));
  EXPECT_EQ(e.nack_reason, NackReason::kFaultActive);
  EXPECT_EQ(static_cast<std::uint32_t>(e.value), mask);
  EXPECT_EQ(rig.fc->mode(), FlightMode::kHover);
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

TEST(Launch, RefusedWhileAFaultIsActive) {
  Rig rig;
  rig.run_for(1.0);
  ASSERT_EQ(rig.send(command(++rig.seq, msgs::CommandOpcode::kArm)).kind, msgs::EventKind::kCmdAck);
  rig.fc->set_fault(msgs::FaultCode::kLoopOverrun, true, 0.0F);
  const msgs::TelemetryEvent e = rig.send(launch(++rig.seq));
  EXPECT_EQ(e.nack_reason, NackReason::kFaultActive);
  EXPECT_EQ(static_cast<std::uint32_t>(e.value), rig.fc->faults().active_mask());
  EXPECT_EQ(rig.fc->mode(), FlightMode::kArmed);
  rig.fc->set_fault(msgs::FaultCode::kLoopOverrun, false, 0.0F);
  EXPECT_EQ(rig.send(launch(++rig.seq)).kind, msgs::EventKind::kCmdAck);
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

TEST(LandAt, PlanInfeasibleAfterTheFastCheckAbandonsAndDescendsWhereItIs) {
  // 100 m away and only 12 m above the gate: the necessary checks pass (range, time,
  // propellant), but the vehicle is below the gate's glide-slope cone, so the full plan is
  // infeasible (docs/fsw/guidance.md).
  SiteConfig site = testing::repo_site();
  site.pads.push_back(Pad{3, "LOW", Vec3{100.0, 0.0, 0.0}, 3.0});
  Rig rig({}, {}, site);
  rig.climb_and_hover();
  const Vec3 start = rig.plant->position();
  ASSERT_EQ(rig.send(land_at(++rig.seq, 3)).kind, msgs::EventKind::kCmdAck);
  ASSERT_TRUE(run_until(
      rig, [&] { return rig.fc->land_at_command().abandon != guidance::AbandonReason::kNone; },
      5.0));
  EXPECT_EQ(rig.fc->mode(), FlightMode::kDivert);  // the next cycle leaves it
  const guidance::PdgPlan* plan = rig.fc->land_at().divert().last_completed();
  ASSERT_NE(plan, nullptr);
  EXPECT_FALSE(plan->feasible);
  EXPECT_NE(plan->reasons & guidance::kPdgGlideSlope, 0);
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

TEST(LandAt, NavDegradedInDivertAbandonsTheTarget) {
  Rig rig;
  rig.climb_and_hover();
  ASSERT_EQ(rig.send(land_at(++rig.seq, kTargetPad)).kind, msgs::EventKind::kCmdAck);
  rig.run_for(3.0);  // flying the plan
  ASSERT_EQ(rig.fc->mode(), FlightMode::kDivert);
  const Vec3 where = rig.plant->position();
  rig.fc->inject_nav_status(msgs::NavStatus::kDegraded);
  rig.cycle();
  EXPECT_EQ(rig.fc->mode(), FlightMode::kDescent);
  const auto abandoned = rig.infos(msgs::InfoCode::kDivertAbandoned);
  ASSERT_EQ(abandoned.size(), 1U);
  EXPECT_EQ(static_cast<int>(abandoned[0].value),
            static_cast<int>(guidance::AbandonReason::kNavDegraded));
  ASSERT_TRUE(run_until(rig, [&] { return rig.fc->mode() == FlightMode::kLanded; }, 60.0));
  EXPECT_TRUE(rig.infos(msgs::InfoCode::kHardImpact).empty());
  // It was moving when it gave up: it stops and lands near where that happened.
  EXPECT_LT(std::hypot(rig.plant->position().x - where.x, rig.plant->position().y - where.y), 15.0);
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
      rig.frame.imu_valid = false;
      rig.cycle();
      lost = rig.fc->mode() == FlightMode::kAbort;
    }
    EXPECT_TRUE(lost) << msgs::to_string(when);
    EXPECT_EQ(rig.infos(msgs::InfoCode::kImuDegraded).size(), 1U);
    EXPECT_EQ(rig.fc->telemetry().guidance_plan_id, 0U);
    EXPECT_EQ(rig.fc->telemetry().target_pad_id, kTargetPad);
  }
}

}  // namespace
}  // namespace hoverslam
