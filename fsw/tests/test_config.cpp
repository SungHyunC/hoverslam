#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <optional>
#include <regex>
#include <sstream>
#include <string>
#include <utility>

#include <gtest/gtest.h>

#include "hoverslam/config.hpp"
#include "support/repo_config.hpp"
#include <unistd.h>

namespace hoverslam {
namespace {

std::string read_file(const std::string& path) {
  std::ifstream in(path);
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

/// Writes `text` to a temporary file and returns its path.
std::string write_temp(const std::string& name, const std::string& text) {
  const std::filesystem::path p = std::filesystem::temp_directory_path() /
                                  ("hs_fsw_" + std::to_string(::getpid()) + "_" + name);
  std::ofstream(p) << text;
  return p.string();
}

TEST(VehicleConfig, LoadsSharedFile) {
  VehicleConfig v;
  v.dry_mass_kg = 0.0;
  const auto error = load_vehicle_config(testing::repo_path("config/vehicle.toml"), v);
  ASSERT_FALSE(error.has_value()) << *error;
  EXPECT_EQ(v.name, "hopper-1");
  EXPECT_DOUBLE_EQ(v.dry_mass_kg, 800.0);
  EXPECT_DOUBLE_EQ(v.wet_mass_kg(), 1200.0);
  EXPECT_DOUBLE_EQ(v.max_thrust_n, 20000.0);
  EXPECT_DOUBLE_EQ(v.gimbal_point_body_m.z, -2.5);
  EXPECT_DOUBLE_EQ(v.gnss_position_sigma_m.z, 1.0);
  EXPECT_DOUBLE_EQ(v.altimeter_mount_body_m.z, -3.0);
  EXPECT_DOUBLE_EQ(v.altimeter_rate_hz, 100.0);
  EXPECT_DOUBLE_EQ(v.altimeter_max_incidence_rad, 0.5235987755982988);
  EXPECT_DOUBLE_EQ(v.altimeter_dropout_probability, 0.0);
  EXPECT_DOUBLE_EQ(v.max_touchdown_speed_mps, 2.0);
  EXPECT_EQ(v.leg_count, 4);
  EXPECT_DOUBLE_EQ(v.first_leg_azimuth_rad, 0.7853981633974483);
}

TEST(VehicleConfig, InertiaInterpolatesInMass) {
  const VehicleConfig v;
  EXPECT_DOUBLE_EQ(v.inertia_at(800.0).x, 2472.0);
  EXPECT_DOUBLE_EQ(v.inertia_at(1200.0).x, 3708.0);
  EXPECT_DOUBLE_EQ(v.inertia_at(1000.0).z, 180.0);
  EXPECT_DOUBLE_EQ(v.inertia_at(5000.0).x, 3708.0);  // clamped
}

TEST(VehicleConfig, RejectsUnknownKey) {
  const std::string text =
      read_file(testing::repo_path("config/vehicle.toml")) + "\n[extra]\nsurprise = 1\n";
  VehicleConfig v;
  const auto error = load_vehicle_config(write_temp("unknown.toml", text), v);
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("unknown key 'extra'"), std::string::npos) << *error;
}

TEST(VehicleConfig, RejectsUnknownNestedKey) {
  std::string text = read_file(testing::repo_path("config/vehicle.toml"));
  text = std::regex_replace(text, std::regex("sigma_pa = "), "sigma_pa_typo = ");
  VehicleConfig v;
  const auto error = load_vehicle_config(write_temp("nested.toml", text), v);
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("sensors.chamber_pressure.sigma_pa"), std::string::npos) << *error;
}

TEST(VehicleConfig, RejectsMissingKeyAndBadValues) {
  const std::string base = read_file(testing::repo_path("config/vehicle.toml"));
  VehicleConfig v;
  auto error = load_vehicle_config(
      write_temp("missing.toml", std::regex_replace(base, std::regex("isp_s = 250.0"), "")), v);
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("'engine.isp_s' is missing"), std::string::npos) << *error;

  error = load_vehicle_config(
      write_temp("type.toml",
                 std::regex_replace(base, std::regex("isp_s = 250.0"), "isp_s = \"fast\"")),
      v);
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("must be a number"), std::string::npos) << *error;

  error = load_vehicle_config(
      write_temp("range.toml",
                 std::regex_replace(base, std::regex("throttle_min = 0.4"), "throttle_min = 1.5")),
      v);
  ASSERT_TRUE(error.has_value());

  error = load_vehicle_config(
      write_temp("schema.toml",
                 std::regex_replace(base, std::regex("schema_version = 4"), "schema_version = 2")),
      v);
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("unsupported vehicle.schema_version 2 (this build reads 4)"),
            std::string::npos)
      << *error;
  EXPECT_NE(error->find("moved from the scenario's [contact] to [geometry]"), std::string::npos)
      << *error;

  error = load_vehicle_config(
      write_temp("vec.toml",
                 std::regex_replace(base, std::regex("antenna_body_m = \\[\\[0.0, 0.0, 2.8\\]"),
                                    "antenna_body_m = [[0.0, 2.8]")),
      v);
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("array of 3"), std::string::npos) << *error;
}

TEST(VehicleConfig, RejectsBadLegLayout) {
  const std::string base = read_file(testing::repo_path("config/vehicle.toml"));
  VehicleConfig v;
  for (const auto& [from, to] : {
           std::pair<std::string, std::string>{"leg_count = 4 ", "leg_count = 2 "},
           {"leg_count = 4 ", "leg_count = 9 "},
           {"leg_count = 4 ", "leg_count = 4.0 "},
           {"first_leg_azimuth_rad = 0.7853981633974483", "first_leg_azimuth_rad = nan"},
       }) {
    const std::string text = std::regex_replace(base, std::regex(from), to);
    ASSERT_NE(text, base) << from;
    const auto error = load_vehicle_config(write_temp("legs.toml", text), v);
    ASSERT_TRUE(error.has_value()) << to;
    EXPECT_NE(error->find("geometry."), std::string::npos) << *error;
  }
}

TEST(VehicleConfig, RejectsBadAltimeterSpecs) {
  const std::string base = read_file(testing::repo_path("config/vehicle.toml"));
  VehicleConfig v;
  for (const auto& [from, to] : {
           std::pair<std::string, std::string>{"rate_hz = 100.0  ", "rate_hz = 30.0   "},
           {"rate_hz = 100.0  ", "rate_hz = 200.0  "},
           {"max_incidence_rad = 0.5235987755982988", "max_incidence_rad = 1.6"},
           {"dropout_probability = 0.0", "dropout_probability = 1.5"},
       }) {
    const std::string text = std::regex_replace(base, std::regex(from), to);
    ASSERT_NE(text, base) << from;
    EXPECT_TRUE(load_vehicle_config(write_temp("alt.toml", text), v).has_value()) << to;
  }
  const std::string ok =
      std::regex_replace(base, std::regex("rate_hz = 100.0  "), "rate_hz = 25.0   ");
  const auto error = load_vehicle_config(write_temp("alt_ok.toml", ok), v);
  EXPECT_FALSE(error.has_value()) << *error;
  EXPECT_DOUBLE_EQ(v.altimeter_rate_hz, 25.0);
}

TEST(SiteConfig, LoadsSharedFile) {
  SiteConfig s;
  const auto error = load_site_config(testing::repo_path("config/site.toml"), s);
  ASSERT_FALSE(error.has_value()) << *error;
  EXPECT_EQ(s.name, "range-a");
  EXPECT_EQ(s.launch_pad_id, 1);
  ASSERT_EQ(s.pads.size(), 2U);
  const Pad* target = s.pad(2);
  ASSERT_NE(target, nullptr);
  EXPECT_EQ(target->name, "TP-1");
  EXPECT_DOUBLE_EQ(target->position_m.x, 40.0);
  EXPECT_DOUBLE_EQ(target->position_m.y, 30.0);
  EXPECT_DOUBLE_EQ(target->landing_zone_radius_m, 3.0);
  EXPECT_EQ(s.pad(3), nullptr);
}

TEST(SiteConfig, RejectsWhatHsSiteRejects) {
  const std::string base = read_file(testing::repo_path("config/site.toml"));
  SiteConfig s;
  const auto rejects = [&](const std::string& from, const std::string& to,
                           const std::string& message) {
    const std::string text = std::regex_replace(base, std::regex(from), to);
    ASSERT_NE(text, base) << from;
    const auto error = load_site_config(write_temp("site.toml", text), s);
    ASSERT_TRUE(error.has_value()) << to;
    EXPECT_NE(error->find(message), std::string::npos) << *error;
  };
  rejects("launch_pad_id = 1 ", "launch_pad_id = 3 ", "names no [[pad]]");
  rejects("id = 2\n", "id = 1\n", "duplicate pad id 1");
  rejects("id = 2\n", "id = 0\n", "out of range");
  rejects(R"("TP-1")", R"("LP-1")", "duplicate pad name");
  rejects(R"(\[40.0, 30.0, 0.0\])", "[4.0, 3.0, 0.0]", "overlap");
  rejects(R"(\[40.0, 30.0, 0.0\])", "[40.0, 30.0, 1.0]", "must be 0");
  rejects(R"(\[40.0, 30.0, 0.0\])", "[4000.0, 30.0, 0.0]", "within +/-1000 m");
  rejects("landing_zone_radius_m = 3.0         #", "landing_zone_radius_m = 0.0 #", "(0, 50]");
  rejects("schema_version = 1 ", "schema_version = 2 ", "out of range");
  rejects(R"(\[\[pad\]\]\nid = 2)", "[[pad]]\nheight = 1\nid = 2", "unknown key 'pad[1].height'");
  rejects(R"(\[site\])", "[site]\nextra = 1", "unknown key 'site.extra'");
}

TEST(SiteConfig, NameRuleMatchesHsSite) {
  EXPECT_TRUE(valid_site_name("TP-1"));
  EXPECT_TRUE(valid_site_name(" a "));
  EXPECT_TRUE(valid_site_name(std::string(kMaxSiteNameLength, 'x')));
  EXPECT_FALSE(valid_site_name(std::string(kMaxSiteNameLength + 1, 'x')));
  for (const char* bad : {"", "   ", "\t", "a\nb", "caf\xc3\xa9", "pad\xc2\xa0"}) {
    EXPECT_FALSE(valid_site_name(bad)) << bad;
  }
  const std::string base = read_file(testing::repo_path("config/site.toml"));
  SiteConfig s;
  const auto error = load_site_config(
      write_temp("blank.toml", std::regex_replace(base, std::regex("\"TP-1\""), "\"  \"")), s);
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("printable ASCII"), std::string::npos) << *error;
}

TEST(NavConfig, LoadsSharedFileAndMatchesDefaults) {
  NavConfig n;
  n.fusion.lag_frames = 0;
  const auto error = load_nav_config(testing::repo_path("config/nav.toml"), n);
  ASSERT_FALSE(error.has_value()) << *error;
  const NavConfig defaults;
  EXPECT_EQ(n.fusion.lag_frames, defaults.fusion.lag_frames);
  EXPECT_DOUBLE_EQ(n.fusion.max_gnss_latency_s, defaults.fusion.max_gnss_latency_s);
  EXPECT_DOUBLE_EQ(n.alignment.tilt_sigma_rad, defaults.alignment.tilt_sigma_rad);
  EXPECT_DOUBLE_EQ(n.gating.zupt_chi2, defaults.gating.zupt_chi2);
  EXPECT_EQ(n.zupt.window_frames, defaults.zupt.window_frames);
  EXPECT_DOUBLE_EQ(n.zupt.max_speed_mps, defaults.zupt.max_speed_mps);
  EXPECT_EQ(n.recovery.confirm_fixes, defaults.recovery.confirm_fixes);
  EXPECT_EQ(n.recovery.altimeter_reject_limit, defaults.recovery.altimeter_reject_limit);
  EXPECT_DOUBLE_EQ(n.recovery.reset_attitude_sigma_rad, defaults.recovery.reset_attitude_sigma_rad);
  EXPECT_DOUBLE_EQ(n.alignment.position_sigma_m.z, 0.05);
  EXPECT_DOUBLE_EQ(n.alignment.gnss_bias_sigma_m.x, defaults.alignment.gnss_bias_sigma_m.x);
  EXPECT_DOUBLE_EQ(n.alignment.gnss_bias_sigma_m.z, defaults.alignment.gnss_bias_sigma_m.z);
  EXPECT_DOUBLE_EQ(n.alignment.altimeter_bias_sigma_m, defaults.alignment.altimeter_bias_sigma_m);
  EXPECT_DOUBLE_EQ(n.process.gnss_bias_random_walk_m_rts,
                   defaults.process.gnss_bias_random_walk_m_rts);
  EXPECT_DOUBLE_EQ(n.process.altimeter_bias_random_walk_m_rts,
                   defaults.process.altimeter_bias_random_walk_m_rts);
}

// fsw implements measurement management (docs/nav.md section 12): it loads
// management.enabled = true. The shipped nav.toml keeps it off.
TEST(NavConfig, AcceptsManagementEnabled) {
  const std::string base = read_file(testing::repo_path("config/nav.toml"));
  NavConfig shipped;
  ASSERT_FALSE(load_nav_config(testing::repo_path("config/nav.toml"), shipped).has_value());
  EXPECT_FALSE(shipped.management.enabled);
  const std::string text = std::regex_replace(base, std::regex("enabled = false"), "enabled = true");
  ASSERT_NE(text, base);
  NavConfig n;
  const auto error = load_nav_config(write_temp("nav.toml", text), n);
  ASSERT_FALSE(error.has_value()) << *error;
  EXPECT_TRUE(n.management.enabled);
}

TEST(NavConfig, RejectsWhatHsNavcfgRejects) {
  const std::string base = read_file(testing::repo_path("config/nav.toml"));
  const auto rejects = [&](const std::string& from, const std::string& to,
                           const std::string& message) {
    const std::string text = std::regex_replace(base, std::regex(from), to);
    ASSERT_NE(text, base) << from;
    NavConfig n;
    const auto error = load_nav_config(write_temp("nav.toml", text), n);
    ASSERT_TRUE(error.has_value()) << to;
    EXPECT_NE(error->find(message), std::string::npos) << *error;
  };
  rejects("lag_frames = 7 ", "lag_frames = 6 ", "max_gnss_latency_s");
  rejects("max_gnss_latency_s = 0.06 ", "max_gnss_latency_s = 0.060001 ", "max_gnss_latency_s");
  rejects("lag_frames = 7 ", "lag_frames = 7.0 ", "must be an integer");
  rejects(R"(\[zupt\])", "[zupt]\nextra = 1", "unknown key 'zupt.extra'");
  rejects("confirm_fixes = 3 ", "", "'recovery.confirm_fixes' is missing");
  rejects("altimeter_reject_limit = 20 ", "altimeter_reject_limit = 0 ", "out of range");
  rejects("altimeter_reject_limit = 20 ", "", "'recovery.altimeter_reject_limit' is missing");
  rejects("sigma_mps = 0.01 ", "sigma_mps = 0.0 ", "out of range");
  rejects("tilt_sigma_rad = 5.0e-4", "tilt_sigma_rad = 0.0", "out of range");
  rejects("max_tilt_rad = 0.5235987755982988", "max_tilt_rad = 1.6", "out of range");
  rejects("initial_yaw_rad = 0.0 ", "initial_yaw_rad = 4.0 ", "out of range");
  rejects("schema_version = 3 ", "schema_version = 2 ", "out of range");
  rejects("schema_version = 3 ", "schema_version = 4 ", "out of range");
  rejects("enabled = false", "enabled = 1", "must be a boolean");
  rejects("threshold_m = 0.25 ", "threshold_m = 0.0 ", "out of range");
  rejects("isolate_fixes = 3 ", "isolate_fixes = 1001 ", "out of range");
  rejects(R"(\[monitor\])", "[monitor]\nextra = 1", "unknown key 'monitor.extra'");
  rejects("tie_break_separation = 0.25 ", "tie_break_separation = 1.5 ", "out of range");
  rejects("set_change_misalignment_rad = 0.002 ", "set_change_misalignment_rad = -0.002 ",
          "out of range");
  rejects(R"(set_change_sigma_m = \[0.1, 0.1, 0.2\])", "set_change_sigma_m = [0.1, -0.1, 0.2]",
          "in range");
  rejects("altimeter_bias_sigma_m = 0.02 ", "", "'alignment.altimeter_bias_sigma_m' is missing");
  rejects(R"(gnss_bias_sigma_m = \[0.3, 0.3, 0.5\])", "gnss_bias_sigma_m = [0.3, 0.0, 0.5]",
          "in range");
  rejects("altimeter_bias_sigma_m = 0.02 ", "altimeter_bias_sigma_m = -0.02 ", "out of range");
  rejects("gnss_bias_random_walk_m_rts = 0.025 ", "gnss_bias_random_walk_m_rts = -0.025 ",
          "out of range");
  rejects("altimeter_bias_random_walk_m_rts = 0.003 ", "altimeter_bias_random_walk_m_rts = nan ",
          "out of range");
  {
    // A bias random walk of 0 makes the bias a random constant: accepted.
    std::string zero = std::regex_replace(base, std::regex("gnss_bias_random_walk_m_rts = 0.025 "),
                                          "gnss_bias_random_walk_m_rts = 0.0 ");
    zero = std::regex_replace(zero, std::regex("altimeter_bias_random_walk_m_rts = 0.003 "),
                              "altimeter_bias_random_walk_m_rts = 0.0 ");
    NavConfig z;
    const auto zero_error = load_nav_config(write_temp("nav_zero.toml", zero), z);
    EXPECT_FALSE(zero_error.has_value()) << *zero_error;
    EXPECT_EQ(z.process.gnss_bias_random_walk_m_rts, 0.0);
    EXPECT_EQ(z.process.altimeter_bias_random_walk_m_rts, 0.0);
  }
  // Section 9.2: both durations at most 3600 s, checked before seconds_to_us converts them.
  rejects("gnss_outage_degraded_s = 1.0 ", "gnss_outage_degraded_s = 3600.000001 ",
          "'fusion.gnss_outage_degraded_s' out of range");
  rejects("gnss_outage_degraded_s = 1.0 ", "gnss_outage_degraded_s = 1e300 ",
          "'fusion.gnss_outage_degraded_s' out of range");
  rejects("max_gnss_latency_s = 0.06 ", "max_gnss_latency_s = 3600.000001 ",
          "'fusion.max_gnss_latency_s' out of range");
  rejects("max_gnss_latency_s = 0.06 ", "max_gnss_latency_s = 1e300 ",
          "'fusion.max_gnss_latency_s' out of range");
  // Exactly (lag_frames - 1) x 10 ms after rounding to whole microseconds is accepted.
  NavConfig n;
  const std::string ok = std::regex_replace(base, std::regex("max_gnss_latency_s = 0.06 "),
                                            "max_gnss_latency_s = 0.0600004 ");
  const auto error = load_nav_config(write_temp("nav_ok.toml", ok), n);
  EXPECT_FALSE(error.has_value()) << *error;
  const std::string hour = std::regex_replace(base, std::regex("gnss_outage_degraded_s = 1.0 "),
                                              "gnss_outage_degraded_s = 3600.0 ");
  const auto at_bound = load_nav_config(write_temp("nav_hour.toml", hour), n);
  EXPECT_FALSE(at_bound.has_value()) << *at_bound;
  EXPECT_EQ(n.fusion.gnss_outage_degraded_s, 3600.0);
  // An integer literal in a float key is the nearest double, beyond 2^53 too, as Python and Rust
  // read it.
  const std::string big = std::regex_replace(
      base, std::regex("max_specific_force_error_mps2 = 0.05 "),
      "max_specific_force_error_mps2 = 9223372036854775807 ");
  ASSERT_NE(big, base);
  const auto integer = load_nav_config(write_temp("nav_int.toml", big), n);
  EXPECT_FALSE(integer.has_value()) << *integer;
  EXPECT_EQ(n.zupt.max_specific_force_error_mps2, 9223372036854775808.0);
}

TEST(NavConfig, SecondsToUsRoundsAndSaturates) {
  EXPECT_EQ(seconds_to_us(0.0600004), 60000);
  EXPECT_EQ(seconds_to_us(2.5), 2500000);
  EXPECT_EQ(seconds_to_us(-2.5), -2500000);
  EXPECT_EQ(seconds_to_us(3600.0), 3600000000);
  // Out of the std::int64_t range: saturated, never the undefined conversion.
  constexpr std::int64_t kMax = std::numeric_limits<std::int64_t>::max();
  constexpr std::int64_t kMin = std::numeric_limits<std::int64_t>::min();
  EXPECT_EQ(seconds_to_us(1e13), kMax);  // 1e19 us
  EXPECT_EQ(seconds_to_us(1e300), kMax);
  EXPECT_EQ(seconds_to_us(std::numeric_limits<double>::infinity()), kMax);
  EXPECT_EQ(seconds_to_us(-1e300), kMin);
  EXPECT_EQ(seconds_to_us(std::numeric_limits<double>::quiet_NaN()), 0);
}

TEST(VehicleConfig, ReportsParseErrorsAndMissingFiles) {
  VehicleConfig v;
  EXPECT_TRUE(load_vehicle_config("/nonexistent/vehicle.toml", v).has_value());
  const auto error = load_vehicle_config(write_temp("syntax.toml", "[mass\n"), v);
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("line"), std::string::npos) << *error;
}

TEST(FswConfig, LoadsRepoTuning) {
  FswConfig c;
  c.vertical.kp_per_s2 = 0.0;
  const auto error = load_fsw_config(testing::repo_path("fsw/config/fsw.toml"), c);
  ASSERT_FALSE(error.has_value()) << *error;
  EXPECT_GT(c.vertical.kp_per_s2, 0.0);
  EXPECT_DOUBLE_EQ(c.executive.cycle_budget_s, 0.010);
  EXPECT_EQ(c.touchdown.confirm_cycles, 5);
}

TEST(FswConfig, DefaultsMatchTheShippedFile) {
  // The struct defaults document the shipped tuning; keep them in sync.
  const FswConfig file = testing::repo_fsw_config();
  const FswConfig defaults;
  EXPECT_DOUBLE_EQ(file.attitude.kp_per_s2, defaults.attitude.kp_per_s2);
  EXPECT_DOUBLE_EQ(file.vertical.ki_per_s3, defaults.vertical.ki_per_s3);
  EXPECT_DOUBLE_EQ(file.horizontal.kd_per_s, defaults.horizontal.kd_per_s);
  EXPECT_DOUBLE_EQ(file.guidance.descent_speed_mps, defaults.guidance.descent_speed_mps);
  EXPECT_DOUBLE_EQ(file.faults.max_tilt_rad, defaults.faults.max_tilt_rad);
  EXPECT_DOUBLE_EQ(file.estimator.accel_gate_mps2, defaults.estimator.accel_gate_mps2);
  EXPECT_DOUBLE_EQ(file.divert.gate_height_m, defaults.divert.gate_height_m);
  EXPECT_DOUBLE_EQ(file.divert.gate_radius_m, defaults.divert.gate_radius_m);
  EXPECT_DOUBLE_EQ(file.divert.gate_speed_mps, defaults.divert.gate_speed_mps);
  EXPECT_DOUBLE_EQ(file.divert.gate_timeout_s, defaults.divert.gate_timeout_s);
  EXPECT_DOUBLE_EQ(file.divert.plan_throttle_min, defaults.divert.plan_throttle_min);
  EXPECT_DOUBLE_EQ(file.divert.plan_throttle_max, defaults.divert.plan_throttle_max);
  EXPECT_DOUBLE_EQ(file.divert.plan_max_tilt_rad, defaults.divert.plan_max_tilt_rad);
  EXPECT_DOUBLE_EQ(file.divert.glide_slope_rad, defaults.divert.glide_slope_rad);
  EXPECT_DOUBLE_EQ(file.divert.max_lateral_jerk_mps3, defaults.divert.max_lateral_jerk_mps3);
  EXPECT_DOUBLE_EQ(file.divert.thrust_lead_s, defaults.divert.thrust_lead_s);
  EXPECT_DOUBLE_EQ(file.divert.tracker_max_tilt_rad, defaults.divert.tracker_max_tilt_rad);
  EXPECT_EQ(file.divert.first_plan_handoff_cycles, defaults.divert.first_plan_handoff_cycles);
  EXPECT_EQ(file.divert.replan_handoff_cycles, defaults.divert.replan_handoff_cycles);
  EXPECT_EQ(file.divert.planner_stack_kib, defaults.divert.planner_stack_kib);
  EXPECT_EQ(file.divert.planner_nice, defaults.divert.planner_nice);
  EXPECT_DOUBLE_EQ(file.divert.replan_period_s, defaults.divert.replan_period_s);
  EXPECT_DOUBLE_EQ(file.divert.launch_pad_margin_m, defaults.divert.launch_pad_margin_m);
  EXPECT_DOUBLE_EQ(file.estimator.gnss_gate_chi2, defaults.estimator.gnss_gate_chi2);
  EXPECT_DOUBLE_EQ(file.estimator.altimeter_gate_chi2, defaults.estimator.altimeter_gate_chi2);
  EXPECT_EQ(file.legs.debounce_cycles, defaults.legs.debounce_cycles);
  EXPECT_DOUBLE_EQ(file.legs.stuck_closed_height_m, defaults.legs.stuck_closed_height_m);
  EXPECT_DOUBLE_EQ(file.legs.stuck_closed_after_liftoff_s,
                   defaults.legs.stuck_closed_after_liftoff_s);
  EXPECT_EQ(file.legs.legs_required, defaults.legs.legs_required);
  EXPECT_DOUBLE_EQ(file.legs.touchdown_disagree_s, defaults.legs.touchdown_disagree_s);
}

TEST(FswConfig, RejectsAStage3KeyOutOfRange) {
  // The stage-3 sections are declared before any code reads them (docs/fdir.md section 10);
  // they are still validated strictly.
  const std::string base = read_file(testing::repo_path("fsw/config/fsw.toml"));
  FswConfig c;
  const auto error = load_fsw_config(
      write_temp("fsw_legs.toml",
                 std::regex_replace(base, std::regex("legs_required = 2"), "legs_required = 0")),
      c);
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("legs_required"), std::string::npos) << *error;
}

TEST(FswConfig, RejectsAnEmptyPlanThrottleBand) {
  const std::string base = read_file(testing::repo_path("fsw/config/fsw.toml"));
  FswConfig c;
  const auto error = load_fsw_config(
      write_temp("fsw_band.toml", std::regex_replace(base, std::regex("plan_throttle_min = 0.42"),
                                                     "plan_throttle_min = 0.9")),
      c);
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("plan_throttle_min"), std::string::npos) << *error;
}

TEST(FswConfig, DivertCrossChecks) {
  const std::string base = read_file(testing::repo_path("fsw/config/fsw.toml"));
  struct Bad {
    const char* from;
    const char* to;
    const char* says;
  };
  // Tilt order: plan < tracker < ATTITUDE_LIMIT (faults.max_tilt_rad 0.35); each plan handoff
  // late enough for the plan's work bound at kPlannerUnitBoundUs (at least 25 and 7 cycles).
  for (const Bad& b :
       {Bad{"tracker_max_tilt_rad = 0.28", "tracker_max_tilt_rad = 0.36", "ATTITUDE_LIMIT"},
        Bad{"tracker_max_tilt_rad = 0.28", "tracker_max_tilt_rad = 0.17", "plan_max_tilt_rad"},
        Bad{"first_plan_handoff_cycles = 25", "first_plan_handoff_cycles = 24",
            "handoff_cycles"},
        Bad{"replan_handoff_cycles = 10 ", "replan_handoff_cycles = 6 ", "handoff_cycles"}}) {
    FswConfig c;
    const std::string text = std::regex_replace(base, std::regex(b.from), b.to);
    ASSERT_NE(text, base) << b.from;
    const auto error = load_fsw_config(write_temp("fsw_divert_check.toml", text), c);
    ASSERT_TRUE(error.has_value()) << b.to;
    EXPECT_NE(error->find(b.says), std::string::npos) << *error;
  }
  FswConfig ok;
  ASSERT_FALSE(load_fsw_config(testing::repo_path("fsw/config/fsw.toml"), ok).has_value());
  EXPECT_GE(ok.divert.first_plan_handoff_cycles * ok.executive.cycle_budget_s,
            kFirstPlanMaxUnits * kPlannerUnitBoundUs * 1e-6);
  EXPECT_GE(ok.divert.replan_handoff_cycles * ok.executive.cycle_budget_s,
            kReplanMaxUnits * kPlannerUnitBoundUs * 1e-6);
}

TEST(FswConfig, AbortAndStallCrossChecks) {
  const std::string base = read_file(testing::repo_path("fsw/config/fsw.toml"));
  struct Bad {
    const char* from;
    const char* to;
    const char* says;
  };
  // The arrest's exit below its entry; its tilt at least the hover hold's and below
  // ATTITUDE_LIMIT; its descent speed between the touchdown speed and the mode speeds; the
  // stall height above the touchdown height.
  for (const Bad& b :
       {Bad{"arrest_exit_speed_mps = 0.2 ", "arrest_exit_speed_mps = 0.5 ", "arrest_exit_speed_mps"},
        Bad{"arrest_max_tilt_rad = 0.28", "arrest_max_tilt_rad = 0.35", "ATTITUDE_LIMIT"},
        Bad{"arrest_max_tilt_rad = 0.28", "arrest_max_tilt_rad = 0.1", "max_tilt_cmd_rad"},
        Bad{"arrest_descent_speed_mps = 1.0 ", "arrest_descent_speed_mps = 0.4 ",
            "arrest_descent_speed_mps"},
        Bad{"arrest_descent_speed_mps = 1.0 ", "arrest_descent_speed_mps = 2.5 ",
            "arrest_descent_speed_mps"},
        Bad{"stall_height_m = 1.5 ", "stall_height_m = 0.1 ", "stall_height_m"},
        Bad{"arrest_accel_limit_mps2 = 2.5 ", "arrest_accel_limit_mps2 = 9.0 ",
            "arrest_accel_limit_mps2"},
        Bad{"stall_time_s = 1.0 ", "stall_time_s = 0.0 ", "stall_time_s"}}) {
    FswConfig c;
    const std::string text = std::regex_replace(base, std::regex(b.from), b.to);
    ASSERT_NE(text, base) << b.from;
    const auto error = load_fsw_config(write_temp("fsw_abort_check.toml", text), c);
    ASSERT_TRUE(error.has_value()) << b.to;
    EXPECT_NE(error->find(b.says), std::string::npos) << *error;
  }
  // The shipped file is the defaults of AbortConfig and TouchdownConfig.
  FswConfig ok;
  ASSERT_FALSE(load_fsw_config(testing::repo_path("fsw/config/fsw.toml"), ok).has_value());
  const AbortConfig a;
  EXPECT_EQ(ok.abort.arrest_enter_speed_mps, a.arrest_enter_speed_mps);
  EXPECT_EQ(ok.abort.arrest_exit_speed_mps, a.arrest_exit_speed_mps);
  EXPECT_EQ(ok.abort.arrest_timeout_s, a.arrest_timeout_s);
  EXPECT_EQ(ok.abort.arrest_gain_per_s, a.arrest_gain_per_s);
  EXPECT_EQ(ok.abort.arrest_accel_limit_mps2, a.arrest_accel_limit_mps2);
  EXPECT_EQ(ok.abort.arrest_max_tilt_rad, a.arrest_max_tilt_rad);
  EXPECT_EQ(ok.abort.arrest_descent_speed_mps, a.arrest_descent_speed_mps);
  EXPECT_EQ(ok.abort.arrest_descent_accel_mps2, a.arrest_descent_accel_mps2);
  const TouchdownConfig t;
  EXPECT_EQ(ok.touchdown.stall_height_m, t.stall_height_m);
  EXPECT_EQ(ok.touchdown.stall_ref_below_m, t.stall_ref_below_m);
  EXPECT_EQ(ok.touchdown.stall_time_s, t.stall_time_s);
  EXPECT_EQ(ok.touchdown.stall_thrust_margin, t.stall_thrust_margin);
  // The stall rule's thrust margin against the vehicle (check_fsw_against_vehicle): it must
  // rule out a stall in the air, margin x g0 x stall_time_s > 2 x speed_mps (0.059 > 0.050).
  const VehicleConfig v = testing::repo_vehicle();
  EXPECT_FALSE(check_fsw_against_vehicle(ok, v).has_value());
  FswConfig thin = ok;
  thin.touchdown.stall_thrust_margin = 0.05;
  ASSERT_TRUE(check_fsw_against_vehicle(thin, v).has_value());
  EXPECT_NE(check_fsw_against_vehicle(thin, v)->find("stall_thrust_margin"), std::string::npos);
  thin = ok;
  thin.touchdown.stall_time_s = 0.8;  // the same margin over a shorter hold
  EXPECT_TRUE(check_fsw_against_vehicle(thin, v).has_value());
}

TEST(FswConfig, ThePlanThrustBandMustFitTheEngine) {
  const VehicleConfig v = testing::repo_vehicle();
  FswConfig c = testing::repo_fsw_config();
  EXPECT_FALSE(check_fsw_against_vehicle(c, v).has_value());
  c.divert.plan_throttle_min = 0.38;  // below the engine's 0.40
  ASSERT_TRUE(check_fsw_against_vehicle(c, v).has_value());
  EXPECT_NE(check_fsw_against_vehicle(c, v)->find("throttle range"), std::string::npos);
  c = testing::repo_fsw_config();
  VehicleConfig small = v;
  small.throttle_max = 0.8;  // below the plan's 0.85
  EXPECT_TRUE(check_fsw_against_vehicle(c, small).has_value());
}

TEST(FswConfig, TheTrimStaysWithinTheGimbalAndBelowTheCrossover) {
  // kp 6, kd 4.5: crossover 4.68 rad/s, so the observer may be at most 1.17 rad/s.
  FswConfig ok = testing::repo_fsw_config();
  EXPECT_NEAR(attitude_crossover_radps(ok.attitude), 4.68, 0.01);
  const std::string base = read_file(testing::repo_path("fsw/config/fsw.toml"));
  for (const char* to : {"trim_observer_radps = 1.5 ", "trim_observer_radps = 3.0 "}) {
    FswConfig c;
    const std::string text = std::regex_replace(base, std::regex("trim_observer_radps = 1.0 "), to);
    ASSERT_NE(text, base);
    const auto error = load_fsw_config(write_temp("fsw_trim.toml", text), c);
    ASSERT_TRUE(error.has_value()) << to;
    EXPECT_NE(error->find("trim_observer_radps"), std::string::npos) << *error;
  }
  // Half the 0.122 rad gimbal limit: 0.061 rad.
  const VehicleConfig v = testing::repo_vehicle();
  EXPECT_FALSE(check_fsw_against_vehicle(ok, v).has_value());
  ok.attitude.trim_limit_rad = 0.07;
  ASSERT_TRUE(check_fsw_against_vehicle(ok, v).has_value());
  EXPECT_NE(check_fsw_against_vehicle(ok, v)->find("trim_limit_rad"), std::string::npos);
}

TEST(FswConfig, RejectsUnknownAndMissingKeys) {
  const std::string base = read_file(testing::repo_path("fsw/config/fsw.toml"));
  FswConfig c;
  auto error = load_fsw_config(
      write_temp("fsw_unknown.toml", std::regex_replace(base, std::regex("\\[vertical\\]"),
                                                        "[vertical]\nkq_per_s2 = 1.0")),
      c);
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("vertical.kq_per_s2"), std::string::npos) << *error;
  error =
      load_fsw_config(write_temp("fsw_missing.toml",
                                 std::regex_replace(base, std::regex("confirm_cycles = 5"), "")),
                      c);
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("touchdown.confirm_cycles"), std::string::npos) << *error;
  error = load_fsw_config(
      write_temp("fsw_int.toml", std::regex_replace(base, std::regex("confirm_cycles = 5"),
                                                    "confirm_cycles = 5.5")),
      c);
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("must be an integer"), std::string::npos) << *error;
}

}  // namespace
}  // namespace hoverslam
