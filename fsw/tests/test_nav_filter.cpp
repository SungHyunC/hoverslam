// The navigation filter (docs/nav.md) against its reference vector and unit checks of the
// filter, the replay file formats and hs-fsw-nav-replay.

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include <unistd.h>

#include "hoverslam/config.hpp"
#include "hoverslam/exit_code.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/nav/nav_filter.hpp"
#include "hoverslam/nav/replay_files.hpp"
#include "hoverslam/nav/replay_tool.hpp"
#include "support/json.hpp"

namespace hoverslam {
namespace {

using msgs::NavStatus;
using nav::Counter;
using test::Json;

std::string repo_path(std::string_view relative) {
  return std::string(HS_REPO_ROOT) + "/" + std::string(relative);
}

std::string read_text(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

std::array<double, 3> vec3(const Json& j) {
  return {j[0].as_double(), j[1].as_double(), j[2].as_double()};
}

nav::Params params_from_json(const Json& j) {
  nav::Params p;
  p.g0_mps2 = j["g0_mps2"].as_double();
  p.com_height_above_base_m = j["com_height_above_base_m"].as_double();
  p.gyro_noise_density_radps_rthz = j["gyro_noise_density_radps_rthz"].as_double();
  p.gyro_bias_instability_radps = j["gyro_bias_instability_radps"].as_double();
  p.accel_noise_density_mps2_rthz = j["accel_noise_density_mps2_rthz"].as_double();
  p.accel_bias_instability_mps2 = j["accel_bias_instability_mps2"].as_double();
  p.gnss_position_sigma_m = vec3(j["gnss_position_sigma_m"]);
  p.gnss_velocity_sigma_mps = j["gnss_velocity_sigma_mps"].as_double();
  p.gnss_antenna_body_m = vec3(j["gnss_antenna_body_m"]);
  p.altimeter_max_range_m = j["altimeter_max_range_m"].as_double();
  p.altimeter_sigma_m = j["altimeter_sigma_m"].as_double();
  p.altimeter_mount_body_m = vec3(j["altimeter_mount_body_m"]);
  p.launch_pad_position_m = vec3(j["launch_pad_position_m"]);
  p.alignment_frames = j["alignment_frames"].as_int();
  p.initial_yaw_rad = j["initial_yaw_rad"].as_double();
  p.position_sigma_m = vec3(j["position_sigma_m"]);
  p.velocity_sigma_mps = j["velocity_sigma_mps"].as_double();
  p.tilt_sigma_rad = j["tilt_sigma_rad"].as_double();
  p.yaw_sigma_rad = j["yaw_sigma_rad"].as_double();
  p.accel_bias_random_walk_mps2_rts = j["accel_bias_random_walk_mps2_rts"].as_double();
  p.gyro_bias_random_walk_radps_rts = j["gyro_bias_random_walk_radps_rts"].as_double();
  p.lag_frames = j["lag_frames"].as_int();
  p.max_gnss_latency_s = j["max_gnss_latency_s"].as_double();
  p.gnss_outage_degraded_s = j["gnss_outage_degraded_s"].as_double();
  p.gnss_position_chi2 = j["gnss_position_chi2"].as_double();
  p.gnss_velocity_chi2 = j["gnss_velocity_chi2"].as_double();
  p.altimeter_chi2 = j["altimeter_chi2"].as_double();
  p.zupt_chi2 = j["zupt_chi2"].as_double();
  p.altimeter_min_range_m = j["altimeter_min_range_m"].as_double();
  p.altimeter_max_tilt_rad = j["altimeter_max_tilt_rad"].as_double();
  p.zupt_window_frames = j["zupt_window_frames"].as_int();
  p.zupt_max_specific_force_error_mps2 = j["zupt_max_specific_force_error_mps2"].as_double();
  p.zupt_max_rate_radps = j["zupt_max_rate_radps"].as_double();
  p.zupt_max_base_height_m = j["zupt_max_base_height_m"].as_double();
  p.zupt_max_speed_mps = j["zupt_max_speed_mps"].as_double();
  p.zupt_sigma_mps = j["zupt_sigma_mps"].as_double();
  p.gnss_reject_limit = j["gnss_reject_limit"].as_int();
  p.altimeter_reject_limit = j["altimeter_reject_limit"].as_int();
  p.confirm_fixes = j["confirm_fixes"].as_int();
  p.max_imu_hold_frames = j["max_imu_hold_frames"].as_int();
  p.reset_attitude_sigma_rad = j["reset_attitude_sigma_rad"].as_double();
  return p;
}

nav::Frame frame_from_json(const Json& j) {
  nav::Frame f;
  f.tick = j["tick"].as_u64();
  f.met_us = j["met_us"].as_u64();
  f.imu_specific_force_mps2 = vec3(j["imu_specific_force_mps2"]);
  f.imu_angular_rate_radps = vec3(j["imu_angular_rate_radps"]);
  f.imu_valid = j["imu_valid"].as_bool();
  f.gnss_position_m = vec3(j["gnss_position_m"]);
  f.gnss_velocity_mps = vec3(j["gnss_velocity_mps"]);
  f.gnss_valid = j["gnss_valid"].as_bool();
  f.gnss_fix_count = static_cast<std::uint32_t>(j["gnss_fix_count"].as_u64());
  f.gnss_time_met_us = j["gnss_time_met_us"].as_u64();
  f.altimeter_range_m = j["altimeter_range_m"].as_double();
  f.altimeter_valid = j["altimeter_valid"].as_bool();
  f.altimeter_count = static_cast<std::uint32_t>(j["altimeter_count"].as_u64());
  f.altimeter_time_met_us = j["altimeter_time_met_us"].as_u64();
  return f;
}

/// Error-state index of the sigma that scales nominal-state element i (section 8.3).
std::size_t sigma_index(std::size_t i) {
  return i < 6 ? i : i - 1;  // p, v: 0-5; b_a, b_g (10-15): 9-14
}

/// Section 8.3: equal values agree (infinities included) and a NaN never agrees (another NaN
/// included). Otherwise the values agree if |a - b| <= tol * scale, and only if the scale is
/// finite: with an infinite or NaN scale, only equal values agree.
bool agrees(double a, double b, double tol, double scale) {
  if (a == b) {
    return true;
  }
  return std::isfinite(scale) && std::abs(a - b) <= tol * scale;
}

/// |a - b| / scale for the agreement statistics: 0 for equal values, infinite where agrees()
/// can only accept equal values (a NaN, a scale that is not finite and positive).
double normalized(double a, double b, double scale) {
  if (a == b) {
    return 0.0;
  }
  const double diff = std::abs(a - b);
  if (std::isnan(diff) || !std::isfinite(scale) || !(scale > 0.0)) {
    return std::numeric_limits<double>::infinity();
  }
  return diff / scale;
}

/// Largest normalized differences over a run (section 8.3): |a - b| divided by the
/// tolerance's scale, so a value <= the tolerance passes.
struct Agreement {
  double state = 0.0;
  double quaternion = 0.0;
  double covariance = 0.0;
  std::string worst;
};

/// Compares one record with the expected one per section 8.3; returns failures as text.
std::string compare(const nav::Record& a, const Json& b, double state_tol, double quat_tol,
                    double cov_tol, Agreement& agreement) {
  std::ostringstream fail;
  if (a.tick != b["tick"].as_u64()) {
    fail << " tick";
  }
  if (a.met_us != b["met_us"].as_u64()) {
    fail << " met_us";
  }
  if (static_cast<std::uint64_t>(a.status) != b["nav_status"].as_u64()) {
    fail << " nav_status " << static_cast<int>(a.status) << " != " << b["nav_status"].as_u64();
  }
  if (a.fused_met_us != b["fused_met_us"].as_u64()) {
    fail << " fused_met_us " << a.fused_met_us << " != " << b["fused_met_us"].as_u64();
  }
  for (std::size_t i = 0; i < nav::kCounters; ++i) {
    if (a.counts.at(i) != b["counts"][i].as_u64()) {
      fail << " counts[" << i << "] " << a.counts.at(i) << " != " << b["counts"][i].as_u64();
    }
  }
  const Json& cov = b["covariance"];
  std::array<double, nav::kErrorStates> diag{};
  {
    std::size_t n = 0;
    for (std::size_t i = 0; i < nav::kErrorStates; ++i) {
      diag.at(i) = cov[n].as_double();
      n += nav::kErrorStates - i;
    }
  }
  const auto state = a.state.vector();
  for (std::size_t i = 0; i < nav::kNominalStates; ++i) {
    const double bi = b["state"][i].as_double();
    if (i >= 6 && i < 10) {
      const double r = normalized(state.at(i), bi, 1.0);
      if (r > agreement.quaternion) {
        agreement.quaternion = r;
      }
      if (!agrees(state.at(i), bi, quat_tol, 1.0)) {
        fail << " q[" << i - 6 << "] " << state.at(i) << " vs " << bi;
      }
      continue;
    }
    const double scale = std::abs(bi) + std::sqrt(diag.at(sigma_index(i)));
    const double r = normalized(state.at(i), bi, scale);
    if (r > agreement.state) {
      agreement.state = r;
      agreement.worst = "state[" + std::to_string(i) + "] at tick " + std::to_string(a.tick);
    }
    if (!agrees(state.at(i), bi, state_tol, scale)) {
      fail << " state[" << i << "] " << state.at(i) << " vs " << bi;
    }
  }
  const auto upper = nav::upper_triangle(a.covariance);
  std::size_t n = 0;
  for (std::size_t i = 0; i < nav::kErrorStates; ++i) {
    for (std::size_t j = i; j < nav::kErrorStates; ++j) {
      const double bij = cov[n].as_double();
      const double scale = std::sqrt(diag.at(i) * diag.at(j));
      const double r = normalized(upper.at(n), bij, scale);
      if (r > agreement.covariance) {
        agreement.covariance = r;
      }
      if (!agrees(upper.at(n), bij, cov_tol, scale)) {
        fail << " P[" << i << "][" << j << "] " << upper.at(n) << " vs " << bij;
      }
      ++n;
    }
  }
  // The output covariance is symmetric (sym() after every step).
  for (std::size_t i = 0; i < nav::kErrorStates; ++i) {
    for (std::size_t j = 0; j < i; ++j) {
      if (a.covariance(i, j) != a.covariance(j, i)) {
        fail << " asymmetric P[" << i << "][" << j << "]";
      }
    }
  }
  return fail.str();
}

class NavReference : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    vector_ = std::make_unique<Json>(
        Json::parse(read_text(repo_path("interface/nav/reference_vector.json"))));
  }
  static void TearDownTestSuite() { vector_.reset(); }
  static const Json& vec() { return *vector_; }

 private:
  static std::unique_ptr<Json> vector_;
};
std::unique_ptr<Json> NavReference::vector_;

// The comparison rules of docs/nav.md section 8.3 that the reference test applies.
TEST(NavAgreement, FollowsSection83) {
  constexpr double kInf = std::numeric_limits<double>::infinity();
  constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(agrees(1.0, 1.0 + 1e-10, 1e-9, 1.0));
  EXPECT_FALSE(agrees(1.0, 1.0 + 1e-8, 1e-9, 1.0));
  // Equal values agree, infinities included; a NaN never agrees, another NaN included.
  EXPECT_TRUE(agrees(kInf, kInf, 1e-9, kInf));
  EXPECT_TRUE(agrees(0.0, -0.0, 1e-9, 0.0));
  EXPECT_FALSE(agrees(kInf, -kInf, 1e-9, 1.0));
  EXPECT_FALSE(agrees(kNan, kNan, 1e-9, 1.0));
  EXPECT_FALSE(agrees(1.0, kNan, 1e-9, 1.0));
  // A scale that is not finite accepts only equal values.
  EXPECT_FALSE(agrees(1.0, 2.0, 1e-9, kInf));
  EXPECT_FALSE(agrees(1.0, 2.0, 1e-9, kNan));
  EXPECT_TRUE(agrees(2.0, 2.0, 1e-9, kNan));
  EXPECT_EQ(normalized(3.0, 3.0, kNan), 0.0);
  EXPECT_EQ(normalized(1.0, 2.0, kInf), kInf);
  EXPECT_EQ(normalized(1.0, 1.5, 0.5), 1.0);
}

// docs/nav.md section 11.1: every frame of the reference vector agrees per section 8.3.
TEST_F(NavReference, EveryFrameAgreesWithTheReference) {
  const Json& v = vec();
  ASSERT_EQ(v["format"].as_string(), "hoverslam-nav-reference");
  ASSERT_EQ(v["version"].as_int(), 1);
  const double state_tol = v["tolerance"]["state_relative"].as_double();
  const double quat_tol = v["tolerance"]["quaternion_absolute"].as_double();
  const double cov_tol = v["tolerance"]["covariance_relative"].as_double();
  const nav::Params params = params_from_json(v["params"]);
  const auto filter = std::make_unique<nav::NavFilter>(params);
  const Json& frames = v["frames"];
  const Json& expected = v["expected"];
  ASSERT_EQ(frames.size(), expected.size());
  ASSERT_EQ(frames.size(), 1049U);
  Agreement agreement;
  std::size_t failures = 0;
  std::array<bool, 5> statuses{};
  for (std::size_t i = 0; i < frames.size(); ++i) {
    const nav::Record& r = filter->step(frame_from_json(frames[i]));
    statuses.at(static_cast<std::size_t>(r.status)) = true;
    const std::string fail = compare(r, expected[i], state_tol, quat_tol, cov_tol, agreement);
    if (!fail.empty()) {
      ++failures;
      ADD_FAILURE() << "frame " << i << " (tick " << r.tick << "):" << fail;
      if (failures >= 5) {
        break;
      }
    }
  }
  EXPECT_EQ(failures, 0U);
  // The vector exercises every status (section 11.1).
  for (const bool seen : statuses) {
    EXPECT_TRUE(seen);
  }
  const nav::Counts want{45, 16, 56, 2, 602, 134, 4, 2, 19, 51, 16};
  EXPECT_EQ(filter->record().counts, want);
  std::cout << "[ nav     ] largest normalized difference: state " << agreement.state << " ("
            << agreement.worst << "), quaternion " << agreement.quaternion << ", covariance "
            << agreement.covariance << " (tolerance " << state_tol << ")\n";
  RecordProperty("max_state_relative", std::to_string(agreement.state));
  RecordProperty("max_quaternion_absolute", std::to_string(agreement.quaternion));
  RecordProperty("max_covariance_relative", std::to_string(agreement.covariance));
}

// Replaying the same frames gives bit-identical records: the filter is deterministic and
// keeps no state outside the object.
TEST_F(NavReference, TwoRunsAreBitIdentical) {
  const Json& v = vec();
  const nav::Params params = params_from_json(v["params"]);
  const auto a = std::make_unique<nav::NavFilter>(params);
  const auto b = std::make_unique<nav::NavFilter>(params);
  const Json& frames = v["frames"];
  for (std::size_t i = 0; i < frames.size(); ++i) {
    const nav::Frame f = frame_from_json(frames[i]);
    const auto ra = nav::encode_record(a->step(f));
    const auto rb = nav::encode_record(b->step(f));
    ASSERT_EQ(ra, rb) << "frame " << i;
  }
}

// --- Unit checks with the repository configuration ------------------------------------------

struct Configs {
  VehicleConfig vehicle;
  SiteConfig site;
  NavConfig nav;
  nav::Params params;
};

Configs load_configs() {
  Configs c;
  EXPECT_FALSE(load_vehicle_config(repo_path("config/vehicle.toml"), c.vehicle).has_value());
  EXPECT_FALSE(load_site_config(repo_path("config/site.toml"), c.site).has_value());
  EXPECT_FALSE(load_nav_config(repo_path("config/nav.toml"), c.nav).has_value());
  EXPECT_FALSE(nav::make_params(c.vehicle, c.site, c.nav, c.params).has_value());
  return c;
}

/// A frame of a vehicle at rest on the launch pad at `met_us`.
nav::Frame resting(const nav::Params& p, std::uint64_t met_us) {
  nav::Frame f;
  f.tick = met_us / 1000;
  f.met_us = met_us;
  f.imu_valid = true;
  f.imu_specific_force_mps2 = {0.0, 0.0, p.g0_mps2};
  f.imu_angular_rate_radps = {0.0, 0.0, 0.0};
  return f;
}

TEST(NavFilter, ParamsComeFromTheThreeConfigFiles) {
  const Configs c = load_configs();
  EXPECT_EQ(c.params.g0_mps2, c.vehicle.g0_mps2);
  EXPECT_EQ(c.params.lag_frames, c.nav.fusion.lag_frames);
  EXPECT_EQ(c.params.alignment_frames, c.nav.alignment.frames);
  EXPECT_EQ(c.params.launch_pad_position_m, c.site.pad(c.site.launch_pad_id)->position_m.to_array());
  EXPECT_EQ(c.params.gnss_antenna_body_m, c.vehicle.gnss_antenna_body_m.to_array());
  EXPECT_EQ(c.params.max_imu_hold_frames, c.nav.recovery.max_imu_hold_frames);

  SiteConfig no_pad = c.site;
  no_pad.launch_pad_id = 200;
  nav::Params p;
  EXPECT_TRUE(nav::make_params(c.vehicle, no_pad, c.nav, p).has_value());
}

TEST(NavFilter, AlignsOnThePadAndReportsStatus) {
  const Configs c = load_configs();
  nav::NavFilter filter(c.params);
  EXPECT_EQ(filter.status(), NavStatus::kUninitialized);
  std::uint64_t t = 0;
  // An unusable sample before the first usable one: still UNINITIALIZED.
  nav::Frame bad = resting(c.params, t);
  bad.imu_valid = false;
  EXPECT_EQ(filter.step(bad).status, NavStatus::kUninitialized);
  const auto frames = static_cast<std::uint64_t>(c.params.alignment_frames);
  for (std::uint64_t n = 1; n < frames; ++n) {
    t = n * 10'000;
    const nav::Record& r = filter.step(resting(c.params, t));
    EXPECT_EQ(r.status, NavStatus::kAligning);
    EXPECT_EQ(r.fused_met_us, 0U);
    EXPECT_EQ(r.state.p, (nav::Vector<3>{0.0, 0.0, 0.0}));
  }
  t = frames * 10'000;
  const nav::Record& r = filter.step(resting(c.params, t));
  ASSERT_EQ(r.status, NavStatus::kNominal);
  EXPECT_EQ(r.fused_met_us, t);
  // Level, at the pad with the CoM above the base, yaw from the configuration.
  EXPECT_NEAR(r.state.p[2], c.params.com_height_above_base_m, 1e-12);
  EXPECT_NEAR(r.state.q[0], 1.0, 1e-12);
  EXPECT_DOUBLE_EQ(r.covariance(0, 0), c.params.position_sigma_m[0] * c.params.position_sigma_m[0]);
  EXPECT_DOUBLE_EQ(r.covariance(8, 8), c.params.yaw_sigma_rad * c.params.yaw_sigma_rad);

  // Without GNSS the status degrades after gnss_outage_degraded_s.
  const auto degraded_us = static_cast<std::uint64_t>(seconds_to_us(c.params.gnss_outage_degraded_s));
  const std::uint64_t t_init = t;
  while (t < t_init + degraded_us) {
    t += 10'000;
    EXPECT_EQ(filter.step(resting(c.params, t)).status, NavStatus::kNominal) << t;
  }
  t += 10'000;
  EXPECT_EQ(filter.step(resting(c.params, t)).status, NavStatus::kDegraded);
  // On the pad the ZUPT holds the velocity: accepted, never rejected.
  const nav::Counts& n = filter.record().counts;
  EXPECT_GT(n.at(static_cast<std::size_t>(Counter::kZuptAccepted)), 50U);
  EXPECT_EQ(n.at(static_cast<std::size_t>(Counter::kZuptRejected)), 0U);
  EXPECT_LT(std::abs(filter.record().state.v[2]), 1e-6);
}

TEST(NavFilter, IgnoresFramesThatAreNotNewer) {
  const Configs c = load_configs();
  nav::NavFilter filter(c.params);
  std::uint64_t t = 0;
  for (int n = 0; n < 150; ++n) {
    t = static_cast<std::uint64_t>(n) * 10'000;
    (void)filter.step(resting(c.params, t));
  }
  const nav::Record before = filter.record();
  nav::Frame stale = resting(c.params, t);  // same met_us
  stale.tick = 99'999;
  stale.imu_valid = false;
  const nav::Record& r = filter.step(stale);
  EXPECT_EQ(r.tick, 99'999U);
  EXPECT_EQ(r.met_us, t);
  EXPECT_EQ(r.status, before.status);
  EXPECT_EQ(r.state.vector(), before.state.vector());
  EXPECT_EQ(r.covariance, before.covariance);
  EXPECT_EQ(filter.imu_hold(), 0U);  // the ignored frame's IMU flag changed nothing
}

TEST(NavFilter, HeldImuMakesTheFilterInvalid) {
  const Configs c = load_configs();
  nav::NavFilter filter(c.params);
  std::uint64_t t = 0;
  for (int n = 0; n < 150; ++n) {
    t = static_cast<std::uint64_t>(n) * 10'000;
    (void)filter.step(resting(c.params, t));
  }
  ASSERT_EQ(filter.status(), NavStatus::kNominal);
  const auto hold = static_cast<std::uint32_t>(c.params.max_imu_hold_frames);
  for (std::uint32_t n = 1; n <= hold; ++n) {
    t += 10'000;
    nav::Frame f = resting(c.params, t);
    f.imu_valid = false;
    f.imu_specific_force_mps2 = {std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0};
    const nav::Record& r = filter.step(f);
    EXPECT_EQ(filter.imu_hold(), n);
    EXPECT_EQ(r.status, n < hold ? NavStatus::kNominal : NavStatus::kInvalid) << n;
    // The held sample is the last usable one, never the invalid values.
    EXPECT_TRUE(std::isfinite(r.state.p[0]));
  }
}

TEST(NavFilter, LateAndReplacedMeasurementsAreCounted) {
  const Configs c = load_configs();
  nav::NavFilter filter(c.params);
  std::uint64_t t = 0;
  for (int n = 0; n < 120; ++n) {
    t = static_cast<std::uint64_t>(n) * 10'000;
    (void)filter.step(resting(c.params, t));
  }
  const nav::Record& init = filter.record();
  ASSERT_EQ(init.status, NavStatus::kNominal);
  const nav::Vector<3> antenna{0.0, 0.0,
                               c.params.com_height_above_base_m + c.params.gnss_antenna_body_m[2]};
  std::uint32_t fixes = 0;
  auto with_fix = [&](std::uint64_t met, std::uint64_t measured) {
    nav::Frame f = resting(c.params, met);
    f.gnss_valid = true;
    f.gnss_fix_count = ++fixes;
    f.gnss_time_met_us = measured;
    f.gnss_position_m = antenna;
    return f;
  };
  const auto lag = static_cast<std::uint64_t>(c.params.lag_frames);
  // On the grid and within the lag: fused, accepted.
  t += 10'000;
  (void)filter.step(with_fix(t, t - 50'000));
  // Older than every buffered epoch: late.
  t += 10'000;
  (void)filter.step(with_fix(t, t - ((lag + 1) * 10'000)));
  // Off the frame grid: late.
  t += 10'000;
  (void)filter.step(with_fix(t, t - 25'000));
  // The same epoch twice: the first is replaced (late), the second fused.
  t += 10'000;
  (void)filter.step(with_fix(t, t - 30'000));
  t += 10'000;
  (void)filter.step(with_fix(t, t - 40'000));
  for (std::uint64_t n = 0; n <= lag; ++n) {
    t += 10'000;
    (void)filter.step(resting(c.params, t));
  }
  const nav::Counts& n = filter.record().counts;
  EXPECT_EQ(n.at(static_cast<std::size_t>(Counter::kGnssLate)), 3U);
  EXPECT_EQ(n.at(static_cast<std::size_t>(Counter::kGnssPosAccepted)), 2U);
  EXPECT_EQ(n.at(static_cast<std::size_t>(Counter::kGnssVelAccepted)), 2U);
}

// --- Replay files and hs-fsw-nav-replay ------------------------------------------------------------

TEST(ReplayFiles, HashesFollowTheIcd) {
  const std::vector<std::uint8_t> empty;
  EXPECT_EQ(nav::fnv1a64(empty), 0xCBF29CE484222325ULL);
  const std::string a = "a";
  const std::vector<std::uint8_t> bytes(a.begin(), a.end());
  EXPECT_EQ(nav::fnv1a64(bytes), 0xAF63DC4C8601EC8CULL);  // FNV-1a 64 of "a"
  const std::string lf = "x = 1\ny = 2\n";
  const std::string crlf = "x = 1\r\ny = 2\r\n";
  const std::vector<std::uint8_t> lf_bytes(lf.begin(), lf.end());
  const std::vector<std::uint8_t> crlf_bytes(crlf.begin(), crlf.end());
  EXPECT_EQ(nav::config_hash(lf_bytes), nav::config_hash(crlf_bytes));
  EXPECT_EQ(nav::config_hash(lf_bytes), nav::fnv1a64(lf_bytes));
  const std::string lone_cr = "x\ry";
  const std::vector<std::uint8_t> cr_bytes(lone_cr.begin(), lone_cr.end());
  EXPECT_EQ(nav::config_hash(cr_bytes), nav::fnv1a64(cr_bytes));
}

TEST(ReplayFiles, RecordLayoutMatchesSection10) {
  nav::Record r;
  r.tick = 0x0102030405060708ULL;
  r.met_us = 42;
  r.status = NavStatus::kDegraded;
  r.fused_met_us = 7;
  r.state.p = {1.5, 0.0, 0.0};
  r.state.bg = {0.0, 0.0, -2.0};
  r.covariance(0, 1) = 3.0;
  r.covariance(1, 0) = 3.0;
  r.covariance(14, 14) = 4.0;
  r.counts.at(10) = 0xA0B0C0D0U;
  const auto b = nav::encode_record(r);
  ASSERT_EQ(b.size(), 1157U);
  auto be = [&](std::size_t at, std::size_t n) {
    std::uint64_t v = 0;
    for (std::size_t i = 0; i < n; ++i) {
      v = (v << 8U) | b.at(at + i);
    }
    return v;
  };
  EXPECT_EQ(be(0, 8), r.tick);
  EXPECT_EQ(be(8, 8), 42U);
  EXPECT_EQ(b.at(16), 3U);
  EXPECT_EQ(be(17, 8), 7U);
  EXPECT_EQ(std::bit_cast<double>(be(25, 8)), 1.5);
  EXPECT_EQ(std::bit_cast<double>(be(25 + (15 * 8), 8)), -2.0);
  EXPECT_EQ(std::bit_cast<double>(be(153 + 8, 8)), 3.0);           // P01
  EXPECT_EQ(std::bit_cast<double>(be(153 + (119 * 8), 8)), 4.0);   // P14,14
  EXPECT_EQ(be(1113 + (10 * 4), 4), 0xA0B0C0D0U);

  nav::NavOutputHeader h;
  h.sensor_log_hash = 1;
  h.nav_hash = 0xFFULL;
  h.schema_hash = msgs::kSchemaHash;
  const auto hb = nav::encode_header(h);
  EXPECT_EQ(std::string(hb.begin(), hb.begin() + 5), "HSNAV");
  EXPECT_EQ(hb.at(5), 0U);
  EXPECT_EQ(hb.at(9), 1U);   // format version
  EXPECT_EQ(hb.at(11), 1U);  // implementation: fsw C++
  EXPECT_EQ(hb.at(23), 1U);
  EXPECT_EQ(hb.at(47), 0xFFU);
  EXPECT_EQ(hb.at(63), 0U);
}

/// A sensor log of `frames` encoded SensorFrames of a vehicle resting on the pad.
std::vector<std::uint8_t> make_sensor_log(const nav::Params& p, int frames,
                                          std::size_t truncate_last_by = 0) {
  std::vector<std::uint8_t> log(64, 0);
  const std::string magic("HSSNS\0\r\n", 8);
  std::copy(magic.begin(), magic.end(), log.begin());
  log.at(9) = 1;  // version
  log.at(11) = static_cast<std::uint8_t>(msgs::kProtocolVersion);
  for (int n = 0; n < frames; ++n) {
    msgs::SensorFrame f{};
    f.imu_valid = true;
    f.imu_specific_force_mps2 = {0.0, 0.0, p.g0_mps2};
    f.altimeter_count = static_cast<std::uint32_t>(n);
    msgs::PacketMeta meta;
    meta.tick = static_cast<std::uint64_t>(n) * 10;
    meta.met_us = static_cast<std::uint64_t>(n) * 10'000;
    const msgs::SensorFrame::Buffer buf = msgs::encode(f, meta);
    log.push_back(static_cast<std::uint8_t>(buf.size() >> 8U));
    log.push_back(static_cast<std::uint8_t>(buf.size() & 0xFFU));
    log.insert(log.end(), buf.begin(), buf.end());
  }
  log.resize(log.size() - truncate_last_by);
  return log;
}

TEST(ReplayFiles, SensorLogParsesAndToleratesATruncatedTail) {
  const Configs c = load_configs();
  nav::SensorLog log;
  ASSERT_FALSE(nav::parse_sensor_log(make_sensor_log(c.params, 5), log).has_value());
  EXPECT_EQ(log.frames.size(), 5U);
  EXPECT_FALSE(log.truncated);
  EXPECT_EQ(log.frames.at(4).met_us, 40'000U);
  EXPECT_EQ(log.frames.at(4).tick, 40U);
  EXPECT_EQ(log.frames.at(3).altimeter_count, 3U);

  ASSERT_FALSE(nav::parse_sensor_log(make_sensor_log(c.params, 5, 3), log).has_value());
  EXPECT_EQ(log.frames.size(), 4U);
  EXPECT_TRUE(log.truncated);

  std::vector<std::uint8_t> bad = make_sensor_log(c.params, 2);
  bad.at(0) = 'X';
  EXPECT_TRUE(nav::parse_sensor_log(bad, log).has_value());
  bad = make_sensor_log(c.params, 2);
  bad.at(64) = 0;
  bad.at(65) = 0;  // zero-length record
  EXPECT_TRUE(nav::parse_sensor_log(bad, log).has_value());
  bad = make_sensor_log(c.params, 2);
  bad.back() ^= 0xFFU;  // CRC of the last packet
  EXPECT_TRUE(nav::parse_sensor_log(bad, log).has_value());
}

TEST(ReplayTool, WritesOneRecordPerFrame) {
  const Configs c = load_configs();
  const std::filesystem::path dir =
      std::filesystem::temp_directory_path() / ("hs-fsw-nav-replay-" + std::to_string(::getpid()));
  std::filesystem::create_directories(dir);
  const std::string in = (dir / "sensors.hssens").string();
  const std::string out_path = (dir / "nav.hsnav").string();
  const std::vector<std::uint8_t> log = make_sensor_log(c.params, 150);
  {
    std::ofstream f(in, std::ios::binary);
    const std::string chars(log.begin(), log.end());
    f.write(chars.data(), static_cast<std::streamsize>(chars.size()));
  }
  const std::string vehicle = repo_path("config/vehicle.toml");
  const std::string site = repo_path("config/site.toml");
  const std::string nav_toml = repo_path("config/nav.toml");
  const std::string stats_path = (dir / "stats.json").string();
  // Every run names the three configuration files: the defaults are relative to the working
  // directory (docs/nav.md section 10.3).
  const auto with_config = [&](std::initializer_list<std::string_view> rest) {
    std::vector<std::string_view> v{"--vehicle", vehicle, "--site", site, "--nav", nav_toml};
    v.insert(v.end(), rest.begin(), rest.end());
    return v;
  };
  const std::vector<std::string_view> args = with_config({"--stats", stats_path, in, out_path});
  std::ostringstream out;
  std::ostringstream err;
  ASSERT_EQ(nav::run_replay(args, out, err), ExitCode::kOk) << err.str();
  EXPECT_NE(out.str().find("150 frames (0 ignored)"), std::string::npos) << out.str();
  // The synthetic log has zero config hashes: the tool warns.
  EXPECT_NE(err.str().find("warning"), std::string::npos);
  // Written in place of the .partial file; the stats have hs-nav-replay's keys.
  EXPECT_FALSE(std::filesystem::exists(out_path + ".partial"));
  const Json stats = Json::parse(read_text(stats_path));
  EXPECT_EQ(stats["frames"].as_u64(), 150U);
  EXPECT_EQ(stats["ignored_frames"].as_u64(), 0U);
  EXPECT_EQ(stats["final_status"].as_string(), "NOMINAL");
  EXPECT_EQ(stats["final_counts"][10].as_u64(), 0U);
  EXPECT_GT(stats["step_us"]["max"].as_double(), 0.0);
  EXPECT_GE(stats["step_us"]["max"].as_double(), stats["step_us"]["p99"].as_double());
  EXPECT_FALSE(stats["warnings"][0].as_string().empty());

  const std::string bytes = read_text(out_path);
  ASSERT_EQ(bytes.size(), 64U + (150U * 1157U));
  EXPECT_EQ(bytes.substr(0, 5), "HSNAV");
  // Replaying in-process gives the same records.
  nav::SensorLog parsed;
  ASSERT_FALSE(nav::parse_sensor_log(log, parsed).has_value());
  nav::NavFilter filter(c.params);
  for (std::size_t i = 0; i < parsed.frames.size(); ++i) {
    const auto rec = nav::encode_record(filter.step(parsed.frames.at(i)));
    const std::string want(rec.begin(), rec.end());
    ASSERT_EQ(bytes.substr(64 + (i * 1157), 1157), want) << "record " << i;
  }
  EXPECT_EQ(filter.record().status, NavStatus::kNominal);

  std::ostringstream usage;
  const std::vector<std::string_view> none{};
  EXPECT_EQ(nav::run_replay(none, out, usage), ExitCode::kUsage);
  const std::string nope = (dir / "nope").string();
  const std::vector<std::string_view> missing = with_config({nope, out_path});
  EXPECT_EQ(nav::run_replay(missing, out, usage), ExitCode::kError);
  // An output that cannot be written leaves nothing behind.
  const std::string unwritable = (dir / "no-such-dir" / "nav.hsnav").string();
  const std::vector<std::string_view> bad_out = with_config({in, unwritable});
  EXPECT_EQ(nav::run_replay(bad_out, out, usage), ExitCode::kError);
  EXPECT_FALSE(std::filesystem::exists(unwritable + ".partial"));
  // Stats that cannot be written: no output either (section 10.3, they appear together).
  const std::string out2 = (dir / "nav2.hsnav").string();
  const std::string bad_stats = (dir / "no-such-dir" / "stats.json").string();
  const std::vector<std::string_view> no_stats = with_config({"--stats", bad_stats, in, out2});
  EXPECT_EQ(nav::run_replay(no_stats, out, usage), ExitCode::kError);
  EXPECT_FALSE(std::filesystem::exists(out2));
  EXPECT_FALSE(std::filesystem::exists(out2 + ".partial"));
  std::filesystem::remove_all(dir);
}

}  // namespace
}  // namespace hoverslam
