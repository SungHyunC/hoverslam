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
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <type_traits>
#include <variant>
#include <vector>

#include <toml++/toml.hpp>
#include <unistd.h>

#include "hoverslam/config.hpp"
#include "hoverslam/exit_code.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/nav/nav_filter.hpp"
#include "hoverslam/nav/replay_files.hpp"
#include "hoverslam/nav/replay_tool.hpp"
#include "hoverslam/sensor_units.hpp"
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
  p.gnss_bias_sigma_m = vec3(j["gnss_bias_sigma_m"]);
  p.altimeter_bias_sigma_m = j["altimeter_bias_sigma_m"].as_double();
  p.accel_bias_random_walk_mps2_rts = j["accel_bias_random_walk_mps2_rts"].as_double();
  p.gyro_bias_random_walk_radps_rts = j["gyro_bias_random_walk_radps_rts"].as_double();
  p.gnss_bias_random_walk_m_rts = j["gnss_bias_random_walk_m_rts"].as_double();
  p.altimeter_bias_random_walk_m_rts = j["altimeter_bias_random_walk_m_rts"].as_double();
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
  return i < 6 ? i : i - 1;  // p, v: 0-5; b_a, b_g, b_p (10-18): 9-17; b_h (19): 18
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

// --- make_params, field by field -----------------------------------------------------------

using ParamMember =
    std::variant<double nav::Params::*, int nav::Params::*, nav::Vector<3> nav::Params::*>;

/// A field of nav::Params, named as in hs_nav_ref.Params and the reference vector's params, and
/// the key it comes from (docs/nav.md section 9.1): `file` is vehicle, nav or site (the launch
/// pad's [[pad]] table).
struct ParamField {
  std::string_view name;
  std::string_view file;
  std::string_view key;
  ParamMember member;
};

const std::array<ParamField, 45> kParamFields{{
    {"g0_mps2", "vehicle", "environment.g0_mps2", &nav::Params::g0_mps2},
    {"com_height_above_base_m", "vehicle", "geometry.com_height_above_base_m", &nav::Params::com_height_above_base_m},
    {"gyro_noise_density_radps_rthz", "vehicle", "sensors.imu.gyro_noise_density_radps_rthz", &nav::Params::gyro_noise_density_radps_rthz},
    {"gyro_bias_instability_radps", "vehicle", "sensors.imu.gyro_bias_instability_radps", &nav::Params::gyro_bias_instability_radps},
    {"accel_noise_density_mps2_rthz", "vehicle", "sensors.imu.accel_noise_density_mps2_rthz", &nav::Params::accel_noise_density_mps2_rthz},
    {"accel_bias_instability_mps2", "vehicle", "sensors.imu.accel_bias_instability_mps2", &nav::Params::accel_bias_instability_mps2},
    {"gnss_position_sigma_m", "vehicle", "sensors.gnss.position_sigma_m", &nav::Params::gnss_position_sigma_m},
    {"gnss_velocity_sigma_mps", "vehicle", "sensors.gnss.velocity_sigma_mps", &nav::Params::gnss_velocity_sigma_mps},
    {"gnss_antenna_body_m", "vehicle", "sensors.gnss.antenna_body_m[0]", &nav::Params::gnss_antenna_body_m},
    {"altimeter_max_range_m", "vehicle", "sensors.altimeter.max_range_m", &nav::Params::altimeter_max_range_m},
    {"altimeter_sigma_m", "vehicle", "sensors.altimeter.sigma_m", &nav::Params::altimeter_sigma_m},
    {"altimeter_mount_body_m", "vehicle", "sensors.altimeter.mount_body_m[0]", &nav::Params::altimeter_mount_body_m},
    {"launch_pad_position_m", "site", "position_m", &nav::Params::launch_pad_position_m},
    {"alignment_frames", "nav", "alignment.frames", &nav::Params::alignment_frames},
    {"initial_yaw_rad", "nav", "alignment.initial_yaw_rad", &nav::Params::initial_yaw_rad},
    {"position_sigma_m", "nav", "alignment.position_sigma_m", &nav::Params::position_sigma_m},
    {"velocity_sigma_mps", "nav", "alignment.velocity_sigma_mps", &nav::Params::velocity_sigma_mps},
    {"tilt_sigma_rad", "nav", "alignment.tilt_sigma_rad", &nav::Params::tilt_sigma_rad},
    {"yaw_sigma_rad", "nav", "alignment.yaw_sigma_rad", &nav::Params::yaw_sigma_rad},
    {"gnss_bias_sigma_m", "nav", "alignment.gnss_bias_sigma_m", &nav::Params::gnss_bias_sigma_m},
    {"altimeter_bias_sigma_m", "nav", "alignment.altimeter_bias_sigma_m", &nav::Params::altimeter_bias_sigma_m},
    {"accel_bias_random_walk_mps2_rts", "nav", "process.accel_bias_random_walk_mps2_rts", &nav::Params::accel_bias_random_walk_mps2_rts},
    {"gyro_bias_random_walk_radps_rts", "nav", "process.gyro_bias_random_walk_radps_rts", &nav::Params::gyro_bias_random_walk_radps_rts},
    {"gnss_bias_random_walk_m_rts", "nav", "process.gnss_bias_random_walk_m_rts", &nav::Params::gnss_bias_random_walk_m_rts},
    {"altimeter_bias_random_walk_m_rts", "nav", "process.altimeter_bias_random_walk_m_rts", &nav::Params::altimeter_bias_random_walk_m_rts},
    {"lag_frames", "nav", "fusion.lag_frames", &nav::Params::lag_frames},
    {"max_gnss_latency_s", "nav", "fusion.max_gnss_latency_s", &nav::Params::max_gnss_latency_s},
    {"gnss_outage_degraded_s", "nav", "fusion.gnss_outage_degraded_s", &nav::Params::gnss_outage_degraded_s},
    {"gnss_position_chi2", "nav", "gating.gnss_position_chi2", &nav::Params::gnss_position_chi2},
    {"gnss_velocity_chi2", "nav", "gating.gnss_velocity_chi2", &nav::Params::gnss_velocity_chi2},
    {"altimeter_chi2", "nav", "gating.altimeter_chi2", &nav::Params::altimeter_chi2},
    {"zupt_chi2", "nav", "gating.zupt_chi2", &nav::Params::zupt_chi2},
    {"altimeter_min_range_m", "nav", "altimeter.min_range_m", &nav::Params::altimeter_min_range_m},
    {"altimeter_max_tilt_rad", "nav", "altimeter.max_tilt_rad", &nav::Params::altimeter_max_tilt_rad},
    {"zupt_window_frames", "nav", "zupt.window_frames", &nav::Params::zupt_window_frames},
    {"zupt_max_specific_force_error_mps2", "nav", "zupt.max_specific_force_error_mps2", &nav::Params::zupt_max_specific_force_error_mps2},
    {"zupt_max_rate_radps", "nav", "zupt.max_rate_radps", &nav::Params::zupt_max_rate_radps},
    {"zupt_max_base_height_m", "nav", "zupt.max_base_height_m", &nav::Params::zupt_max_base_height_m},
    {"zupt_max_speed_mps", "nav", "zupt.max_speed_mps", &nav::Params::zupt_max_speed_mps},
    {"zupt_sigma_mps", "nav", "zupt.sigma_mps", &nav::Params::zupt_sigma_mps},
    {"gnss_reject_limit", "nav", "recovery.gnss_reject_limit", &nav::Params::gnss_reject_limit},
    {"altimeter_reject_limit", "nav", "recovery.altimeter_reject_limit", &nav::Params::altimeter_reject_limit},
    {"confirm_fixes", "nav", "recovery.confirm_fixes", &nav::Params::confirm_fixes},
    {"max_imu_hold_frames", "nav", "recovery.max_imu_hold_frames", &nav::Params::max_imu_hold_frames},
    {"reset_attitude_sigma_rad", "nav", "recovery.reset_attitude_sigma_rad", &nav::Params::reset_attitude_sigma_rad},
}};

/// The numbers of a field: one, or three for a vector.
std::vector<double> param_values(const nav::Params& p, const ParamMember& member) {
  return std::visit(
      [&p](auto field) -> std::vector<double> {
        const auto& v = p.*field;
        if constexpr (std::is_same_v<std::remove_cvref_t<decltype(v)>, nav::Vector<3>>) {
          return {v[0], v[1], v[2]};
        } else {
          return {static_cast<double>(v)};
        }
      },
      member);
}

/// The numbers of a TOML value: one, or each element of an array (NaN for a non-number).
std::vector<double> toml_values(toml::node_view<const toml::node> node) {
  constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
  if (const toml::array* a = node.as_array(); a != nullptr) {
    std::vector<double> out;
    for (const toml::node& e : *a) {
      out.push_back(e.value<double>().value_or(kNan));
    }
    return out;
  }
  return {node.value<double>().value_or(kNan)};
}

/// Every field of make_params(vehicle, site, nav) is the value of its own key in those files,
/// read here with toml++ rather than the loaders.
void expect_params_are_the_files(const std::string& vehicle, const std::string& site,
                                 const std::string& nav_file) {
  VehicleConfig vc;
  SiteConfig sc;
  NavConfig nc;
  nav::Params p;
  ASSERT_FALSE(load_vehicle_config(vehicle, vc).has_value());
  ASSERT_FALSE(load_site_config(site, sc).has_value());
  ASSERT_FALSE(load_nav_config(nav_file, nc).has_value());
  ASSERT_FALSE(nav::make_params(vc, sc, nc, p).has_value());
  const toml::table v = toml::parse_file(vehicle);
  const toml::table s = toml::parse_file(site);
  const toml::table n = toml::parse_file(nav_file);
  const toml::table* pad = nullptr;
  const auto launch = s.at_path("site.launch_pad_id").value<std::int64_t>();
  if (const toml::array* pads = s["pad"].as_array(); pads != nullptr) {
    for (const toml::node& node : *pads) {
      const toml::table* t = node.as_table();
      if (t != nullptr && (*t)["id"].value<std::int64_t>() == launch) {
        pad = t;
      }
    }
  }
  ASSERT_NE(pad, nullptr);
  const auto lookup = [&](const ParamField& f) -> toml::node_view<const toml::node> {
    if (f.file == "vehicle") {
      return v.at_path(f.key);
    }
    if (f.file == "nav") {
      return n.at_path(f.key);
    }
    return (*pad)[f.key];
  };
  for (const ParamField& f : kParamFields) {
    const toml::node_view<const toml::node> node = lookup(f);
    ASSERT_TRUE(node) << f.file << ": " << f.key;
    EXPECT_EQ(param_values(p, f.member), toml_values(node))
        << f.name << " from " << f.file << " " << f.key;
  }
}

TEST(NavFilter, ParamsComeFromTheThreeConfigFiles) {
  expect_params_are_the_files(repo_path("config/vehicle.toml"), repo_path("config/site.toml"),
                              repo_path("config/nav.toml"));
  // The variant gives every value a number of its own (test_replay_tools.py checks), so a key
  // read in place of another, which the repository's files hide where two keys share a value,
  // shows here.
  expect_params_are_the_files(repo_path("tools/nav/testdata/variant/vehicle.toml"),
                              repo_path("config/site.toml"),
                              repo_path("tools/nav/testdata/variant/nav.toml"));

  const Configs c = load_configs();
  SiteConfig no_pad = c.site;
  no_pad.launch_pad_id = 200;
  nav::Params p;
  EXPECT_TRUE(nav::make_params(c.vehicle, no_pad, c.nav, p).has_value());
}

// The vector's params are make_params of the repository's configuration, every one of them.
TEST_F(NavReference, ItsParamsAreTheRepositoryConfiguration) {
  const Configs c = load_configs();
  const Json& want = vec()["params"];
  EXPECT_EQ(want.size(), kParamFields.size()) << "the vector has params that nav::Params lacks";
  for (const ParamField& f : kParamFields) {
    ASSERT_TRUE(want.has(f.name)) << f.name;
    const Json& j = want[f.name];
    std::vector<double> expected;
    if (j.kind() == Json::Kind::kArray) {
      for (std::size_t i = 0; i < j.size(); ++i) {
        expected.push_back(j[i].as_double());
      }
    } else {
      expected.push_back(j.as_double());
    }
    EXPECT_EQ(param_values(c.params, f.member), expected) << f.name;
  }
}

// Section 9.2 bounds fusion.lag_frames to the epoch buffer; Params with another lag stop the
// program instead of running a shorter lag than the other implementations.
TEST(NavFilterDeathTest, ALagTheBufferCannotHoldStopsTheProgram) {
  const Configs c = load_configs();
  nav::Params p = c.params;
  p.lag_frames = static_cast<int>(nav::kMaxLagFrames) + 1;
  EXPECT_DEATH(nav::NavFilter{p}, "lag_frames");
  p.lag_frames = 0;
  EXPECT_DEATH(nav::NavFilter{p}, "lag_frames");
  p.lag_frames = static_cast<int>(nav::kMaxLagFrames);
  const auto longest = std::make_unique<nav::NavFilter>(p);
  EXPECT_EQ(longest->status(), NavStatus::kUninitialized);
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

// Section 8.1: a term with a structural zero of F may be skipped only next to a finite value.
// These are the extreme-input runs of tools/nav/test_nav_ref.py: from the third frame after the
// alignment, the IMU reads a specific force of 1e300 m/s², which overflows F P Fᵀ to
// infinities, or a rotation rate of 1e300 rad/s, which makes the attitude NaN, then F and P.
// From the next step on, every element of F P Fᵀ has a term 0 · inf or 0 · NaN, so the full
// sums, which the reference computes, are NaN everywhere. Skipping those terms left finite
// values in 25 records of each run. The test checks that the elements are NaN, not their bits:
// against the reference these runs compare bit for bit except for the sign of NaN elements,
// which follows the compiled operand order of a NaN + NaN and is outside docs/nav.md section
// 8.3 (a NaN never agrees there).
TEST(NavFilter, AStructuralZeroOfFNextToAnInfinityOrANaNIsAdded) {
  const Configs c = load_configs();
  const auto start = static_cast<std::uint64_t>(c.params.alignment_frames) + 2;
  const auto frames = static_cast<std::uint64_t>(c.params.alignment_frames) +
                      (4 * static_cast<std::uint64_t>(c.params.lag_frames));
  const auto all_nan = [](const nav::Covariance& m) {
    return std::ranges::all_of(m.data, [](double v) { return std::isnan(v); });
  };
  const auto all_finite = [](const nav::Covariance& m) {
    return std::ranges::all_of(m.data, [](double v) { return std::isfinite(v); });
  };
  for (const bool gyro : {false, true}) {
    const char* const run = gyro ? "rotation rate" : "specific force";
    nav::NavFilter filter(c.params);
    std::optional<std::uint64_t> first;  // the first frame whose covariance is not finite
    for (std::uint64_t n = 0; n < frames; ++n) {
      nav::Frame f = resting(c.params, n * 10'000);
      if (n >= start && gyro) {
        f.imu_angular_rate_radps = {1e300, 0.0, 0.0};
      } else if (n >= start) {
        f.imu_specific_force_mps2 = {1e300, 0.0, 0.0};
      }
      const nav::Record& r = filter.step(f);
      if (first.has_value()) {
        EXPECT_TRUE(all_nan(r.covariance)) << run << ", frame " << n;
      } else if (!all_finite(r.covariance)) {
        first = n;
      }
    }
    ASSERT_TRUE(first.has_value()) << run;
    EXPECT_EQ(*first, start) << run;
  }
}

/// At rest on the pad, as in tools/nav/synthetic_logs.py: frame k is measured at (k + 1) * 10 ms,
/// a GNSS fix is measured every 10 frames (epochs 9, 19, ...) and carried from 2 frames later.
/// The frames in `dropped` have no usable IMU sample; the fixes of the epochs in `jumped` are 30 m
/// east.
std::vector<nav::Frame> pad_script(const nav::Params& p, std::size_t frames,
                                   const std::set<std::size_t>& dropped,
                                   const std::set<std::size_t>& jumped) {
  const nav::Vector<3> antenna{0.0, 0.0, p.com_height_above_base_m + p.gnss_antenna_body_m[2]};
  std::vector<nav::Frame> out;
  std::optional<std::size_t> fix;
  std::uint32_t fixes = 0;
  for (std::size_t k = 0; k < frames; ++k) {
    nav::Frame f = resting(p, (k + 1) * 10'000);
    f.tick = (k + 1) * 10;
    if (k >= 2 && (k - 1) % 10 == 0) {  // epoch k - 2 is a fix epoch
      fix = k - 2;
      ++fixes;
    }
    if (fix.has_value()) {
      f.gnss_valid = true;
      f.gnss_fix_count = fixes;
      f.gnss_time_met_us = (*fix + 1) * 10'000;
      f.gnss_position_m = antenna;
      if (jumped.contains(*fix)) {
        f.gnss_position_m[0] += 30.0;
      }
    }
    if (dropped.contains(k)) {
      f.imu_valid = false;
      f.imu_specific_force_mps2 = {0.0, 0.0, 0.0};
    }
    out.push_back(f);
  }
  return out;
}

/// The frames in which nav_resets changed, and the status of every frame.
struct ScriptRun {
  std::vector<std::size_t> resets;
  std::vector<NavStatus> status;
  nav::Counts counts{};
};

ScriptRun run_script(const nav::Params& p, const std::vector<nav::Frame>& frames) {
  nav::NavFilter filter(p);
  ScriptRun out;
  std::uint32_t resets = 0;
  for (std::size_t k = 0; k < frames.size(); ++k) {
    const nav::Record& r = filter.step(frames.at(k));
    const std::uint32_t n = r.counts.at(static_cast<std::size_t>(Counter::kNavResets));
    if (n != resets) {
      out.resets.push_back(k);
      resets = n;
    }
    out.status.push_back(r.status);
    out.counts = r.counts;
  }
  return out;
}

// Section 7.4: a GNSS reset needs a usable IMU sample in every epoch from the fused one to the
// newest. These two cases have the fused epoch held and every newer one usable (the synthetic log
// held-epoch-reset covers them in the cross-check, with both configurations).

TEST(NavFilter, AFixOnTheLastHeldEpochOfADropoutDoesNotReset) {
  // A dropout longer than max_imu_hold_frames makes the filter INVALID. The fix measured in its
  // last frame is fused once the newer epochs are all usable; it must not reset (its own epoch was
  // held), and the next fix resets.
  const Configs c = load_configs();
  const auto lag = static_cast<std::size_t>(c.params.lag_frames);
  const std::size_t last_held = 219;  // a fix epoch
  std::set<std::size_t> dropped;
  const auto length = static_cast<std::size_t>(c.params.max_imu_hold_frames) + 2;
  for (std::size_t k = last_held + 1 - length; k <= last_held; ++k) {
    dropped.insert(k);
  }
  const ScriptRun r = run_script(c.params, pad_script(c.params, 300, dropped, {}));
  EXPECT_EQ(r.status.at(last_held + lag), NavStatus::kInvalid);
  EXPECT_EQ(r.resets, (std::vector<std::size_t>{last_held + 10 + lag}));
  EXPECT_EQ(r.status.back(), NavStatus::kNominal);
}

TEST(NavFilter, TheRejectLimitOnAHeldEpochInvalidatesWithoutAReset) {
  // The rejection that reaches gnss_reject_limit resets only where a reset may: with its epoch
  // held (a one-frame IMU dropout) it makes the filter INVALID instead, and the next fix resets.
  const Configs c = load_configs();
  const auto lag = static_cast<std::size_t>(c.params.lag_frames);
  const auto limit = static_cast<std::size_t>(c.params.gnss_reject_limit);
  std::set<std::size_t> jumped;
  for (std::size_t i = 0; i < limit; ++i) {
    jumped.insert(209 + (10 * i));
  }
  const std::size_t limit_fix = 209 + (10 * (limit - 1));
  const ScriptRun r = run_script(c.params, pad_script(c.params, 350, {limit_fix}, jumped));
  EXPECT_EQ(r.status.at(limit_fix + lag - 1), NavStatus::kNominal);
  EXPECT_EQ(r.status.at(limit_fix + lag), NavStatus::kInvalid);
  EXPECT_EQ(r.resets, (std::vector<std::size_t>{limit_fix + 10 + lag}));
  EXPECT_EQ(r.counts.at(static_cast<std::size_t>(Counter::kGnssPosRejected)), limit);
  EXPECT_EQ(r.status.back(), NavStatus::kNominal);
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
  r.state.bp = {0.0, 5.0, 0.0};
  r.state.bh = -6.0;
  r.covariance(0, 1) = 3.0;
  r.covariance(1, 0) = 3.0;
  r.covariance(14, 14) = 4.0;
  r.covariance(15, 18) = 7.0;
  r.covariance(18, 15) = 7.0;
  r.covariance(18, 18) = 8.0;
  r.counts.at(10) = 0xA0B0C0D0U;
  const auto b = nav::encode_record(r);
  ASSERT_EQ(b.size(), 1749U);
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
  // The state: 20 numbers from byte 25; b_g[2] is number 15, b_p[1] 17 and b_h 19.
  EXPECT_EQ(std::bit_cast<double>(be(25, 8)), 1.5);
  EXPECT_EQ(std::bit_cast<double>(be(25 + (15 * 8), 8)), -2.0);
  EXPECT_EQ(std::bit_cast<double>(be(25 + (17 * 8), 8)), 5.0);
  EXPECT_EQ(std::bit_cast<double>(be(25 + (19 * 8), 8)), -6.0);
  // The covariance: 190 numbers from byte 185, the upper triangle by rows.
  EXPECT_EQ(std::bit_cast<double>(be(185 + 8, 8)), 3.0);           // P0,1
  EXPECT_EQ(std::bit_cast<double>(be(185 + (175 * 8), 8)), 4.0);   // P14,14
  EXPECT_EQ(std::bit_cast<double>(be(185 + (183 * 8), 8)), 7.0);   // P15,18
  EXPECT_EQ(std::bit_cast<double>(be(185 + (189 * 8), 8)), 8.0);   // P18,18
  // The counts from byte 1705.
  EXPECT_EQ(be(1705 + (10 * 4), 4), 0xA0B0C0D0U);

  nav::NavOutputHeader h;
  h.sensor_log_hash = 1;
  h.nav_hash = 0xFFULL;
  h.schema_hash = msgs::kSchemaHash;
  const auto hb = nav::encode_header(h);
  EXPECT_EQ(std::string(hb.begin(), hb.begin() + 5), "HSNAV");
  EXPECT_EQ(hb.at(5), 0U);
  EXPECT_EQ(hb.at(9), 2U);   // format version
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
  log.at(9) = nav::kSensorLogVersion;
  log.at(11) = static_cast<std::uint8_t>(msgs::kProtocolVersion);
  for (int n = 0; n < frames; ++n) {
    SensorSample s;
    s.imu_valid = true;
    s.imu_specific_force_mps2 = {0.0, 0.0, p.g0_mps2};
    s.altimeter_count = static_cast<std::uint32_t>(n);
    const msgs::SensorFrame f = replicate_units(s);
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
  ASSERT_EQ(bytes.size(), 64U + (150U * 1749U));
  EXPECT_EQ(bytes.substr(0, 5), "HSNAV");
  // Replaying in-process gives the same records.
  nav::SensorLog parsed;
  ASSERT_FALSE(nav::parse_sensor_log(log, parsed).has_value());
  nav::NavFilter filter(c.params);
  for (std::size_t i = 0; i < parsed.frames.size(); ++i) {
    const auto rec = nav::encode_record(filter.step(parsed.frames.at(i)));
    const std::string want(rec.begin(), rec.end());
    ASSERT_EQ(bytes.substr(64 + (i * 1749), 1749), want) << "record " << i;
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
