#pragma once

// Readers and the agreement rules (docs/nav.md section 8.3) of the navigation reference
// vectors, shared by the filter's and measurement management's tests.

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <string_view>

#include "hoverslam/nav/nav_filter.hpp"
#include "hoverslam/nav/replay_files.hpp"
#include "support/json.hpp"

namespace hoverslam::test {

inline std::string repo_path(std::string_view relative) {
  return std::string(HS_REPO_ROOT) + "/" + std::string(relative);
}

inline std::string read_text(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

inline std::array<double, 3> vec3(const Json& j) {
  return {j[0].as_double(), j[1].as_double(), j[2].as_double()};
}

inline nav::Params params_from_json(const Json& j) {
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

inline nav::Frame frame_from_json(const Json& j) {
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
inline std::size_t sigma_index(std::size_t i) {
  return i < 6 ? i : i - 1;  // p, v: 0-5; b_a, b_g, b_p (10-18): 9-17; b_h (19): 18
}

/// Section 8.3: equal values agree (infinities included) and a NaN never agrees (another NaN
/// included). Otherwise the values agree if |a - b| <= tol * scale, and only if the scale is
/// finite: with an infinite or NaN scale, only equal values agree.
inline bool agrees(double a, double b, double tol, double scale) {
  if (a == b) {
    return true;
  }
  return std::isfinite(scale) && std::abs(a - b) <= tol * scale;
}

/// |a - b| / scale for the agreement statistics: 0 for equal values, infinite where agrees()
/// can only accept equal values (a NaN, a scale that is not finite and positive).
inline double normalized(double a, double b, double scale) {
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
inline std::string compare(const nav::Record& a, const Json& b, double state_tol, double quat_tol,
                    double cov_tol, Agreement& agreement) {
  std::ostringstream fail;
  if (b.has("tick") && a.tick != b["tick"].as_u64()) {
    fail << " tick";
  }
  if (b.has("met_us") && a.met_us != b["met_us"].as_u64()) {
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

}  // namespace hoverslam::test
