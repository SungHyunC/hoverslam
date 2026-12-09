// Measurement management (docs/nav.md section 12, docs/fdir.md FDIR-1 to FDIR-3): the C++
// port against the Python reference's vector, the management-off path against the stage-2
// filter, and the fused frame the filters read.

#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <string>
#include <string_view>

#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/nav/management.hpp"
#include "hoverslam/nav/nav_filter.hpp"
#include "hoverslam/nav/replay_files.hpp"
#include "hoverslam/nav_estimator.hpp"
#include "hoverslam/sensor_units.hpp"
#include "support/json.hpp"
#include "support/nav_vector.hpp"
#include "support/repo_config.hpp"

namespace hoverslam {
namespace {

using test::Json;

/// A number of the vector; "nan", "inf" and "-inf" are stored as strings.
double num(const Json& j) {
  if (j.kind() == Json::Kind::kString) {
    const std::string& s = j.as_string();
    if (s == "nan") {
      return std::numeric_limits<double>::quiet_NaN();
    }
    return s == "-inf" ? -std::numeric_limits<double>::infinity()
                       : std::numeric_limits<double>::infinity();
  }
  return j.as_double();
}

nav::Vector<3> v3(const Json& j) { return {num(j[0]), num(j[1]), num(j[2])}; }

nav::UnitVectors units(const Json& j) { return {v3(j[0]), v3(j[1]), v3(j[2])}; }

nav::ManagementParams management_from_json(const Json& j) {
  nav::ManagementParams m;
  m.enabled = j["enabled"].as_bool();
  m.imu_mount_body_m = units(j["imu_mount_body_m"]);
  m.imu_misalignment_rad = units(j["imu_misalignment_rad"]);
  m.gyro_range_radps = num(j["gyro_range_radps"]);
  m.accel_range_mps2 = num(j["accel_range_mps2"]);
  m.accel_noise_density_mps2_rthz = num(j["accel_noise_density_mps2_rthz"]);
  m.gyro_noise_density_radps_rthz = num(j["gyro_noise_density_radps_rthz"]);
  m.accel_bias_instability_mps2 = num(j["accel_bias_instability_mps2"]);
  m.gyro_bias_instability_radps = num(j["gyro_bias_instability_radps"]);
  m.gnss_antenna_body_m = units(j["gnss_antenna_body_m"]);
  m.gnss_position_range_m = num(j["gnss_position_range_m"]);
  m.gnss_velocity_range_mps = num(j["gnss_velocity_range_mps"]);
  m.gnss_position_sigma_m = v3(j["gnss_position_sigma_m"]);
  m.gnss_position_bias_sigma_m = v3(j["gnss_position_bias_sigma_m"]);
  m.gnss_velocity_sigma_mps = num(j["gnss_velocity_sigma_mps"]);
  m.altimeter_mount_body_m = units(j["altimeter_mount_body_m"]);
  m.altimeter_max_range_m = num(j["altimeter_max_range_m"]);
  m.altimeter_sigma_m = num(j["altimeter_sigma_m"]);
  m.altimeter_bias_sigma_m = num(j["altimeter_bias_sigma_m"]);
  m.imu_window = j["imu_window"].as_int();
  m.accel_threshold_mps2 = num(j["accel_threshold_mps2"]);
  m.gyro_threshold_radps = num(j["gyro_threshold_radps"]);
  m.imu_isolate = j["imu_isolate"].as_int();
  m.imu_implausible_isolate = j["imu_implausible_isolate"].as_int();
  m.imu_set_change_misalignment_rad = num(j["imu_set_change_misalignment_rad"]);
  m.gnss_window = j["gnss_window"].as_int();
  m.gnss_position_threshold_m = v3(j["gnss_position_threshold_m"]);
  m.gnss_velocity_threshold_mps = num(j["gnss_velocity_threshold_mps"]);
  m.gnss_isolate = j["gnss_isolate"].as_int();
  m.gnss_implausible_isolate = j["gnss_implausible_isolate"].as_int();
  m.calibration_fixes = j["calibration_fixes"].as_int();
  m.calibration_limit_m = v3(j["calibration_limit_m"]);
  m.gnss_set_change_sigma_m = v3(j["gnss_set_change_sigma_m"]);
  m.gnss_tie_break_separation = num(j["gnss_tie_break_separation"]);
  m.altimeter_window = j["altimeter_window"].as_int();
  m.altimeter_threshold_m = num(j["altimeter_threshold_m"]);
  m.altimeter_isolate = j["altimeter_isolate"].as_int();
  m.altimeter_implausible_isolate = j["altimeter_implausible_isolate"].as_int();
  m.altimeter_set_change_sigma_m = num(j["altimeter_set_change_sigma_m"]);
  m.altimeter_tie_break_separation = num(j["altimeter_tie_break_separation"]);
  m.gnss_bias_limit_sigmas = num(j["gnss_bias_limit_sigmas"]);
  m.altimeter_bias_limit_sigmas = num(j["altimeter_bias_limit_sigmas"]);
  m.nis_window = j["nis_window"].as_int();
  m.gnss_nis_limit = num(j["gnss_nis_limit"]);
  m.altimeter_nis_limit = num(j["altimeter_nis_limit"]);
  return m;
}

template <std::size_t N>
void doubles(const Json& j, std::array<double, N>& out) {
  for (std::size_t i = 0; i < N; ++i) {
    out.at(i) = num(j[i]);
  }
}

template <typename T, std::size_t N>
void counts(const Json& j, std::array<T, N>& out) {
  for (std::size_t i = 0; i < N; ++i) {
    out.at(i) = static_cast<T>(j[i].as_u64());
  }
}

template <std::size_t N>
void flags(const Json& j, std::array<bool, N>& out) {
  for (std::size_t i = 0; i < N; ++i) {
    out.at(i) = j[i].as_bool();
  }
}

/// One SensorFrame of the vector (every per-unit wire field the filter reads).
msgs::SensorFrame packet_from_json(const Json& j) {
  msgs::SensorFrame f;
  doubles(j["imu_specific_force_mps2"], f.imu_specific_force_mps2);
  doubles(j["imu_angular_rate_radps"], f.imu_angular_rate_radps);
  flags(j["imu_valid"], f.imu_valid);
  counts(j["imu_count"], f.imu_count);
  doubles(j["gnss_position_m"], f.gnss_position_m);
  doubles(j["gnss_velocity_mps"], f.gnss_velocity_mps);
  flags(j["gnss_valid"], f.gnss_valid);
  counts(j["gnss_fix_count"], f.gnss_fix_count);
  counts(j["gnss_time_met_us"], f.gnss_time_met_us);
  doubles(j["altimeter_range_m"], f.altimeter_range_m);
  flags(j["altimeter_valid"], f.altimeter_valid);
  counts(j["altimeter_count"], f.altimeter_count);
  counts(j["altimeter_time_met_us"], f.altimeter_time_met_us);
  if (j.has("leg_contact")) {
    flags(j["leg_contact"], f.leg_contact);
  }
  return f;
}

msgs::PacketMeta meta_from_json(const Json& j) {
  msgs::PacketMeta m;
  m.tick = j["tick"].as_u64();
  m.met_us = j["met_us"].as_u64();
  return m;
}

/// Identical values: equal, or both NaN.
bool same(double a, double b) { return a == b || (std::isnan(a) && std::isnan(b)); }

std::string_view event_name(msgs::InfoCode code) {
  switch (code) {
    case msgs::InfoCode::kSensorIsolated:
      return "SENSOR_ISOLATED";
    case msgs::InfoCode::kGnssCalibrated:
      return "GNSS_CALIBRATED";
    case msgs::InfoCode::kNavMonitorChange:
      return "NAV_MONITOR_CHANGE";
    default:
      return "?";
  }
}

/// The management record against the reference's, field by field and exactly (section 12.9).
std::string compare_management(const nav::ManagementRecord& r, const Json& e) {
  std::ostringstream fail;
  for (std::size_t k = 0; k < 3; ++k) {
    if (static_cast<std::uint64_t>(r.set_status.at(k)) != e["set_status"][k].as_u64()) {
      fail << " set_status[" << k << "] " << static_cast<int>(r.set_status.at(k)) << " != "
           << e["set_status"][k].as_u64();
    }
    for (std::size_t u = 0; u < 3; ++u) {
      const auto health = static_cast<std::uint64_t>(r.health.at(k).at(u));
      if (health != e["health"][k][u].as_u64()) {
        fail << " health[" << k << "][" << u << "] " << health << " != "
             << e["health"][k][u].as_u64();
      }
      const auto reason = static_cast<std::uint64_t>(r.isolation.at(k).at(u));
      if (reason != e["isolation"][k][u].as_u64()) {
        fail << " isolation[" << k << "][" << u << "] " << reason;
      }
      const double stat = num(e["statistic"][k][u]);
      if (!same(r.statistic.at(k).at(u), stat)) {
        fail << " statistic[" << k << "][" << u << "] " << r.statistic.at(k).at(u)
             << " != " << stat;
      }
      if (r.excluded.at(k).at(u) != e["excluded"][k][u].as_u64()) {
        fail << " excluded[" << k << "][" << u << "] " << r.excluded.at(k).at(u);
      }
      const double cal = num(e["gnss_calibration_m"][k][u]);
      if (!same(r.gnss_calibration_m.at(k).at(u), cal)) {
        fail << " gnss_calibration_m[" << k << "][" << u << "] "
             << r.gnss_calibration_m.at(k).at(u) << " != " << cal;
      }
    }
  }
  if (r.gnss_calibrated != e["gnss_calibrated"].as_bool()) {
    fail << " gnss_calibrated";
  }
  if (r.monitor_flags != e["monitor_flags"].as_u64()) {
    fail << " monitor_flags " << static_cast<int>(r.monitor_flags);
  }
  const Json& events = e["events"];
  const auto mine = r.frame_events();
  if (mine.size() != events.size()) {
    fail << " " << mine.size() << " events, expected " << events.size();
  } else {
    for (std::size_t i = 0; i < mine.size(); ++i) {
      if (event_name(mine[i].code) != events[i][0].as_string() ||
          !same(mine[i].value, num(events[i][1]))) {
        fail << " event " << i << " " << event_name(mine[i].code) << " " << mine[i].value;
      }
    }
  }
  const Json& f = e["fused"];
  const nav::Frame& g = r.fused;
  for (std::size_t i = 0; i < 3; ++i) {
    if (!same(g.imu_specific_force_mps2.at(i), num(f["imu_specific_force_mps2"][i])) ||
        !same(g.imu_angular_rate_radps.at(i), num(f["imu_angular_rate_radps"][i])) ||
        !same(g.gnss_position_m.at(i), num(f["gnss_position_m"][i])) ||
        !same(g.gnss_velocity_mps.at(i), num(f["gnss_velocity_mps"][i]))) {
      fail << " fused vector component " << i;
    }
  }
  if (g.imu_valid != f["imu_valid"].as_bool() || g.gnss_valid != f["gnss_valid"].as_bool() ||
      g.altimeter_valid != f["altimeter_valid"].as_bool() ||
      g.gnss_fix_count != f["gnss_fix_count"].as_u64() ||
      g.gnss_time_met_us != f["gnss_time_met_us"].as_u64() ||
      g.altimeter_count != f["altimeter_count"].as_u64() ||
      g.altimeter_time_met_us != f["altimeter_time_met_us"].as_u64() ||
      !same(g.altimeter_range_m, num(f["altimeter_range_m"]))) {
    fail << " fused scalar fields";
  }
  return fail.str();
}

class ManagementReference : public ::testing::Test {
 protected:
  static void SetUpTestSuite() {
    vector_ = std::make_unique<Json>(Json::parse(
        test::read_text(test::repo_path("interface/nav/reference_vector_mm.json"))));
  }
  static void TearDownTestSuite() { vector_.reset(); }
  static const Json& vec() { return *vector_; }

 private:
  static std::unique_ptr<Json> vector_;
};
std::unique_ptr<Json> ManagementReference::vector_;

/// Section 8.3's tolerances (the values of interface/nav/reference_vector.json).
constexpr double kStateTol = 1e-9;
constexpr double kQuatTol = 1e-9;
constexpr double kCovTol = 1e-9;

// FDIR-2 (docs/fdir.md): every case of the management reference vector replays with every
// management record identical and the filter's records within section 8.3.
TEST_F(ManagementReference, EveryCaseMatchesTheReference) {
  const Json& cases = vec()["cases"];
  ASSERT_EQ(cases.size(), 5U);
  std::size_t events_seen = 0;
  for (std::size_t c = 0; c < cases.size(); ++c) {
    const Json& kase = cases[c];
    const std::string& name = kase["name"].as_string();
    nav::Params params = test::params_from_json(kase["params"]);
    params.management = management_from_json(kase["management"]);
    ASSERT_TRUE(params.management.enabled) << name;
    const auto filter = std::make_unique<nav::ManagedFilter>(params);
    const Json& frames = kase["frames"];
    const Json& mgmt = kase["expected"]["management"];
    const Json& navs = kase["expected"]["nav"];
    ASSERT_EQ(frames.size(), mgmt.size()) << name;
    test::Agreement agreement;
    std::size_t failures = 0;
    std::size_t next_nav = 0;
    for (std::size_t k = 0; k < frames.size() && failures < 5; ++k) {
      const nav::Record& rec =
          filter->step(packet_from_json(frames[k]), meta_from_json(frames[k]));
      std::string fail = compare_management(filter->management(), mgmt[k]);
      events_seen += filter->management().event_count;
      if (next_nav < navs.size() && navs[next_nav]["frame"].as_u64() == k) {
        fail += test::compare(rec, navs[next_nav], kStateTol, kQuatTol, kCovTol, agreement);
        ++next_nav;
      }
      if (!fail.empty()) {
        ++failures;
        ADD_FAILURE() << name << " frame " << k << ":" << fail;
      }
    }
    EXPECT_EQ(failures, 0U) << name;
    EXPECT_EQ(next_nav, navs.size()) << name;
    std::cout << "[ mm      ] " << name << ": " << frames.size()
              << " frames, largest normalized difference: state " << agreement.state
              << ", quaternion " << agreement.quaternion << ", covariance "
              << agreement.covariance << "\n";
  }
  std::size_t want = 0;
  for (std::size_t c = 0; c < cases.size(); ++c) {
    want += cases[c]["expected"]["events"].size();
  }
  EXPECT_EQ(events_seen, want);
}

// --- Pins for the mutants the #35 review left alive -----------------------------------------

/// The vector's case `name`, with its params and management, and a fresh managed filter.
struct VectorCase {
  nav::Params params;
  const Json* frames = nullptr;
};

VectorCase vector_case(const Json& v, std::string_view name) {
  const Json& cases = v["cases"];
  for (std::size_t c = 0; c < cases.size(); ++c) {
    if (cases[c]["name"].as_string() == name) {
      VectorCase out;
      out.params = test::params_from_json(cases[c]["params"]);
      out.params.management = management_from_json(cases[c]["management"]);
      out.frames = &cases[c]["frames"];
      return out;
    }
  }
  ADD_FAILURE() << "no case " << name;
  return {};
}

// Section 12.1: an ignored frame (its MET not after the last processed one) changes nothing and
// raises nothing, even right after a frame that raised events: its record repeats the previous
// one without its events, so a repeated frame never sends SENSOR_ISOLATED twice.
TEST_F(ManagementReference, AnIgnoredFrameAfterEventsRaisesNone) {
  const VectorCase vc = vector_case(vec(), "main");
  const Json& frames = *vc.frames;
  const auto filter = std::make_unique<nav::ManagedFilter>(vc.params);
  std::size_t repeated = 0;
  for (std::size_t k = 0; k < frames.size(); ++k) {
    const msgs::SensorFrame packet = packet_from_json(frames[k]);
    const msgs::PacketMeta meta = meta_from_json(frames[k]);
    (void)filter->step(packet, meta);
    if (filter->management().event_count == 0) {
      continue;
    }
    const nav::ManagementRecord before = filter->management();
    const auto state_before = nav::encode_record(filter->record());
    (void)filter->step(packet, meta);  // the same frame again: ignored
    const nav::ManagementRecord& after = filter->management();
    EXPECT_EQ(after.event_count, 0U) << "frame " << k;
    EXPECT_EQ(after.set_status, before.set_status);
    EXPECT_EQ(after.health, before.health);
    EXPECT_EQ(after.isolation, before.isolation);
    EXPECT_EQ(after.excluded, before.excluded);
    EXPECT_EQ(after.monitor_flags, before.monitor_flags);
    EXPECT_EQ(after.fused.imu_specific_force_mps2, before.fused.imu_specific_force_mps2);
    EXPECT_EQ(after.fused.gnss_fix_count, before.fused.gnss_fix_count);
    EXPECT_EQ(after.fused.altimeter_count, before.fused.altimeter_count);
    EXPECT_EQ(nav::encode_record(filter->record()), state_before) << "frame " << k;
    ++repeated;
  }
  EXPECT_GE(repeated, 5U);  // the case's isolations, calibration and monitor changes
}

// Section 12.8: an innovation monitor judges only a full window. With the limits at 0 every
// window mean is beyond them, so each flag sets exactly on the frame whose gated update fills
// its window, never before.
TEST_F(ManagementReference, TheInnovationMonitorsWaitForAFullWindow) {
  VectorCase vc = vector_case(vec(), "main");
  vc.params.management.gnss_nis_limit = 0.0;
  vc.params.management.altimeter_nis_limit = 0.0;
  const auto window = static_cast<std::size_t>(vc.params.management.nis_window);
  const Json& frames = *vc.frames;
  const auto filter = std::make_unique<nav::ManagedFilter>(vc.params);
  std::size_t gnss_updates = 0;
  std::size_t alt_updates = 0;
  std::size_t gnss_set_at = 0;
  std::size_t alt_set_at = 0;
  for (std::size_t k = 0; k < frames.size(); ++k) {
    (void)filter->step(packet_from_json(frames[k]), meta_from_json(frames[k]));
    for (const nav::GatedUpdate& g : filter->filter().gated_updates()) {
      ++(g.kind == nav::GatedUpdate::Kind::kGnssPosition ? gnss_updates : alt_updates);
    }
    const std::uint8_t flags = filter->management().monitor_flags;
    EXPECT_EQ((flags & nav::kGnssNisFlag) != 0, gnss_updates >= window) << "frame " << k;
    EXPECT_EQ((flags & nav::kAltimeterNisFlag) != 0, alt_updates >= window) << "frame " << k;
    if (gnss_set_at == 0 && (flags & nav::kGnssNisFlag) != 0) {
      gnss_set_at = k;
    }
    if (alt_set_at == 0 && (flags & nav::kAltimeterNisFlag) != 0) {
      alt_set_at = k;
    }
  }
  EXPECT_GT(gnss_set_at, 0U);
  EXPECT_GT(alt_set_at, 0U);
}

// Section 12.2: the plausible range is the part's range widened by 6 x (noise sigma + bias
// sigma), the noise per sample (density x sqrt(100 Hz)). nav.md gives the altimeter's:
// -0.24 m to 100.24 m.
TEST_F(ManagementReference, TheRangeLimitsWidenTheRangesBySixSigma) {
  const VectorCase vc = vector_case(vec(), "main");
  const nav::ManagementParams& m = vc.params.management;
  const nav::RangeLimits r = nav::range_limits(m);
  EXPECT_NEAR(r.altimeter_low, -0.24, 1e-12);
  EXPECT_NEAR(r.altimeter_high, 100.24, 1e-12);
  const double root_rate = std::sqrt(100.0);
  EXPECT_DOUBLE_EQ(r.accel, m.accel_range_mps2 + (6.0 * ((m.accel_noise_density_mps2_rthz *
                                                          root_rate) +
                                                         m.accel_bias_instability_mps2)));
  EXPECT_DOUBLE_EQ(r.gyro, m.gyro_range_radps + (6.0 * ((m.gyro_noise_density_radps_rthz *
                                                        root_rate) +
                                                       m.gyro_bias_instability_radps)));
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_DOUBLE_EQ(r.gnss_position.at(i),
                     m.gnss_position_range_m +
                         (6.0 * (m.gnss_position_sigma_m.at(i) + m.gnss_position_bias_sigma_m.at(i))));
  }
  EXPECT_DOUBLE_EQ(r.gnss_velocity, m.gnss_velocity_range_mps + (6.0 * m.gnss_velocity_sigma_mps));
}

// FDIR-3 (docs/fdir.md) at the estimator: on every frame of the vector's main case the backup
// reads the fused frame, including the frame on which management fused no IMU sample (the
// backup's IMU is then invalid too), after the GNSS and altimeter isolations, and once every
// altimeter and every receiver is isolated (from frame 900 and 950 all of them read NaN): the
// backup then applies no altimeter sample and takes no new fix.
TEST_F(ManagementReference, TheBackupReadsTheFusedFrameOnEveryFrame) {
  const VectorCase vc = vector_case(vec(), "main");
  const Json& frames = *vc.frames;
  const VehicleConfig vehicle = testing::repo_vehicle();
  const auto est = std::make_unique<NavEstimator>(vehicle, testing::repo_fsw_config().estimator,
                                                  vc.params);
  constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
  constexpr std::size_t kAltimetersOut = 900;
  constexpr std::size_t kReceiversOut = 950;
  std::uint32_t last_alt_count = 0;
  std::size_t no_imu_frames = 0;
  std::size_t mismatches = 0;
  std::uint32_t fix_count_out = 0;
  for (std::size_t k = 0; k < frames.size(); ++k) {
    msgs::SensorFrame packet = packet_from_json(frames[k]);
    if (k >= kAltimetersOut) {
      packet.altimeter_range_m.fill(kNan);
    }
    if (k >= kReceiversOut) {
      packet.gnss_position_m.fill(kNan);
    }
    est->update(packet, meta_from_json(frames[k]), 0.01);
    const SensorSample& in = est->backup_input();
    const nav::Frame& f = est->management().fused;
    bool ok = in.imu_valid == f.imu_valid &&
              (!f.imu_valid || (in.imu_specific_force_mps2 == f.imu_specific_force_mps2 &&
                                in.imu_angular_rate_radps == f.imu_angular_rate_radps));
    ok = ok && in.gnss_valid == f.gnss_valid && in.gnss_fix_count == f.gnss_fix_count &&
         in.gnss_position_m == f.gnss_position_m && in.gnss_velocity_mps == f.gnss_velocity_mps;
    const bool new_alt = f.altimeter_valid && f.altimeter_count != last_alt_count;
    last_alt_count = f.altimeter_count;
    ok = ok && in.altimeter_valid == new_alt &&
         (!new_alt || in.altimeter_range_m == f.altimeter_range_m);
    mismatches += ok ? 0U : 1U;
    no_imu_frames += f.imu_valid ? 0U : 1U;
    if (k == kReceiversOut + 10) {
      fix_count_out = in.gnss_fix_count;
    }
    if (k >= kAltimetersOut + 5) {
      EXPECT_FALSE(in.altimeter_valid) << "frame " << k;
    }
    if (k > kReceiversOut + 10) {
      EXPECT_EQ(in.gnss_fix_count, fix_count_out) << "frame " << k;
    }
  }
  const nav::ManagementRecord& m = est->management();
  EXPECT_EQ(mismatches, 0U);
  EXPECT_GE(no_imu_frames, 1U);
  for (std::size_t u = 0; u < 3; ++u) {
    EXPECT_EQ(m.health.at(1).at(u), msgs::UnitHealth::kIsolated) << "receiver " << u;
    EXPECT_EQ(m.health.at(2).at(u), msgs::UnitHealth::kIsolated) << "altimeter " << u;
  }
}

/// The stage-2 reference vector's single-unit frames as SensorFrames (A, B and C alike).
msgs::SensorFrame replicated(const nav::Frame& f) {
  SensorSample s;
  s.imu_specific_force_mps2 = f.imu_specific_force_mps2;
  s.imu_angular_rate_radps = f.imu_angular_rate_radps;
  s.imu_valid = f.imu_valid;
  s.gnss_position_m = f.gnss_position_m;
  s.gnss_velocity_mps = f.gnss_velocity_mps;
  s.gnss_valid = f.gnss_valid;
  s.gnss_fix_count = f.gnss_fix_count;
  s.gnss_time_met_us = f.gnss_time_met_us;
  s.altimeter_range_m = f.altimeter_range_m;
  s.altimeter_valid = f.altimeter_valid;
  s.altimeter_count = f.altimeter_count;
  s.altimeter_time_met_us = f.altimeter_time_met_us;
  return replicate_units(s);
}

// FDIR-1: with management off, the managed filter is the stage-2 filter on unit A, bit for
// bit, over the whole stage-2 reference vector; its health fields read NOT_MANAGED.
TEST(ManagementOff, IsTheStage2FilterBitForBit) {
  const Json v =
      Json::parse(test::read_text(test::repo_path("interface/nav/reference_vector.json")));
  const nav::Params params = test::params_from_json(v["params"]);
  ASSERT_FALSE(params.management.enabled);
  const auto plain = std::make_unique<nav::NavFilter>(params);
  const auto managed = std::make_unique<nav::ManagedFilter>(params);
  ASSERT_FALSE(managed->managed());
  const Json& frames = v["frames"];
  for (std::size_t i = 0; i < frames.size(); ++i) {
    const nav::Frame f = test::frame_from_json(frames[i]);
    msgs::PacketMeta meta;
    meta.tick = f.tick;
    meta.met_us = f.met_us;
    // Units B and C differ from A: management off reads unit A only.
    msgs::SensorFrame packet = replicated(f);
    for (std::size_t u = 1; u < 3; ++u) {
      packet.imu_specific_force_mps2.at(3 * u) += 1.0;
      packet.altimeter_range_m.at(u) = std::numeric_limits<double>::quiet_NaN();
    }
    const auto a = nav::encode_record(plain->step(f));
    const auto b = nav::encode_record(managed->step(packet, meta));
    ASSERT_EQ(a, b) << "frame " << i;
    const nav::ManagementRecord& m = managed->management();
    ASSERT_EQ(m.event_count, 0U);
    ASSERT_EQ(m.set_status.at(0), msgs::SensorSetStatus::kNotManaged);
    ASSERT_EQ(m.health.at(1).at(2), msgs::UnitHealth::kNotManaged);
  }
}

}  // namespace
}  // namespace hoverslam
