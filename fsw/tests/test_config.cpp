#include <cstdio>
#include <filesystem>
#include <fstream>
#include <optional>
#include <regex>
#include <sstream>
#include <string>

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
  EXPECT_DOUBLE_EQ(v.max_touchdown_speed_mps, 2.0);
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
                 std::regex_replace(base, std::regex("schema_version = 1"), "schema_version = 2")),
      v);
  ASSERT_TRUE(error.has_value());

  error = load_vehicle_config(
      write_temp("vec.toml",
                 std::regex_replace(base, std::regex("antenna_body_m = \\[0.0, 0.0, 2.8\\]"),
                                    "antenna_body_m = [0.0, 2.8]")),
      v);
  ASSERT_TRUE(error.has_value());
  EXPECT_NE(error->find("array of 3"), std::string::npos) << *error;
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
