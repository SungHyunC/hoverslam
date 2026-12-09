#include "hoverslam/config.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <toml++/toml.hpp>

#include "hoverslam/abort_height.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/nav/nav_filter.hpp"

namespace hoverslam {
namespace {

constexpr double kInf = std::numeric_limits<double>::infinity();
/// Smallest positive double: a strictly positive lower bound for Section::number.
constexpr double kTinyPositive = std::numeric_limits<double>::denorm_min();
constexpr double kHalfPi = 1.5707963267948966;
constexpr double kFrameRateHz = 100.0;  ///< SensorFrame rate (docs/icd.md section 5).
constexpr std::size_t kMaxPads = 16;
constexpr double kMaxPadDistanceM = 1000.0;
constexpr double kMaxZoneRadiusM = 50.0;

/// A TOML float, or a TOML integer converted to the nearest double, as Python's float() and
/// Rust's `as f64` read an integer literal in a float key (toml++'s value<double>() refuses one
/// beyond 2^53). Nothing for another type.
std::optional<double> number_value(const toml::node& node) {
  if (const std::optional<std::int64_t> i = node.value_exact<std::int64_t>(); i.has_value()) {
    return static_cast<double>(*i);
  }
  return node.value_exact<double>();
}

/// One TOML table read strictly: every key must be consumed exactly once and every
/// consumed key must exist with the right type. The first error wins.
class Section {
 public:
  Section(const toml::table* table, std::string path, std::optional<std::string>& error)
      : table_(table), path_(std::move(path)), error_(&error) {}

  void number(std::string_view key, double& out, double min = -kInf, double max = kInf) {
    const toml::node* node = take(key);
    if (node == nullptr) {
      return;
    }
    const std::optional<double> value = number_value(*node);
    if (!value.has_value()) {
      fail(key, "must be a number");
      return;
    }
    if (!std::isfinite(*value) || *value < min || *value > max) {
      fail(key, "out of range");
      return;
    }
    out = *value;
  }

  void integer(std::string_view key, int& out, int min, int max) {
    const toml::node* node = take(key);
    if (node == nullptr) {
      return;
    }
    const std::optional<std::int64_t> value = node->value_exact<std::int64_t>();
    if (!value.has_value()) {
      fail(key, "must be an integer");
      return;
    }
    if (*value < min || *value > max) {
      fail(key, "out of range");
      return;
    }
    out = static_cast<int>(*value);
  }

  void string(std::string_view key, std::string& out) {
    const toml::node* node = take(key);
    if (node == nullptr) {
      return;
    }
    const std::optional<std::string> value = node->value_exact<std::string>();
    if (!value.has_value()) {
      fail(key, "must be a string");
      return;
    }
    out = *value;
  }

  void vec3(std::string_view key, Vec3& out, double min = -kInf) {
    const toml::node* node = take(key);
    if (node == nullptr) {
      return;
    }
    const toml::array* arr = node->as_array();
    if (arr == nullptr || arr->size() != 3) {
      fail(key, "must be an array of 3 numbers");
      return;
    }
    std::array<double, 3> values{};
    std::size_t i = 0;
    for (const toml::node& item : *arr) {
      const std::optional<double> value = number_value(item);
      if (!value.has_value() || !std::isfinite(*value) || *value < min) {
        fail(key, "must be an array of 3 finite numbers in range");
        return;
      }
      element(values, i) = *value;
      ++i;
    }
    out = Vec3::from(values);
  }

  void boolean(std::string_view key, bool& out) {
    const toml::node* node = take(key);
    if (node == nullptr) {
      return;
    }
    const std::optional<bool> value = node->value_exact<bool>();
    if (!value.has_value()) {
      fail(key, "must be a boolean");
      return;
    }
    out = *value;
  }

  /// Array of kSensorUnits arrays of 3 finite numbers (one per sensor unit, unit A first).
  void vec3_per_unit(std::string_view key, std::array<Vec3, kSensorUnits>& out) {
    const toml::node* node = take(key);
    if (node == nullptr) {
      return;
    }
    const toml::array* arr = node->as_array();
    if (arr == nullptr || arr->size() != kSensorUnits) {
      fail(key, "must be an array of 3 arrays of 3 numbers");
      return;
    }
    std::array<Vec3, kSensorUnits> values{};
    std::size_t u = 0;
    for (const toml::node& unit : *arr) {
      const toml::array* inner = unit.as_array();
      if (inner == nullptr || inner->size() != 3) {
        fail(key, "must be an array of 3 arrays of 3 numbers");
        return;
      }
      std::array<double, 3> v{};
      std::size_t i = 0;
      for (const toml::node& item : *inner) {
        const std::optional<double> value = number_value(item);
        if (!value.has_value() || !std::isfinite(*value)) {
          fail(key, "must be an array of 3 arrays of 3 finite numbers");
          return;
        }
        element(v, i) = *value;
        ++i;
      }
      element(values, u) = Vec3::from(v);
      ++u;
    }
    out = values;
  }

  /// Array of tables `key` (`[[key]]`). A missing or non-array key is an error.
  [[nodiscard]] const toml::array* table_array(std::string_view key) {
    const toml::node* node = take(key);
    const toml::array* arr = node == nullptr ? nullptr : node->as_array();
    if (node != nullptr && (arr == nullptr || !arr->is_array_of_tables())) {
      fail(key, "must be an array of tables");
      return nullptr;
    }
    return arr;
  }

  /// Nested table `key`. A missing or non-table key is an error.
  [[nodiscard]] Section sub(std::string_view key) {
    const toml::node* node = take(key);
    const toml::table* table = node == nullptr ? nullptr : node->as_table();
    if (node != nullptr && table == nullptr) {
      fail(key, "must be a table");
    }
    return {table, qualified(key), *error_};
  }

  /// Reports the first key that was never consumed.
  void finish() {
    if (table_ == nullptr || error_->has_value()) {
      return;
    }
    for (const auto& [key, value] : *table_) {
      const std::string_view name = key.str();
      if (std::ranges::find(seen_, name) == seen_.end()) {
        *error_ = "unknown key '" + qualified(name) + "'";
        return;
      }
    }
  }

 private:
  [[nodiscard]] std::string qualified(std::string_view key) const {
    return path_.empty() ? std::string(key) : path_ + "." + std::string(key);
  }

  void fail(std::string_view key, std::string_view what) {
    if (!error_->has_value()) {
      *error_ = "'" + qualified(key) + "' " + std::string(what);
    }
  }

  const toml::node* take(std::string_view key) {
    if (table_ == nullptr) {
      return nullptr;  // The parent table is missing; that error is already reported.
    }
    seen_.push_back(key);
    const toml::node* node = table_->get(key);
    if (node == nullptr) {
      fail(key, "is missing");
    }
    return node;
  }

  const toml::table* table_;
  std::string path_;
  std::optional<std::string>* error_;
  std::vector<std::string_view> seen_;
};

/// Parses a TOML file, converting toml++ exceptions into an error message.
std::optional<std::string> parse(const std::string& path, toml::table& out) {
  try {
    out = toml::parse_file(path);
    return std::nullopt;
  } catch (const toml::parse_error& e) {
    return std::string(e.description()) + " (line " + std::to_string(e.source().begin.line) + ")";
  } catch (const std::exception& e) {
    return std::string(e.what());
  }
}

std::optional<std::string> prefixed(const std::string& path, std::optional<std::string> error) {
  if (error.has_value()) {
    return path + ": " + *error;
  }
  return std::nullopt;
}

void read_vehicle(Section& root, VehicleConfig& v) {
  Section vehicle = root.sub("vehicle");
  vehicle.string("name", v.name);
  vehicle.integer("schema_version", v.schema_version, VehicleConfig::kSchemaVersion,
                  VehicleConfig::kSchemaVersion);
  vehicle.finish();

  Section mass = root.sub("mass");
  mass.number("dry_kg", v.dry_mass_kg, 1.0);
  mass.number("propellant_kg", v.propellant_kg, 0.0);
  mass.number("propellant_reserve_kg", v.propellant_reserve_kg, 0.0);
  mass.finish();

  Section geometry = root.sub("geometry");
  geometry.number("diameter_m", v.diameter_m, 0.0);
  geometry.number("length_m", v.length_m, 0.0);
  geometry.number("com_height_above_base_m", v.com_height_above_base_m, 0.0);
  geometry.number("leg_footprint_radius_m", v.leg_footprint_radius_m, 0.0);
  geometry.integer("leg_count", v.leg_count, VehicleConfig::kMinLegs, VehicleConfig::kMaxLegs);
  geometry.number("first_leg_azimuth_rad", v.first_leg_azimuth_rad);
  geometry.finish();

  Section inertia = root.sub("inertia");
  inertia.vec3("dry_kg_m2", v.inertia_dry_kg_m2, 1e-6);
  inertia.vec3("full_kg_m2", v.inertia_full_kg_m2, 1e-6);
  inertia.finish();

  Section engine = root.sub("engine");
  engine.number("max_thrust_n", v.max_thrust_n, 1.0);
  engine.number("throttle_min", v.throttle_min, 0.0, 1.0);
  engine.number("throttle_max", v.throttle_max, 0.0, 1.0);
  engine.number("isp_s", v.isp_s, 1.0);
  engine.number("throttle_time_constant_s", v.throttle_time_constant_s, 0.0);
  engine.number("chamber_pressure_max_pa", v.chamber_pressure_max_pa, 1.0);
  engine.number("ignition_delay_s", v.ignition_delay_s, 0.0);
  engine.number("gimbal_limit_rad", v.gimbal_limit_rad, 0.0, 1.0);
  engine.number("gimbal_rate_limit_radps", v.gimbal_rate_limit_radps, 1e-6);
  engine.number("gimbal_time_constant_s", v.gimbal_time_constant_s, 0.0);
  engine.vec3("gimbal_point_body_m", v.gimbal_point_body_m);
  engine.finish();

  Section aero = root.sub("aero");
  aero.number("drag_coefficient", v.drag_coefficient, 0.0);
  aero.number("reference_area_m2", v.reference_area_m2, 0.0);
  aero.number("air_density_kgpm3", v.air_density_kgpm3, 0.0);
  aero.finish();

  Section environment = root.sub("environment");
  environment.number("g0_mps2", v.g0_mps2, 0.1);
  environment.finish();

  Section sensors = root.sub("sensors");
  Section imu = sensors.sub("imu");
  imu.number("gyro_noise_density_radps_rthz", v.gyro_noise_density_radps_rthz, 0.0);
  imu.number("gyro_bias_instability_radps", v.gyro_bias_instability_radps, 0.0);
  imu.number("accel_noise_density_mps2_rthz", v.accel_noise_density_mps2_rthz, 0.0);
  imu.number("accel_bias_instability_mps2", v.accel_bias_instability_mps2, 0.0);
  imu.number("gyro_range_radps", v.imu_gyro_range_radps, kTinyPositive);
  imu.number("accel_range_mps2", v.imu_accel_range_mps2, kTinyPositive);
  imu.vec3_per_unit("mount_body_m", v.imu_mount_body_m);
  imu.vec3_per_unit("misalignment_rad", v.imu_misalignment_rad);
  imu.finish();
  Section gnss = sensors.sub("gnss");
  gnss.number("rate_hz", v.gnss_rate_hz, 1e-3);
  gnss.vec3("position_sigma_m", v.gnss_position_sigma_m, 1e-6);
  gnss.number("velocity_sigma_mps", v.gnss_velocity_sigma_mps, 1e-6);
  gnss.vec3("position_bias_sigma_m", v.gnss_position_bias_sigma_m, 0.0);
  gnss.number("position_range_m", v.gnss_position_range_m, kTinyPositive);
  gnss.number("velocity_range_mps", v.gnss_velocity_range_mps, kTinyPositive);
  gnss.vec3_per_unit("antenna_body_m", v.gnss_antennas_body_m);
  Vec3 latency{};
  gnss.vec3("latency_s", latency, 0.0);
  v.gnss_latency_s = latency.to_array();
  gnss.finish();
  v.gnss_antenna_body_m = v.gnss_antennas_body_m[0];
  Section altimeter = sensors.sub("altimeter");
  altimeter.number("rate_hz", v.altimeter_rate_hz, 1e-3, kFrameRateHz);
  altimeter.number("max_range_m", v.altimeter_max_range_m, 0.0);
  altimeter.number("max_incidence_rad", v.altimeter_max_incidence_rad, 0.0, kHalfPi);
  altimeter.number("sigma_m", v.altimeter_sigma_m, 1e-6);
  altimeter.number("bias_sigma_m", v.altimeter_bias_sigma_m, 0.0);
  altimeter.number("dropout_probability", v.altimeter_dropout_probability, 0.0, 1.0);
  altimeter.vec3_per_unit("mount_body_m", v.altimeter_mounts_body_m);
  altimeter.finish();
  v.altimeter_mount_body_m = v.altimeter_mounts_body_m[0];
  Section legs = sensors.sub("legs");
  legs.number("closure_compression_m", v.leg_closure_compression_m, kTinyPositive);
  legs.finish();
  Section pressure = sensors.sub("chamber_pressure");
  pressure.number("sigma_pa", v.chamber_pressure_sigma_pa, 0.0);
  pressure.finish();
  sensors.finish();

  Section landing = root.sub("landing");
  landing.number("max_touchdown_speed_mps", v.max_touchdown_speed_mps, 0.0);
  landing.number("max_touchdown_lateral_mps", v.max_touchdown_lateral_mps, 0.0);
  landing.number("max_touchdown_tilt_rad", v.max_touchdown_tilt_rad, 0.0);
  landing.finish();
}

void read_fsw(Section& root, FswConfig& c) {
  Section ex = root.sub("executive");
  ex.number("cycle_budget_s", c.executive.cycle_budget_s, 1e-4, 1.0);
  ex.number("handshake_timeout_s", c.executive.handshake_timeout_s, 0.0);
  ex.number("lockstep_timeout_s", c.executive.lockstep_timeout_s, 0.01);
  ex.number("shutdown_linger_s", c.executive.shutdown_linger_s, 0.0, 5.0);
  ex.finish();

  Section replica = root.sub("replica");
  replica.number("lockstep_timeout_s", c.replica.lockstep_timeout_s, 0.01);
  replica.finish();

  Section est = root.sub("estimator");
  est.number("attitude_correction_tau_s", c.estimator.attitude_correction_tau_s, 0.01);
  est.number("accel_gate_mps2", c.estimator.accel_gate_mps2, 0.0);
  est.number("accel_process_sigma_mps2", c.estimator.accel_process_sigma_mps2, 1e-6);
  est.number("initial_position_sigma_m", c.estimator.initial_position_sigma_m, 1e-6);
  est.number("initial_velocity_sigma_mps", c.estimator.initial_velocity_sigma_mps, 1e-6);
  est.number("altimeter_min_cos_tilt", c.estimator.altimeter_min_cos_tilt, 0.0, 1.0);
  est.number("gnss_gate_chi2", c.estimator.gnss_gate_chi2, 1.0);
  est.number("altimeter_gate_chi2", c.estimator.altimeter_gate_chi2, 1.0);
  est.finish();

  Section att = root.sub("attitude");
  att.number("kp_per_s2", c.attitude.kp_per_s2, 0.0);
  att.number("kd_per_s", c.attitude.kd_per_s, 0.0);
  att.number("max_tilt_cmd_rad", c.attitude.max_tilt_cmd_rad, 0.0, 0.5);
  att.number("min_thrust_n", c.attitude.min_thrust_n, 1.0);
  att.number("trim_observer_radps", c.attitude.trim_observer_radps, 0.0, 2.0);
  att.number("trim_limit_rad", c.attitude.trim_limit_rad, 0.0, 0.1);
  att.finish();

  Section vert = root.sub("vertical");
  vert.number("kp_per_s2", c.vertical.kp_per_s2, 0.0);
  vert.number("ki_per_s3", c.vertical.ki_per_s3, 0.0);
  vert.number("kd_per_s", c.vertical.kd_per_s, 0.0);
  vert.number("integrator_limit_mps2", c.vertical.integrator_limit_mps2, 0.0);
  vert.number("accel_limit_mps2", c.vertical.accel_limit_mps2, 0.0);
  vert.number("min_cos_tilt", c.vertical.min_cos_tilt, 0.1, 1.0);
  vert.finish();

  Section hor = root.sub("horizontal");
  hor.number("kp_per_s2", c.horizontal.kp_per_s2, 0.0);
  hor.number("kd_per_s", c.horizontal.kd_per_s, 0.0);
  hor.number("accel_limit_mps2", c.horizontal.accel_limit_mps2, 0.0);
  hor.finish();

  Section gd = root.sub("guidance");
  gd.number("spool_up_s", c.guidance.spool_up_s, 0.0);
  gd.number("ascent_speed_mps", c.guidance.ascent_speed_mps, 0.01);
  gd.number("ascent_accel_mps2", c.guidance.ascent_accel_mps2, 0.01);
  gd.number("hover_capture_altitude_m", c.guidance.hover_capture_altitude_m, 0.0);
  gd.number("hover_capture_speed_mps", c.guidance.hover_capture_speed_mps, 0.0);
  gd.number("descent_speed_mps", c.guidance.descent_speed_mps, 0.01);
  gd.number("abort_descent_speed_mps", c.guidance.abort_descent_speed_mps, 0.01);
  gd.number("descent_gain_per_s", c.guidance.descent_gain_per_s, 0.0);
  gd.number("touchdown_speed_mps", c.guidance.touchdown_speed_mps, 0.01);
  gd.number("descent_accel_mps2", c.guidance.descent_accel_mps2, 0.01);
  gd.finish();

  Section td = root.sub("touchdown");
  td.number("height_m", c.touchdown.height_m, 0.0);
  td.number("speed_mps", c.touchdown.speed_mps, 0.0);
  td.integer("confirm_cycles", c.touchdown.confirm_cycles, 1, 1000);
  td.number("landed_settle_s", c.touchdown.landed_settle_s, 0.0);
  td.number("stall_height_m", c.touchdown.stall_height_m, 0.0, 5.0);
  td.number("stall_ref_below_m", c.touchdown.stall_ref_below_m, 0.05, 5.0);
  td.number("stall_time_s", c.touchdown.stall_time_s, 0.1, 10.0);
  td.number("stall_thrust_margin", c.touchdown.stall_thrust_margin, 0.0, 0.5);
  td.finish();

  Section ab = root.sub("abort");
  ab.number("arrest_enter_speed_mps", c.abort.arrest_enter_speed_mps, 0.0, 10.0);
  ab.number("arrest_exit_speed_mps", c.abort.arrest_exit_speed_mps, 0.01, 10.0);
  ab.number("arrest_timeout_s", c.abort.arrest_timeout_s, 0.1, 60.0);
  ab.number("arrest_gain_per_s", c.abort.arrest_gain_per_s, 0.01, 10.0);
  ab.number("arrest_accel_limit_mps2", c.abort.arrest_accel_limit_mps2, 0.1, 5.0);
  ab.number("arrest_max_tilt_rad", c.abort.arrest_max_tilt_rad, 0.01, 0.5);
  ab.number("arrest_descent_speed_mps", c.abort.arrest_descent_speed_mps, 0.01, 10.0);
  ab.number("arrest_descent_accel_mps2", c.abort.arrest_descent_accel_mps2, 0.01, 10.0);
  ab.integer("height_disagree_fixes", c.abort.height_disagree_fixes, 1,
             static_cast<int>(AbortHeightRule::kMaxFixes));
  ab.number("height_disagree_gate_m", c.abort.height_disagree_gate_m, 0.1, 100.0);
  ab.number("commit_height_m", c.abort.commit_height_m, 0.0, 100.0);
  ab.finish();

  Section f = root.sub("faults");
  f.number("max_tilt_rad", c.faults.max_tilt_rad, 0.0, 3.2);
  f.number("gnss_timeout_s", c.faults.gnss_timeout_s, 0.0);
  f.number("pressure_tolerance", c.faults.pressure_tolerance, 0.0);
  f.number("pressure_persist_s", c.faults.pressure_persist_s, 0.0);
  f.number("altimeter_check_below_m", c.faults.altimeter_check_below_m, 0.0);
  f.number("altimeter_persist_s", c.faults.altimeter_persist_s, 0.0);
  f.integer("imu_persist_cycles", c.faults.imu_persist_cycles, 1, 100);
  f.finish();

  // Stage 3 (docs/fdir.md section 10): declared and validated, read by no flight code yet.
  Section lg = root.sub("legs");
  lg.integer("debounce_cycles", c.legs.debounce_cycles, 1, 100);
  lg.number("stuck_closed_height_m", c.legs.stuck_closed_height_m, 0.0, 100.0);
  lg.number("stuck_closed_after_liftoff_s", c.legs.stuck_closed_after_liftoff_s, 0.0, 60.0);
  lg.integer("legs_required", c.legs.legs_required, 1, 8);
  lg.number("touchdown_disagree_s", c.legs.touchdown_disagree_s, 0.0, 10.0);
  lg.finish();

  Section dv = root.sub("divert");
  dv.number("gate_height_m", c.divert.gate_height_m, 1.0, 50.0);
  dv.number("gate_radius_m", c.divert.gate_radius_m, 0.01);
  dv.number("gate_speed_mps", c.divert.gate_speed_mps, 0.01);
  dv.number("gate_timeout_s", c.divert.gate_timeout_s, 0.0);
  dv.number("plan_throttle_min", c.divert.plan_throttle_min, 0.0, 1.0);
  dv.number("plan_throttle_max", c.divert.plan_throttle_max, 0.0, 1.0);
  dv.number("plan_max_tilt_rad", c.divert.plan_max_tilt_rad, 0.01, 0.5);
  dv.number("glide_slope_rad", c.divert.glide_slope_rad, 0.0, 1.5);
  dv.number("max_lateral_jerk_mps3", c.divert.max_lateral_jerk_mps3, 0.01);
  dv.number("thrust_lead_s", c.divert.thrust_lead_s, 0.0, 5.0);
  dv.number("tracker_max_tilt_rad", c.divert.tracker_max_tilt_rad, 0.01, 0.5);
  dv.integer("first_plan_handoff_cycles", c.divert.first_plan_handoff_cycles, 1, 1000);
  dv.integer("replan_handoff_cycles", c.divert.replan_handoff_cycles, 1, 1000);
  dv.integer("planner_stack_kib", c.divert.planner_stack_kib, 64, 8192);
  dv.integer("planner_nice", c.divert.planner_nice, 0, 19);
  dv.number("replan_period_s", c.divert.replan_period_s, 0.1);
  dv.number("launch_pad_margin_m", c.divert.launch_pad_margin_m, 0.0);
  dv.finish();
}

/// [attitude]: the trim observer at least kTrimObserverCrossoverRatio below the attitude
/// loop's crossover, where it costs at most 1.4 deg of phase margin (docs/fsw/README.md,
/// "Gimbal trim").
std::optional<std::string> check_attitude(const FswConfig& c) {
  const double wc = attitude_crossover_radps(c.attitude);
  if (c.attitude.trim_observer_radps * kTrimObserverCrossoverRatio > wc) {
    return "attitude.trim_observer_radps must be at most the attitude crossover (" +
           std::to_string(wc) + " rad/s from kp_per_s2 and kd_per_s) / " +
           std::to_string(static_cast<int>(kTrimObserverCrossoverRatio));
  }
  return std::nullopt;
}

/// Cross-checks of [divert] against the rest of fsw.toml.
std::optional<std::string> check_divert(const FswConfig& c) {
  const DivertSettings& d = c.divert;
  if (d.plan_throttle_min >= d.plan_throttle_max) {
    return "divert.plan_throttle_min must be below divert.plan_throttle_max";
  }
  if (d.plan_max_tilt_rad >= d.tracker_max_tilt_rad) {
    return "divert.plan_max_tilt_rad must be below divert.tracker_max_tilt_rad (the tracker "
           "needs tilt margin above the plan)";
  }
  if (d.tracker_max_tilt_rad >= c.faults.max_tilt_rad) {
    return "divert.tracker_max_tilt_rad must be below faults.max_tilt_rad (ATTITUDE_LIMIT)";
  }
  // The handoff must leave the planner its whole work bound at the stated unit time.
  const auto min_cycles = [&c](int units) {
    return static_cast<int>(std::ceil(units * kPlannerUnitBoundUs * 1e-6 /
                                      c.executive.cycle_budget_s));
  };
  if (d.first_plan_handoff_cycles < min_cycles(kFirstPlanMaxUnits) ||
      d.replan_handoff_cycles < min_cycles(kReplanMaxUnits)) {
    return "divert.first_plan_handoff_cycles and divert.replan_handoff_cycles must be at least " +
           std::to_string(min_cycles(kFirstPlanMaxUnits)) + " and " +
           std::to_string(min_cycles(kReplanMaxUnits)) + " (the plans' work bounds, " +
           std::to_string(kFirstPlanMaxUnits) + " and " + std::to_string(kReplanMaxUnits) +
           " units, at " + std::to_string(static_cast<int>(kPlannerUnitBoundUs)) +
           " us per unit)";
  }
  return std::nullopt;
}

/// Cross-checks of [abort] and the stall-touchdown keys against the rest of fsw.toml.
std::optional<std::string> check_abort(const FswConfig& c) {
  const AbortConfig& a = c.abort;
  if (a.arrest_exit_speed_mps >= a.arrest_enter_speed_mps) {
    return "abort.arrest_exit_speed_mps must be below abort.arrest_enter_speed_mps";
  }
  if (a.arrest_max_tilt_rad < c.attitude.max_tilt_cmd_rad) {
    return "abort.arrest_max_tilt_rad must be at least attitude.max_tilt_cmd_rad (the arrest "
           "brakes harder than the hover hold)";
  }
  if (a.arrest_max_tilt_rad >= c.faults.max_tilt_rad) {
    return "abort.arrest_max_tilt_rad must be below faults.max_tilt_rad (ATTITUDE_LIMIT)";
  }
  if (a.arrest_descent_speed_mps < c.guidance.touchdown_speed_mps ||
      a.arrest_descent_speed_mps > c.guidance.descent_speed_mps ||
      a.arrest_descent_speed_mps > c.guidance.abort_descent_speed_mps) {
    return "abort.arrest_descent_speed_mps must lie between guidance.touchdown_speed_mps and "
           "the DESCENT and ABORT descent speeds";
  }
  if (c.touchdown.stall_height_m <= c.touchdown.height_m) {
    return "touchdown.stall_height_m must be above touchdown.height_m";
  }
  return std::nullopt;
}

}  // namespace

double attitude_crossover_radps(const AttitudeConfig& a) noexcept {
  // |kp + j kd w| = w^2 for the normalised loop (kp + kd s) / s^2.
  const double kd2 = a.kd_per_s * a.kd_per_s;
  return std::sqrt(0.5 * (kd2 + std::sqrt((kd2 * kd2) + (4.0 * a.kp_per_s2 * a.kp_per_s2))));
}

std::optional<std::string> check_fsw_against_vehicle(const FswConfig& fsw,
                                                     const VehicleConfig& vehicle) {
  if (fsw.attitude.trim_limit_rad > kTrimLimitGimbalFraction * vehicle.gimbal_limit_rad) {
    return "attitude.trim_limit_rad must be at most half the gimbal limit (" +
           std::to_string(vehicle.gimbal_limit_rad) + " rad), so the PD keeps authority";
  }
  if (fsw.divert.plan_throttle_min < vehicle.throttle_min ||
      fsw.divert.plan_throttle_max > vehicle.throttle_max) {
    return "divert.plan_throttle_min and plan_throttle_max must lie inside the engine's "
           "throttle range [" +
           std::to_string(vehicle.throttle_min) + ", " + std::to_string(vehicle.throttle_max) + "]";
  }
  // The stalled-descent rule's thrust deficit must make a stall in the air impossible: in the
  // air the integrated deficit is the downward speed the vehicle gains, so a deficit of
  // margin g0 stall_time_s changes its vertical speed by more than the 2 speed_mps the
  // |vz| < speed_mps window allows.
  const TouchdownConfig& td = fsw.touchdown;
  if (td.stall_thrust_margin * vehicle.g0_mps2 * td.stall_time_s <= 2.0 * td.speed_mps) {
    return "touchdown.stall_thrust_margin x g0 x stall_time_s must exceed 2 x touchdown.speed_mps "
           "(a vehicle in the air cannot then meet the stalled-descent rule for stall_time_s)";
  }
  return std::nullopt;
}

Vec3 VehicleConfig::inertia_at(double mass_kg) const noexcept {
  const double span = propellant_kg;
  const double frac = span > 0.0 ? std::clamp((mass_kg - dry_mass_kg) / span, 0.0, 1.0) : 0.0;
  return inertia_dry_kg_m2 + ((inertia_full_kg_m2 - inertia_dry_kg_m2) * frac);
}

std::optional<std::string> load_vehicle_config(const std::string& path, VehicleConfig& out) {
  toml::table table;
  if (const auto error = parse(path, table); error.has_value()) {
    return prefixed(path, error);
  }
  // The schema first, so an old file says it is old rather than which key it lacks.
  if (const auto schema = table["vehicle"]["schema_version"].value_exact<std::int64_t>();
      schema.has_value() && *schema != VehicleConfig::kSchemaVersion) {
    std::string why = "unsupported vehicle.schema_version " + std::to_string(*schema) +
                      " (this build reads " + std::to_string(VehicleConfig::kSchemaVersion) + ")";
    if (*schema == 2) {
      why += ": schema 2 is no longer supported; the leg layout (leg_count, "
             "first_leg_azimuth_rad) moved from the scenario's [contact] to [geometry]";
    }
    return prefixed(path, why);
  }
  VehicleConfig v;
  std::optional<std::string> error;
  Section root(&table, "", error);
  read_vehicle(root, v);
  root.finish();
  if (!error.has_value() && v.throttle_min > v.throttle_max) {
    error = "engine.throttle_min exceeds engine.throttle_max";
  }
  if (!error.has_value() && v.altimeter_rate_hz > 0.0) {
    const double frames = kFrameRateHz / v.altimeter_rate_hz;
    if (std::abs(frames - std::round(frames)) > 1e-9) {
      error = "sensors.altimeter.rate_hz must divide the 100 Hz frame rate";
    }
  }
  // Values are finite here (Section::number rejects NaN and infinities).
  if (!error.has_value() &&
      (v.altimeter_max_incidence_rad <= 0.0 || v.altimeter_max_incidence_rad >= kHalfPi)) {
    error = "sensors.altimeter.max_incidence_rad must be in (0, pi/2)";
  }
  if (!error.has_value() && v.propellant_reserve_kg > v.propellant_kg) {
    error = "mass.propellant_reserve_kg exceeds mass.propellant_kg";
  }
  if (error.has_value()) {
    return prefixed(path, error);
  }
  out = std::move(v);
  return std::nullopt;
}

bool valid_site_name(std::string_view name) noexcept {
  if (name.empty() || name.size() > kMaxSiteNameLength) {
    return false;
  }
  const bool printable =
      std::ranges::all_of(name, [](char c) { return c >= '\x20' && c <= '\x7e'; });
  const bool not_all_spaces = std::ranges::any_of(name, [](char c) { return c != ' '; });
  return printable && not_all_spaces;
}

const Pad* SiteConfig::pad(std::uint8_t id) const noexcept {
  const auto it = std::ranges::find_if(pads, [id](const Pad& p) { return p.id == id; });
  return it == pads.end() ? nullptr : &*it;
}

namespace {

std::optional<std::string> validate_site(const SiteConfig& s) {
  const auto bad_name = [](const std::string& t) { return !valid_site_name(t); };
  const std::string name_rule = "must be 1 to " + std::to_string(kMaxSiteNameLength) +
                                " printable ASCII characters, not all spaces";
  if (bad_name(s.name)) {
    return "site.name " + name_rule;
  }
  if (s.pads.empty()) {
    return "no [[pad]]";
  }
  if (s.pads.size() > kMaxPads) {
    return std::to_string(s.pads.size()) + " pads, at most " + std::to_string(kMaxPads) +
           " allowed";
  }
  for (std::size_t i = 0; i < s.pads.size(); ++i) {
    const Pad& p = s.pads.at(i);
    const std::string which = "pad " + std::to_string(i + 1) + ": ";
    if (p.id == 0) {
      return which + "id 0 is reserved for \"no pad\"";
    }
    if (bad_name(p.name)) {
      std::string message = which;
      message += "name ";
      message += name_rule;
      return message;
    }
    if (std::abs(p.position_m.x) > kMaxPadDistanceM ||
        std::abs(p.position_m.y) > kMaxPadDistanceM) {
      return which + "position_m east and north must be within +/-1000 m";
    }
    if (p.position_m.z != 0.0) {
      return which + "position_m[2] must be 0 (flat ground plane z = 0)";
    }
    if (p.landing_zone_radius_m <= 0.0 || p.landing_zone_radius_m > kMaxZoneRadiusM) {
      return which + "landing_zone_radius_m must be in (0, 50]";
    }
    for (std::size_t j = 0; j < i; ++j) {
      const Pad& o = s.pads.at(j);
      if (o.id == p.id) {
        return "duplicate pad id " + std::to_string(p.id);
      }
      if (o.name == p.name) {
        return "duplicate pad name '" + p.name + "'";
      }
      const double d = hypot2(p.position_m.x - o.position_m.x, p.position_m.y - o.position_m.y);
      if (!(d > o.landing_zone_radius_m + p.landing_zone_radius_m)) {
        return "landing zones of pads " + std::to_string(o.id) + " and " + std::to_string(p.id) +
               " overlap";
      }
    }
  }
  const Pad* launch = s.pad(s.launch_pad_id);
  if (launch == nullptr) {
    return "site.launch_pad_id " + std::to_string(s.launch_pad_id) + " names no [[pad]]";
  }
  if (launch->position_m.x != 0.0 || launch->position_m.y != 0.0 || launch->position_m.z != 0.0) {
    return "launch pad " + std::to_string(launch->id) + " must be at the origin [0, 0, 0]";
  }
  return std::nullopt;
}

}  // namespace

std::optional<std::string> load_site_config(const std::string& path, SiteConfig& out) {
  toml::table table;
  if (const auto error = parse(path, table); error.has_value()) {
    return prefixed(path, error);
  }
  SiteConfig s;
  std::optional<std::string> error;
  Section root(&table, "", error);
  Section site = root.sub("site");
  site.string("name", s.name);
  site.integer("schema_version", s.schema_version, 1, 1);
  int launch_pad_id = 0;
  site.integer("launch_pad_id", launch_pad_id, 1, 255);
  s.launch_pad_id = static_cast<std::uint8_t>(launch_pad_id);
  site.finish();
  if (const toml::array* pads = root.table_array("pad"); pads != nullptr) {
    std::size_t i = 0;
    for (const toml::node& node : *pads) {
      Section ps(node.as_table(), "pad[" + std::to_string(i) + "]", error);
      Pad p;
      int id = 0;
      ps.integer("id", id, 1, 255);
      p.id = static_cast<std::uint8_t>(id);
      ps.string("name", p.name);
      ps.vec3("position_m", p.position_m);
      ps.number("landing_zone_radius_m", p.landing_zone_radius_m);
      ps.finish();
      s.pads.push_back(std::move(p));
      ++i;
    }
  }
  root.finish();
  if (!error.has_value()) {
    error = validate_site(s);
  }
  if (error.has_value()) {
    return prefixed(path, error);
  }
  out = std::move(s);
  return std::nullopt;
}

std::int64_t seconds_to_us(double seconds) noexcept {
  const double us = std::round(seconds * 1e6);  // std::round: halves away from 0
  // Saturates where the conversion would be undefined, as Rust's `as` does (NaN: 0). 2^63 is
  // exact in binary64, and every value in [-2^63, 2^63) converts.
  constexpr double kTwo63 = 9223372036854775808.0;
  if (std::isnan(us)) {
    return 0;
  }
  if (us >= kTwo63) {
    return std::numeric_limits<std::int64_t>::max();
  }
  if (us < -kTwo63) {
    return std::numeric_limits<std::int64_t>::min();
  }
  return static_cast<std::int64_t>(us);
}

namespace {

constexpr double kPi = std::numbers::pi;
/// Largest fusion.lag_frames: the nav filter's epoch buffer holds that many frames.
constexpr int kMaxLagFrames = static_cast<int>(nav::kMaxLagFrames);
/// Largest fusion.max_gnss_latency_s and fusion.gnss_outage_degraded_s (docs/nav.md section 9.2),
/// checked before seconds_to_us converts them.
constexpr double kMaxDurationS = 3600.0;

/// Strictly positive and finite: the lower bound of Section::number is inclusive.
constexpr double kTiny = std::numeric_limits<double>::denorm_min();

/// The management and monitor sections (docs/nav.md section 9.2), the same checks as
/// crates/hs-navcfg and tools/nav.
void read_nav_management(Section& root, NavConfig& n) {
  constexpr int kMaxCount = kMaxManagementCount;
  Section m = root.sub("management");
  m.boolean("enabled", n.management.enabled);
  m.finish();
  Section i = root.sub("imu_management");
  i.integer("window_frames", n.imu_management.window_frames, 1, kMaxCount);
  i.number("accel_threshold_mps2", n.imu_management.accel_threshold_mps2, kTiny);
  i.number("gyro_threshold_radps", n.imu_management.gyro_threshold_radps, kTiny);
  i.integer("isolate_frames", n.imu_management.isolate_frames, 1, kMaxCount);
  i.integer("implausible_isolate_frames", n.imu_management.implausible_isolate_frames, 1,
            kMaxCount);
  i.number("set_change_misalignment_rad", n.imu_management.set_change_misalignment_rad, 0.0);
  i.finish();
  Section g = root.sub("gnss_management");
  g.integer("window_fixes", n.gnss_management.window_fixes, 1, kMaxCount);
  g.vec3("position_threshold_m", n.gnss_management.position_threshold_m, kTiny);
  g.number("velocity_threshold_mps", n.gnss_management.velocity_threshold_mps, kTiny);
  g.integer("isolate_fixes", n.gnss_management.isolate_fixes, 1, kMaxCount);
  g.integer("implausible_isolate_fixes", n.gnss_management.implausible_isolate_fixes, 1,
            kMaxCount);
  g.integer("calibration_fixes", n.gnss_management.calibration_fixes, 1, kMaxCount);
  g.vec3("calibration_limit_m", n.gnss_management.calibration_limit_m, kTiny);
  g.vec3("set_change_sigma_m", n.gnss_management.set_change_sigma_m, 0.0);
  g.number("tie_break_separation", n.gnss_management.tie_break_separation, kTiny, 1.0);
  g.finish();
  Section a = root.sub("altimeter_management");
  a.integer("window_samples", n.altimeter_management.window_samples, 1, kMaxCount);
  a.number("threshold_m", n.altimeter_management.threshold_m, kTiny);
  a.integer("isolate_samples", n.altimeter_management.isolate_samples, 1, kMaxCount);
  a.integer("implausible_isolate_samples", n.altimeter_management.implausible_isolate_samples,
            1, kMaxCount);
  a.number("set_change_sigma_m", n.altimeter_management.set_change_sigma_m, 0.0);
  a.number("tie_break_separation", n.altimeter_management.tie_break_separation, kTiny, 1.0);
  a.finish();
  Section mo = root.sub("monitor");
  mo.number("gnss_bias_limit_sigmas", n.monitor.gnss_bias_limit_sigmas, kTiny);
  mo.number("altimeter_bias_limit_sigmas", n.monitor.altimeter_bias_limit_sigmas, kTiny);
  mo.integer("nis_window", n.monitor.nis_window, 1, kMaxCount);
  mo.number("gnss_nis_limit", n.monitor.gnss_nis_limit, kTiny);
  mo.number("altimeter_nis_limit", n.monitor.altimeter_nis_limit, kTiny);
  mo.finish();
}

void read_nav(Section& root, NavConfig& n) {
  Section nav = root.sub("nav");
  nav.integer("schema_version", n.schema_version, 3, 3);
  nav.finish();
  Section a = root.sub("alignment");
  a.integer("frames", n.alignment.frames, 1, 10000);
  a.number("initial_yaw_rad", n.alignment.initial_yaw_rad, -kPi, kPi);
  a.vec3("position_sigma_m", n.alignment.position_sigma_m, kTiny);
  a.number("velocity_sigma_mps", n.alignment.velocity_sigma_mps, kTiny);
  a.number("tilt_sigma_rad", n.alignment.tilt_sigma_rad, kTiny);
  a.number("yaw_sigma_rad", n.alignment.yaw_sigma_rad, kTiny);
  a.vec3("gnss_bias_sigma_m", n.alignment.gnss_bias_sigma_m, kTiny);
  a.number("altimeter_bias_sigma_m", n.alignment.altimeter_bias_sigma_m, kTiny);
  a.finish();
  Section p = root.sub("process");
  p.number("accel_bias_random_walk_mps2_rts", n.process.accel_bias_random_walk_mps2_rts, kTiny);
  p.number("gyro_bias_random_walk_radps_rts", n.process.gyro_bias_random_walk_radps_rts, kTiny);
  // 0 makes the bias a random constant (docs/nav.md section 3.4).
  p.number("gnss_bias_random_walk_m_rts", n.process.gnss_bias_random_walk_m_rts, 0.0);
  p.number("altimeter_bias_random_walk_m_rts", n.process.altimeter_bias_random_walk_m_rts, 0.0);
  p.finish();
  Section f = root.sub("fusion");
  f.integer("lag_frames", n.fusion.lag_frames, 1, kMaxLagFrames);
  f.number("max_gnss_latency_s", n.fusion.max_gnss_latency_s, 0.0, kMaxDurationS);
  f.number("gnss_outage_degraded_s", n.fusion.gnss_outage_degraded_s, kTiny, kMaxDurationS);
  f.finish();
  Section g = root.sub("gating");
  g.number("gnss_position_chi2", n.gating.gnss_position_chi2, kTiny);
  g.number("gnss_velocity_chi2", n.gating.gnss_velocity_chi2, kTiny);
  g.number("altimeter_chi2", n.gating.altimeter_chi2, kTiny);
  g.number("zupt_chi2", n.gating.zupt_chi2, kTiny);
  g.finish();
  Section al = root.sub("altimeter");
  al.number("min_range_m", n.altimeter.min_range_m, 0.0);
  al.number("max_tilt_rad", n.altimeter.max_tilt_rad, kTiny, std::nextafter(kHalfPi, 0.0));
  al.finish();
  Section z = root.sub("zupt");
  z.integer("window_frames", n.zupt.window_frames, 1, std::numeric_limits<int>::max());
  z.number("max_specific_force_error_mps2", n.zupt.max_specific_force_error_mps2, kTiny);
  z.number("max_rate_radps", n.zupt.max_rate_radps, kTiny);
  z.number("max_base_height_m", n.zupt.max_base_height_m, kTiny);
  z.number("max_speed_mps", n.zupt.max_speed_mps, kTiny);
  z.number("sigma_mps", n.zupt.sigma_mps, kTiny);
  z.finish();
  Section r = root.sub("recovery");
  const int int_max = std::numeric_limits<int>::max();
  r.integer("gnss_reject_limit", n.recovery.gnss_reject_limit, 1, int_max);
  r.integer("altimeter_reject_limit", n.recovery.altimeter_reject_limit, 1, int_max);
  r.integer("confirm_fixes", n.recovery.confirm_fixes, 1, int_max);
  r.integer("max_imu_hold_frames", n.recovery.max_imu_hold_frames, 1, int_max);
  r.number("reset_attitude_sigma_rad", n.recovery.reset_attitude_sigma_rad, kTiny);
  r.finish();
  read_nav_management(root, n);
}

}  // namespace

std::optional<std::string> load_nav_config(const std::string& path, NavConfig& out) {
  toml::table table;
  if (const auto error = parse(path, table); error.has_value()) {
    return prefixed(path, error);
  }
  NavConfig n;
  std::optional<std::string> error;
  Section root(&table, "", error);
  read_nav(root, n);
  root.finish();
  if (!error.has_value()) {
    const std::int64_t have =
        static_cast<std::int64_t>(n.fusion.lag_frames - 1) * kNavFramePeriodUs;
    const std::int64_t need = seconds_to_us(n.fusion.max_gnss_latency_s);
    if (have < need) {
      error = "fusion.lag_frames = " + std::to_string(n.fusion.lag_frames) +
              " covers (lag_frames - 1) x " + std::to_string(kNavFramePeriodUs) +
              " us = " + std::to_string(have) +
              " us, less than fusion.max_gnss_latency_s = " + std::to_string(need) + " us";
    }
  }
  if (error.has_value()) {
    return prefixed(path, error);
  }
  out = n;
  return std::nullopt;
}

std::optional<std::string> load_fsw_config(const std::string& path, FswConfig& out) {
  toml::table table;
  if (const auto error = parse(path, table); error.has_value()) {
    return prefixed(path, error);
  }
  FswConfig c;
  std::optional<std::string> error;
  Section root(&table, "", error);
  read_fsw(root, c);
  root.finish();
  if (!error.has_value()) {
    error = check_attitude(c);
  }
  if (!error.has_value()) {
    error = check_divert(c);
  }
  if (!error.has_value()) {
    error = check_abort(c);
  }
  if (error.has_value()) {
    return prefixed(path, error);
  }
  out = c;
  return std::nullopt;
}

}  // namespace hoverslam
