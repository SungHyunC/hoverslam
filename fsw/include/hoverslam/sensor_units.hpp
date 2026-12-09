#pragma once
// One unit of each redundant sensor kind out of a SensorFrame.
//
// Since protocol 4 the SensorFrame carries three units (A, B, C) of the IMU, the GNSS
// receiver and the altimeter, unit-major (unit u, axis i at index 3u + i), and one touchdown
// switch per leg (docs/fdir.md section 3, docs/icd.md section 4). With nav.toml
// management.enabled = false fsw reads unit A only: the navigation filter through
// nav::make_frame and the stage-1 backup estimator and the flight computer through
// SensorSample, so stage-2 flights are unchanged bit for bit. With true, measurement
// management (docs/nav.md section 12, nav::ManagedFilter) fuses the units into the frame the
// filter and the backup read, and the flight computer's own checks (FDIR's IMU, GNSS and
// altimeter conditions, the tip-over evidence) read that fused frame too, so a fault that
// management isolates does not abort (docs/fdir.md section 4.1). The chamber pressure, the
// gimbal resolvers and the leg switches are not fused: unit A's view carries them.

#include <array>
#include <cstddef>
#include <cstdint>

#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"

namespace hoverslam {

/// The stage-2 single-sensor view of a SensorFrame: one unit of each kind, the leg
/// switches, the chamber pressure and the gimbal resolvers.
struct SensorSample {
  std::array<double, 3> imu_specific_force_mps2{};
  std::array<double, 3> imu_angular_rate_radps{};
  bool imu_valid = false;
  std::uint32_t imu_count = 0;
  std::array<double, 3> gnss_position_m{};
  std::array<double, 3> gnss_velocity_mps{};
  bool gnss_valid = false;
  std::uint32_t gnss_fix_count = 0;
  std::uint64_t gnss_time_met_us = 0;
  double altimeter_range_m = 0.0;
  bool altimeter_valid = false;
  std::uint32_t altimeter_count = 0;
  std::uint64_t altimeter_time_met_us = 0;
  decltype(msgs::SensorFrame::leg_contact) leg_contact{};
  double engine_chamber_pressure_pa = 0.0;
  std::array<double, 2> gimbal_angle_meas_rad{};
};

/// Units per sensor kind in a SensorFrame.
inline constexpr std::size_t kFrameUnits = 3;

/// Components 3u .. 3u + 2 of a unit-major per-unit vector field.
[[nodiscard]] constexpr std::array<double, 3> unit_vector(const std::array<double, 9>& a,
                                                          std::size_t unit) noexcept {
  return {element(a, 3 * unit), element(a, (3 * unit) + 1), element(a, (3 * unit) + 2)};
}

/// Unit `unit` (0 = A) of each kind out of `f`.
[[nodiscard]] constexpr SensorSample unit_view(const msgs::SensorFrame& f,
                                               std::size_t unit = 0) noexcept {
  SensorSample s;
  s.imu_specific_force_mps2 = unit_vector(f.imu_specific_force_mps2, unit);
  s.imu_angular_rate_radps = unit_vector(f.imu_angular_rate_radps, unit);
  s.imu_valid = element(f.imu_valid, unit);
  s.imu_count = element(f.imu_count, unit);
  s.gnss_position_m = unit_vector(f.gnss_position_m, unit);
  s.gnss_velocity_mps = unit_vector(f.gnss_velocity_mps, unit);
  s.gnss_valid = element(f.gnss_valid, unit);
  s.gnss_fix_count = element(f.gnss_fix_count, unit);
  s.gnss_time_met_us = element(f.gnss_time_met_us, unit);
  s.altimeter_range_m = element(f.altimeter_range_m, unit);
  s.altimeter_valid = element(f.altimeter_valid, unit);
  s.altimeter_count = element(f.altimeter_count, unit);
  s.altimeter_time_met_us = element(f.altimeter_time_met_us, unit);
  s.leg_contact = f.leg_contact;
  s.engine_chamber_pressure_pa = f.engine_chamber_pressure_pa;
  s.gimbal_angle_meas_rad = f.gimbal_angle_meas_rad;
  return s;
}

/// The SensorFrame whose units A, B and C all carry `s` (the stage-3 sim stub's layout).
[[nodiscard]] constexpr msgs::SensorFrame replicate_units(const SensorSample& s) noexcept {
  msgs::SensorFrame f;
  for (std::size_t u = 0; u < kFrameUnits; ++u) {
    for (std::size_t i = 0; i < 3; ++i) {
      element(f.imu_specific_force_mps2, (3 * u) + i) = element(s.imu_specific_force_mps2, i);
      element(f.imu_angular_rate_radps, (3 * u) + i) = element(s.imu_angular_rate_radps, i);
      element(f.gnss_position_m, (3 * u) + i) = element(s.gnss_position_m, i);
      element(f.gnss_velocity_mps, (3 * u) + i) = element(s.gnss_velocity_mps, i);
    }
    element(f.imu_valid, u) = s.imu_valid;
    element(f.imu_count, u) = s.imu_count;
    element(f.gnss_valid, u) = s.gnss_valid;
    element(f.gnss_fix_count, u) = s.gnss_fix_count;
    element(f.gnss_time_met_us, u) = s.gnss_time_met_us;
    element(f.altimeter_range_m, u) = s.altimeter_range_m;
    element(f.altimeter_valid, u) = s.altimeter_valid;
    element(f.altimeter_count, u) = s.altimeter_count;
    element(f.altimeter_time_met_us, u) = s.altimeter_time_met_us;
  }
  f.leg_contact = s.leg_contact;
  f.engine_chamber_pressure_pa = s.engine_chamber_pressure_pa;
  f.gimbal_angle_meas_rad = s.gimbal_angle_meas_rad;
  return f;
}

}  // namespace hoverslam
