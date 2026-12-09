#pragma once

// The heights of the abort's lower-height rule (docs/fdir.md section 4.3): the base height
// that the fused GNSS fix and the fused altimeter sample each give on their own, through the
// estimate's attitude.

#include <array>
#include <cmath>
#include <cstddef>
#include <optional>

#include "hoverslam/config.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/sensor_units.hpp"
#include "hoverslam/state_access.hpp"

namespace hoverslam {

/// Base height from the fix: the antenna's height, less the antenna's and the CoM's lever arms
/// along the estimated attitude (the fused fix is referred to unit A's antenna, docs/nav.md
/// section 12.5). None without a valid, finite fix.
[[nodiscard]] inline std::optional<double> gnss_base_height_m(const SensorSample& s,
                                                              const Quat& attitude,
                                                              const VehicleConfig& v) noexcept {
  const double z = std::get<2>(s.gnss_position_m);
  if (!s.gnss_valid || !std::isfinite(z)) {
    return std::nullopt;
  }
  const double com_z = z - rotate(attitude, v.gnss_antenna_body_m).z;
  return com_z - (v.com_height_above_base_m * body_z_in_world(attitude).z);
}

/// Base height from the altimeter over flat ground at z = 0: the slant range along body -z
/// times the cosine of the tilt, less the mount's and the CoM's lever arms (the fused sample
/// is referred to unit A's mount, docs/nav.md section 12.6). None without a valid, finite,
/// non-negative range.
[[nodiscard]] inline std::optional<double> altimeter_base_height_m(
    const SensorSample& s, const Quat& attitude, const VehicleConfig& v) noexcept {
  const double range = s.altimeter_range_m;
  if (!s.altimeter_valid || !std::isfinite(range) || range < 0.0) {
    return std::nullopt;
  }
  const double cos_tilt = body_z_in_world(attitude).z;
  const double com_z = (range * cos_tilt) - rotate(attitude, v.altimeter_mount_body_m).z;
  return com_z - (v.com_height_above_base_m * cos_tilt);
}

/// The lower-height rule of the landing-here descents (docs/fdir.md section 4.3). Over the last
/// `height_disagree_fixes` new fixes with an altimeter height, it averages the GNSS-minus-
/// altimeter difference d. Once |d| passes `height_disagree_gate_m`, the rule holds for the
/// rest of the descent: the flown height is the lower of the estimate and the lower source,
/// h_alt + min(d, 0) (the altimeter's sample, shifted to the GNSS level when GNSS reads lower,
/// so that one noisy fix does not move it). The difference does not lag the descent, as a
/// window mean of either height would. Without an altimeter height the last offset holds.
/// Below `commit_height_m` (on the flown height) nothing changes the offset any more
/// (FDIR-14). The caller re-bases the guidance reference by every change of offset(), so the
/// switch moves the target and not the sink rate.
class AbortHeightRule {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).

 public:
  static constexpr std::size_t kMaxFixes = 50;

  explicit AbortHeightRule(const AbortConfig& config) noexcept : config_(config) {}

  /// Forgets the window and the offset: every descent to land here starts afresh.
  void reset() noexcept { *this = AbortHeightRule(config_); }

  /// One cycle of a landing-here descent. `gnss_new` is the fix's base height on a cycle with
  /// a new fix (none otherwise), `altimeter` the altimeter's base height (none without a
  /// return), `estimate` the estimate's base height. Returns the offset to add to the estimate.
  double update(std::optional<double> gnss_new, std::optional<double> altimeter,
                double estimate) noexcept;

  [[nodiscard]] double offset() const noexcept { return offset_; }
  /// The gate has been passed in this descent.
  [[nodiscard]] bool engaged() const noexcept { return engaged_; }
  /// The window mean of GNSS minus altimeter (0 before the window is full).
  [[nodiscard]] double disagreement_m() const noexcept { return mean_; }

 private:
  AbortConfig config_;
  std::array<double, kMaxFixes> diffs_{};
  std::size_t count_ = 0;  ///< Entries in the window, at most height_disagree_fixes.
  std::size_t next_ = 0;   ///< Where the next difference goes.
  double mean_ = 0.0;
  bool engaged_ = false;
  bool committed_ = false;
  double offset_ = 0.0;
};

}  // namespace hoverslam
