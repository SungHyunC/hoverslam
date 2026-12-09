#include "hoverslam/nav_estimator.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <tuple>

#include "hoverslam/config.hpp"
#include "hoverslam/estimator.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/nav/management.hpp"
#include "hoverslam/nav/nav_filter.hpp"
#include "hoverslam/sensor_units.hpp"

namespace hoverslam {
namespace {

/// The 100 Hz cycle: a filter step longer than this counts as an overrun in filter_time().
constexpr std::uint64_t kCycleNs = 10'000'000;

/// The counters a fused GNSS fix moves (docs/nav.md sections 4.4, 6.4 and 7.4).
constexpr std::array<nav::Counter, 5> kGnssFusionCounters{
    nav::Counter::kGnssPosAccepted, nav::Counter::kGnssPosRejected,
    nav::Counter::kGnssVelAccepted, nav::Counter::kGnssVelRejected, nav::Counter::kNavResets};

/// True if a filter step between the two counter snapshots fused a GNSS fix.
[[nodiscard]] bool gnss_fused(const nav::Counts& before, const nav::Counts& after) noexcept {
  return std::ranges::any_of(kGnssFusionCounters, [&](nav::Counter c) {
    const auto i = static_cast<std::size_t>(c);
    return element(after, i) != element(before, i);
  });
}

/// 1-sigma of error states first .. first + 2: square roots of the covariance diagonal.
[[nodiscard]] Vec3 sigma(const nav::Covariance& p, std::size_t first) noexcept {
  return Vec3{std::sqrt(p(first, first)), std::sqrt(p(first + 1, first + 1)),
              std::sqrt(p(first + 2, first + 2))};
}

/// The numbers guidance and control fly on (the sigmas are diagnostics), and the biases.
[[nodiscard]] bool finite(const NavState& s, const nav::State& x) noexcept {
  const auto all = [](const auto& v) {
    return std::ranges::all_of(v, [](double e) { return std::isfinite(e); });
  };
  return is_finite(s.position_m) && is_finite(s.velocity_mps) &&
         all(std::array{s.attitude.w, s.attitude.x, s.attitude.y, s.attitude.z}) &&
         is_finite(s.body_rate_radps) && is_finite(s.accel_world_mps2) && all(x.ba) && all(x.bg) &&
         all(x.bp) && std::isfinite(x.bh);
}

}  // namespace

NavEstimator::NavEstimator(const VehicleConfig& vehicle, const EstimatorConfig& backup,
                           const nav::Params& params) noexcept
    : filter_(params),
      backup_(vehicle, backup),
      filter_time_(kCycleNs),
      filter_gnss_time_(kCycleNs) {}

void NavEstimator::update(const msgs::SensorFrame& frame, const msgs::PacketMeta& meta,
                          double dt_s) noexcept {
  using Clock = std::chrono::steady_clock;
  const nav::Counts before = filter_.record().counts;
  const Clock::time_point t0 = Clock::now();
  const nav::Record& r = filter_.step(frame, meta);
  const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - t0);
  const auto ns = static_cast<std::uint64_t>(std::max<std::int64_t>(0, elapsed.count()));
  filter_time_.record(ns);
  if (gnss_fused(before, r.counts)) {
    filter_gnss_time_.record(ns);
  }
  // The backup is independent of the filter: stepping it after the filter changes nothing but
  // lets it read the frame management fused.
  backup_input_ = backup_sample(frame);
  backup_.update(backup_input_, dt_s);
  const nav::NavFilter& filter = filter_.filter();
  if (!filter.initialized()) {
    output_ = NavState{};
    finite_ = true;
    return;
  }
  const nav::State& x = r.state;
  output_.position_m = Vec3::from(x.p);
  output_.velocity_mps = Vec3::from(x.v);
  output_.attitude = Quat{std::get<0>(x.q), std::get<1>(x.q), std::get<2>(x.q), std::get<3>(x.q)};
  // The rate the last usable IMU sample measured, less the estimated gyro bias (docs/nav.md
  // section 3.1, step 1).
  output_.body_rate_radps = Vec3::from(filter.last_angular_rate()) - Vec3::from(x.bg);
  output_.accel_world_mps2 = Vec3::from(filter.output_accel());
  output_.position_sigma_m = sigma(r.covariance, nav::kPos);
  output_.velocity_sigma_mps = sigma(r.covariance, nav::kVel);
  output_.imu_outage_cycles = filter.imu_hold();
  output_.initialized = true;
  finite_ = finite(output_, x);
}

SensorSample NavEstimator::backup_sample(const msgs::SensorFrame& frame) noexcept {
  if (!filter_.managed()) {
    return unit_view(frame);
  }
  // The fused frame: the IMU sample of this frame, if management fused one; the latest fused
  // fix, which the backup takes once by its count; the fused altimeter sample only on the
  // frame that fused it (the backup applies a valid altimeter sample every frame; stage 2
  // re-applies unit A's held sample every frame instead, which is the same at the
  // repository's 100 Hz altimeter and weighs a slower one differently). The legs,
  // the chamber pressure and the gimbal are not managed sensors and come from the packet.
  const nav::Frame& f = filter_.fused();
  SensorSample s = unit_view(frame);
  s.imu_specific_force_mps2 = f.imu_specific_force_mps2;
  s.imu_angular_rate_radps = f.imu_angular_rate_radps;
  s.imu_valid = f.imu_valid;
  s.imu_count = 0;
  s.gnss_position_m = f.gnss_position_m;
  s.gnss_velocity_mps = f.gnss_velocity_mps;
  s.gnss_valid = f.gnss_valid;
  s.gnss_fix_count = f.gnss_fix_count;
  s.gnss_time_met_us = f.gnss_time_met_us;
  const bool new_altimeter = f.altimeter_valid && f.altimeter_count != backup_altimeter_count_;
  backup_altimeter_count_ = f.altimeter_count;
  s.altimeter_range_m = f.altimeter_range_m;
  s.altimeter_valid = new_altimeter;
  s.altimeter_count = f.altimeter_count;
  s.altimeter_time_met_us = f.altimeter_time_met_us;
  return s;
}

bool NavEstimator::filter_usable() const noexcept {
  const msgs::NavStatus s = filter_.filter().status();
  return finite_ && (s == msgs::NavStatus::kNominal || s == msgs::NavStatus::kDegraded);
}

bool NavEstimator::select(bool backup) noexcept {
  const bool before = on_backup_;
  on_backup_ = backup || !filter_usable();
  refresh_shown();
  return on_backup_ != before;
}

void NavEstimator::refresh_shown() noexcept {
  if (!error_.any()) {
    return;
  }
  shown_ = selected();
  shown_.position_m = shown_.position_m + error_.position_m;
  shown_.velocity_mps = shown_.velocity_mps + error_.velocity_mps;
  const double h = 0.5 * error_.roll_rad;
  shown_.attitude = normalized(shown_.attitude * Quat{std::cos(h), std::sin(h), 0.0, 0.0});
}

}  // namespace hoverslam
