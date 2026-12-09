#pragma once

// Test plant: a compact rigid-body model of the hopper, good enough to close the loop on the
// flight software without the Rust simulator. 1 kHz semi-implicit Euler integration with the
// actuator models from config/vehicle.toml (ignition delay, throttle lag and limits, gimbal
// servo lag with angle and rate limits), mass depletion, drag, a flat ground with contact,
// and sensors per docs/icd.md section 6.2 (IMU averaged over the fsw period; 10 Hz GNSS with
// lever arm, measured at multiples of 100 ms and delivered 50 ms later; 100 Hz slant-range
// altimeter; chamber pressure; leg touchdown switches), with optional seeded noise.
//
// No heap allocation after construction, so it can run inside the allocation-counting test.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <random>

#include "hoverslam/config.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/sensor_units.hpp"

namespace hoverslam::testing {

struct PlantOptions {
  bool noise = false;
  std::uint64_t seed = 1;
  Vec3 wind_mps{};               ///< Constant wind (world frame) for the drag model.
  Vec3 initial_rate_radps{};     ///< Initial body rate (disturbance tests).
  Vec3 disturbance_torque_nm{};  ///< Constant body torque fsw does not model (CoM offset).
  Vec3 gnss_bias_m{};            ///< Constant GNSS position bias (unobservable to the filter).
  /// Lateral CoM offset in body axes, which fsw does not model: the thrust's lever arm is the
  /// gimbal point minus it, so its torque scales with the thrust.
  Vec3 com_offset_m{};
  /// GNSS latency: a fix measured at tick n first appears in the frame of tick n + this
  /// (physics ticks of 1 ms; the simulator's default is 50 ms). Less than the fix period.
  std::uint64_t gnss_latency_ticks = 50;
  /// A real tip-over: at the first touchdown after liftoff the vehicle falls over, pivoting
  /// about world +x to `tip_over_rad` in `tip_over_s` and then lying still on its side (the
  /// body's radius on the ground). The flight software is not told: the IMU senses the
  /// rotation, the altimeter loses its return beyond its incidence limit, and the GNSS
  /// antenna comes down with the nose.
  bool tip_over_at_contact = false;
  double tip_over_rad = 1.4835298641951802;  ///< 85 deg.
  double tip_over_s = 0.8;
};

class Plant {
 public:
  static constexpr int kPhysicsRateHz = 1000;
  static constexpr int kDivider = 10;
  static constexpr double kDt = 1.0 / kPhysicsRateHz;

  Plant(const VehicleConfig& v, const PlantOptions& options)
      : v_(v), options_(options), rng_(options.seed) {
    position_ = {0.0, 0.0, v.com_height_above_base_m};
    mass_ = v.wet_mass_kg();
    omega_ = options.initial_rate_radps;
    leg_count_ = std::clamp(v.leg_count, VehicleConfig::kMinLegs, VehicleConfig::kMaxLegs);
    const double r = v.leg_footprint_radius_m;
    for (int i = 0; i < leg_count_; ++i) {
      const double az = v.first_leg_azimuth_rad +
                        (static_cast<double>(i) * 2.0 * std::numbers::pi / leg_count_);
      legs_.at(static_cast<std::size_t>(i)) = Vec3{r * std::cos(az), r * std::sin(az), 0.0};
    }
  }

  /// Applies `cmd` (zero-order hold) for one fsw period (10 physics ticks).
  void advance(const msgs::ActuatorCommand& cmd) {
    Vec3 f_sum{};
    Vec3 w_sum{};
    for (int i = 0; i < kDivider; ++i) {
      const Vec3 v_before = velocity_;
      step_physics(cmd);
      const Vec3 accel = (velocity_ - v_before) * (1.0 / kDt);
      f_sum += rotate_inverse(attitude_, accel - gravity());
      w_sum += omega_;
      ++tick_;
    }
    imu_force_ = f_sum * (1.0 / kDivider);
    imu_rate_ = w_sum * (1.0 / kDivider);
  }

  /// SensorFrame for the current tick (call after advance(), or at t = 0).
  /// Units B and C carry unit A's sample, as in the stage-3 sim stub. A leg switch reads
  /// closed while its foot is within kLegSwitchM of the ground (the simulator closes it on the
  /// leg's compression), unless overridden (set_leg_switch).
  [[nodiscard]] msgs::SensorFrame sense() {
    SensorSample f{};
    const double avg_s = static_cast<double>(kDivider) * kDt;
    Vec3 force = tick_ == 0 ? rotate_inverse(attitude_, -gravity()) : imu_force_;
    Vec3 rate = imu_rate_;
    force += noise3(v_.accel_noise_density_mps2_rthz / std::sqrt(avg_s));
    rate += noise3(v_.gyro_noise_density_radps_rthz / std::sqrt(avg_s));
    if (next_imu_rate_.has_value()) {  // after the noise draws, so the rest is unchanged
      rate = *next_imu_rate_;
      next_imu_rate_.reset();
    }
    f.imu_specific_force_mps2 = force.to_array();
    f.imu_angular_rate_radps = rate.to_array();
    f.imu_valid = imu_valid_;
    // A new IMU sample in every frame, as the simulator counts them (measurement management
    // takes a sample whose count has not moved for a repeat, docs/nav.md section 12.2).
    f.imu_count = static_cast<std::uint32_t>(tick_ / kDivider) + 1U;

    // GNSS at its own rate: a fix measured every 1/rate_hz, at multiples of the period, that
    // first appears gnss_latency_ticks later with its measurement time (ICD 6.2).
    const auto fix_period_ticks =
        static_cast<std::uint64_t>(std::lround(kPhysicsRateHz / v_.gnss_rate_hz));
    if (!gnss_enabled_) {
      fix_pending_ = false;
    } else if (tick_ % fix_period_ticks == 0 && tick_ != pending_tick_) {
      const Vec3 lever = v_.gnss_antenna_body_m;
      const Vec3& s = v_.gnss_position_sigma_m;
      pending_pos_ = position_ + rotate(attitude_, lever) + options_.gnss_bias_m + gnss_offset_ +
                     Vec3{noise(s.x), noise(s.y), noise(s.z)};
      pending_vel_ =
          velocity_ + rotate(attitude_, cross(omega_, lever)) + noise3(v_.gnss_velocity_sigma_mps);
      pending_tick_ = tick_;
      fix_pending_ = true;
    }
    if (fix_pending_ && tick_ >= pending_tick_ + options_.gnss_latency_ticks) {
      gnss_pos_ = pending_pos_;
      gnss_vel_ = pending_vel_;
      gnss_time_us_ = pending_tick_ * 1000U;
      fix_pending_ = false;
      ++fix_count_;
    }
    f.gnss_position_m = gnss_pos_.to_array();
    f.gnss_velocity_mps = gnss_vel_.to_array();
    f.gnss_valid = gnss_enabled_ && fix_count_ > 0;
    f.gnss_fix_count = fix_count_;
    f.gnss_time_met_us = gnss_time_us_;

    const double cos_tilt = body_z_in_world(attitude_).z;
    const double mount_z = position_.z + rotate(attitude_, v_.altimeter_mount_body_m).z;
    const double range = cos_tilt > 0.1 ? std::max(mount_z, 0.0) / cos_tilt : 1e9;
    f.altimeter_valid = range <= v_.altimeter_max_range_m && cos_tilt > 0.5;
    f.altimeter_range_m =
        f.altimeter_valid ? range + altimeter_offset_ + noise(v_.altimeter_sigma_m) : 0.0;
    // A new altimeter sample in every frame (100 Hz), taken at the frame time.
    f.altimeter_count = static_cast<std::uint32_t>(tick_ / kDivider) + 1U;
    f.altimeter_time_met_us = tick_ * 1000U;

    f.engine_chamber_pressure_pa =
        (pressure_scale_ * throttle_ * v_.chamber_pressure_max_pa) +
        noise(v_.chamber_pressure_sigma_pa);
    f.gimbal_angle_meas_rad = gimbal_;
    for (int i = 0; i < leg_count_; ++i) {
      const auto k = static_cast<std::size_t>(i);
      const std::optional<bool>& forced = leg_override_.at(k);
      f.leg_contact.at(k) = forced.has_value() ? *forced : foot_height(i) <= kLegSwitchM;
    }
    return replicate_units(f);
  }

  [[nodiscard]] msgs::PacketMeta meta() const noexcept {
    msgs::PacketMeta m;
    m.tick = tick_;
    m.met_us = tick_ * 1000U;
    return m;
  }

  [[nodiscard]] double base_height() const noexcept {
    return position_.z - (v_.com_height_above_base_m * body_z_in_world(attitude_).z);
  }
  /// Height of foot `leg` (the vehicle.toml leg layout) above the ground [m].
  [[nodiscard]] double foot_height(int leg) const noexcept {
    return base_height() + rotate(attitude_, legs_.at(static_cast<std::size_t>(leg))).z;
  }
  [[nodiscard]] const Vec3& position() const noexcept { return position_; }
  [[nodiscard]] const Vec3& velocity() const noexcept { return velocity_; }
  [[nodiscard]] const Quat& attitude() const noexcept { return attitude_; }
  [[nodiscard]] const Vec3& omega() const noexcept { return omega_; }
  [[nodiscard]] double mass() const noexcept { return mass_; }
  [[nodiscard]] double thrust() const noexcept { return throttle_ * v_.max_thrust_n; }
  [[nodiscard]] std::uint64_t tick() const noexcept { return tick_; }
  [[nodiscard]] double time_s() const noexcept { return static_cast<double>(tick_) * kDt; }
  [[nodiscard]] bool airborne() const noexcept { return airborne_; }
  [[nodiscard]] bool touched_down() const noexcept { return touchdowns_ > 0; }
  /// Vertical and horizontal speed at the first contact after liftoff.
  [[nodiscard]] double touchdown_speed() const noexcept { return touchdown_vz_; }
  [[nodiscard]] double touchdown_lateral() const noexcept { return touchdown_lateral_; }
  [[nodiscard]] double touchdown_tilt() const noexcept { return touchdown_tilt_; }

  void set_imu_valid(bool valid) noexcept { imu_valid_ = valid; }
  /// The next sense() reports this rotation rate as a valid IMU sample, once (a corrupt sample).
  void set_next_imu_rate(const Vec3& rate) noexcept { next_imu_rate_ = rate; }
  [[nodiscard]] double thrust_n() const noexcept { return throttle_ * v_.max_thrust_n; }
  void set_gnss_enabled(bool enabled) noexcept { gnss_enabled_ = enabled; }
  /// Receiver position error added to every fix measured from now on (e.g. a jump).
  void set_gnss_offset(const Vec3& offset) noexcept { gnss_offset_ = offset; }
  /// Range error added to every valid altimeter sample from now on (e.g. a fault).
  void set_altimeter_offset(double offset_m) noexcept { altimeter_offset_ = offset_m; }
  void set_engine_failed(bool failed) noexcept { engine_failed_ = failed; }
  /// The propellant is gone: the engine has flamed out (step_physics).
  [[nodiscard]] bool flamed_out() const noexcept { return mass_ <= v_.dry_mass_kg; }
  /// An engine that cannot throttle below `floor` (above the vehicle's throttle_min): the
  /// chamber pressure, and so fsw's thrust estimate, shows what it delivers.
  void set_throttle_floor(double floor) noexcept { throttle_floor_ = floor; }
  /// An engine that delivers `scale` of the commanded throttle (chamber pressure included).
  void set_throttle_scale(double scale) noexcept { throttle_scale_ = scale; }
  /// A chamber-pressure sensor that reads `scale` of the true pressure.
  void set_pressure_scale(double scale) noexcept { pressure_scale_ = scale; }
  /// A world-frame force on the CoM that fsw does not model (a push), from now on. The IMU
  /// senses it like any other force.
  void set_external_force(const Vec3& force_n) noexcept { external_force_n_ = force_n; }
  /// Leg switch `leg` reads `state` from now on (stuck open or closed); nullopt: the foot.
  void set_leg_switch(int leg, std::optional<bool> state) noexcept {
    leg_override_.at(static_cast<std::size_t>(leg)) = state;
  }

  /// A leg switch closes with its foot this close to the ground [m]: the rigid plant's stand-in
  /// for the simulator's leg compression (sensors.legs.closure_compression_m, 2 mm).
  static constexpr double kLegSwitchM = 0.005;

 private:
  [[nodiscard]] Vec3 gravity() const noexcept { return Vec3{0.0, 0.0, -v_.g0_mps2}; }
  double noise(double sigma) {
    return options_.noise && sigma > 0.0 ? std::normal_distribution<double>(0.0, sigma)(rng_) : 0.0;
  }
  Vec3 noise3(double sigma) { return Vec3{noise(sigma), noise(sigma), noise(sigma)}; }

  /// The tip-over of PlantOptions::tip_over_at_contact: a prescribed rotation about world +x
  /// from the attitude at contact; the CoM height follows the body rolling onto its side.
  void step_tip_over() {
    const double rate = options_.tip_over_rad / options_.tip_over_s;
    const double before = tip_angle_;
    tip_angle_ = std::min(tip_angle_ + (rate * kDt), options_.tip_over_rad);
    const double w = (tip_angle_ - before) / kDt;
    attitude_ = normalized(from_rotation_vector(Vec3{tip_angle_, 0.0, 0.0}) * tip_start_);
    omega_ = rotate_inverse(attitude_, Vec3{w, 0.0, 0.0});
    const double radius = 0.5 * v_.diameter_m;
    const double z = std::max(radius, (v_.com_height_above_base_m * std::cos(tip_angle_)) +
                                          (radius * std::sin(tip_angle_)));
    velocity_ = Vec3{0.0, 0.0, (z - position_.z) / kDt};
    position_.z = z;
  }

  void step_physics(const msgs::ActuatorCommand& cmd) {
    // Engine: ignition delay, then first-order lag toward the clamped throttle.
    double target = 0.0;
    // Flameout at the dry mass, as the simulator's engine (sim/src/engine.rs): no propellant,
    // no thrust, whatever fsw commands.
    if (cmd.engine_on && !engine_failed_ && mass_ > v_.dry_mass_kg) {
      on_time_ += kDt;
      if (on_time_ > v_.ignition_delay_s) {
        target = std::clamp(cmd.throttle, std::max(v_.throttle_min, throttle_floor_), v_.throttle_max) *
                 throttle_scale_;
      }
    } else {
      on_time_ = 0.0;
    }
    throttle_ += (target - throttle_) * (kDt / (v_.throttle_time_constant_s + kDt));
    if (throttle_ < 1e-4 && target == 0.0) {
      throttle_ = 0.0;
    }
    if (options_.tip_over_at_contact && touchdowns_ > 0) {
      step_tip_over();  // the engine still answers the commands; the motion is prescribed
      return;
    }

    // Gimbal servo: clamp, first-order lag inside the rate limit.
    for (std::size_t i = 0; i < 2; ++i) {
      const double goal = clamp_abs(element(cmd.gimbal_angle_cmd_rad, i), v_.gimbal_limit_rad);
      double& g = element(gimbal_, i);
      const double rate = clamp_abs((goal - g) / std::max(v_.gimbal_time_constant_s, kDt),
                                    v_.gimbal_rate_limit_radps);
      g += rate * kDt;
    }

    // Forces and torques.
    const double thrust = throttle_ * v_.max_thrust_n;
    const double dx = gimbal_[0];
    const double dy = gimbal_[1];
    const Vec3 dir{std::sin(dy) * std::cos(dx), -std::sin(dx), std::cos(dy) * std::cos(dx)};
    const Vec3 force_body = dir * thrust;
    const Vec3 torque = cross(v_.gimbal_point_body_m - options_.com_offset_m, force_body);
    const Vec3 air = velocity_ - options_.wind_mps;
    const double q = 0.5 * v_.air_density_kgpm3 * v_.drag_coefficient * v_.reference_area_m2;
    const Vec3 drag = air * (-q * norm(air));

    const Vec3 accel =
        ((rotate(attitude_, force_body) + drag + external_force_n_) * (1.0 / mass_)) + gravity();
    const Vec3 inertia = v_.inertia_at(mass_);
    const Vec3 iw{inertia.x * omega_.x, inertia.y * omega_.y, inertia.z * omega_.z};
    const Vec3 net = torque + options_.disturbance_torque_nm - cross(omega_, iw);
    const Vec3 alpha{net.x / inertia.x, net.y / inertia.y, net.z / inertia.z};

    velocity_ += accel * kDt;
    omega_ += alpha * kDt;
    position_ += velocity_ * kDt;
    attitude_ = normalized(attitude_ * from_rotation_vector(omega_ * kDt));
    mass_ = std::max(v_.dry_mass_kg, mass_ - (thrust / (v_.isp_s * v_.g0_mps2) * kDt));

    // Ground contact: the base cannot go below z = 0.
    const double base = base_height();
    if (base > 0.05) {
      airborne_ = true;
    }
    if (base <= 0.0) {
      if (airborne_ && velocity_.z < 0.0) {
        if (touchdowns_ == 0) {
          tip_start_ = attitude_;
          touchdown_vz_ = -velocity_.z;
          touchdown_lateral_ = std::hypot(velocity_.x, velocity_.y);
          touchdown_tilt_ = tilt_angle(attitude_);
        }
        ++touchdowns_;
        airborne_ = false;
      }
      position_.z -= base;
      velocity_ = Vec3{0.0, 0.0, std::max(velocity_.z, 0.0)};
      omega_ = Vec3{};
    }
  }

  VehicleConfig v_;
  PlantOptions options_;
  std::mt19937_64 rng_;
  std::uint64_t tick_ = 0;
  Vec3 position_;
  Vec3 velocity_;
  Quat attitude_;
  Vec3 omega_;
  double mass_ = 0.0;
  double throttle_ = 0.0;
  double on_time_ = 0.0;
  std::array<double, 2> gimbal_{};
  Vec3 imu_force_;
  Vec3 imu_rate_;
  Vec3 gnss_pos_;
  Vec3 gnss_vel_;
  std::uint64_t gnss_time_us_ = 0;
  Vec3 gnss_offset_;
  double altimeter_offset_ = 0.0;
  Vec3 external_force_n_;
  Vec3 pending_pos_;  ///< Measured fix waiting for its latency.
  Vec3 pending_vel_;
  std::uint64_t pending_tick_ = UINT64_MAX;
  bool fix_pending_ = false;
  std::uint32_t fix_count_ = 0;
  bool imu_valid_ = true;
  std::optional<Vec3> next_imu_rate_;
  bool gnss_enabled_ = true;
  bool engine_failed_ = false;
  double throttle_floor_ = 0.0;
  double throttle_scale_ = 1.0;
  double pressure_scale_ = 1.0;
  bool airborne_ = false;
  int touchdowns_ = 0;
  double touchdown_vz_ = 0.0;
  double touchdown_lateral_ = 0.0;
  double touchdown_tilt_ = 0.0;
  Quat tip_start_;          ///< Attitude at the first contact (tip_over_at_contact).
  double tip_angle_ = 0.0;  ///< Rotation fallen through so far.
  int leg_count_ = 0;
  std::array<Vec3, VehicleConfig::kMaxLegs> legs_{};  ///< Feet from the base centre, body.
  std::array<std::optional<bool>, VehicleConfig::kMaxLegs> leg_override_{};
};

}  // namespace hoverslam::testing
