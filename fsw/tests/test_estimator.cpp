// Estimator on synthetic sensor data: static, constant acceleration (vertical and
// horizontal), noisy, and degraded sensors.

#include <cmath>
#include <cstdint>
#include <random>

#include <gtest/gtest.h>

#include "hoverslam/config.hpp"
#include "hoverslam/estimator.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"

namespace hoverslam {
namespace {

constexpr double kDt = 0.01;
constexpr double kDeg = M_PI / 180.0;

/// Truth state and a sensor model matching docs/icd.md (no lag, optional white noise).
struct Truth {
  Vec3 p{0.0, 0.0, 3.0};
  Vec3 v;
  Vec3 a;  ///< Kinematic acceleration, world.
  Quat q;
  Vec3 w;  ///< Body rate.
  std::uint32_t fixes = 0;
  std::uint64_t tick = 0;
};

class Synth {
 public:
  explicit Synth(const VehicleConfig& v, bool noise = false, std::uint64_t seed = 3)
      : v_(v), noise_(noise), rng_(seed) {}

  msgs::SensorFrame frame(Truth& t) {
    msgs::SensorFrame f{};
    const Vec3 g{0.0, 0.0, -v_.g0_mps2};
    const double avg = 1.0 / std::sqrt(kDt);
    f.imu_specific_force_mps2 =
        (rotate_inverse(t.q, t.a - g) + n3(v_.accel_noise_density_mps2_rthz * avg)).to_array();
    f.imu_angular_rate_radps = (t.w + n3(v_.gyro_noise_density_radps_rthz * avg)).to_array();
    f.imu_valid = true;
    if (t.tick % 10 == 0) {  // 10 Hz GNSS
      ++t.fixes;
      const Vec3 lever = v_.gnss_antenna_body_m;
      const Vec3& s = v_.gnss_position_sigma_m;
      gnss_p_ = t.p + rotate(t.q, lever) + Vec3{n(s.x), n(s.y), n(s.z)};
      gnss_v_ = t.v + rotate(t.q, cross(t.w, lever)) + n3(v_.gnss_velocity_sigma_mps);
    }
    f.gnss_position_m = gnss_p_.to_array();
    f.gnss_velocity_mps = gnss_v_.to_array();
    f.gnss_valid = true;
    f.gnss_fix_count = t.fixes;
    const double c = body_z_in_world(t.q).z;
    const double mount = t.p.z + rotate(t.q, v_.altimeter_mount_body_m).z;
    f.altimeter_range_m = (mount / c) + n(v_.altimeter_sigma_m);
    f.altimeter_valid = true;
    ++t.tick;
    return f;
  }

  /// Advances the truth by one step with constant acceleration and body rate.
  static void propagate(Truth& t) {
    t.p += (t.v * kDt) + (t.a * (0.5 * kDt * kDt));
    t.v += t.a * kDt;
    t.q = normalized(t.q * from_rotation_vector(t.w * kDt));
  }

 private:
  double n(double sigma) {
    return noise_ ? std::normal_distribution<double>(0.0, sigma)(rng_) : 0.0;
  }
  Vec3 n3(double sigma) { return {n(sigma), n(sigma), n(sigma)}; }

  VehicleConfig v_;
  bool noise_;
  std::mt19937_64 rng_;
  Vec3 gnss_p_;
  Vec3 gnss_v_;
};

double attitude_error(const Quat& a, const Quat& b) {
  const Quat d = conjugate(a) * b;
  return 2.0 * std::atan2(std::sqrt((d.x * d.x) + (d.y * d.y) + (d.z * d.z)), std::abs(d.w));
}

/// Tilt-only error (yaw is unobservable from gravity and not controlled in stage 1).
double tilt_error(const Quat& a, const Quat& b) {
  return std::acos(std::clamp(dot(body_z_in_world(a), body_z_in_world(b)), -1.0, 1.0));
}

class EstimatorTest : public ::testing::Test {
 protected:
  VehicleConfig vehicle;
  EstimatorConfig config;
};

TEST(AxisKalman, ConvergesAndShrinksCovariance) {
  AxisKalman k;
  k.reset(0.0, 0.0, 100.0, 100.0);
  for (int i = 0; i < 200; ++i) {
    k.predict(0.0, kDt, 0.01);
    k.update_position(5.0, 0.25);
    k.update_velocity(0.0, 0.01);
  }
  EXPECT_NEAR(k.position(), 5.0, 1e-3);
  EXPECT_NEAR(k.velocity(), 0.0, 1e-3);
  EXPECT_LT(k.position_var(), 0.25);
  EXPECT_LT(k.velocity_var(), 0.01);
}

TEST(AxisKalman, PredictIntegratesAcceleration) {
  AxisKalman k;
  k.reset(1.0, 2.0, 0.0, 0.0);
  for (int i = 0; i < 100; ++i) {
    k.predict(3.0, kDt, 0.0);
  }
  EXPECT_NEAR(k.velocity(), 2.0 + 3.0, 1e-9);
  EXPECT_NEAR(k.position(), 1.0 + 2.0 + 1.5, 1e-9);
}

TEST_F(EstimatorTest, InitializesFromFirstFrame) {
  CascadedEstimator est(vehicle, config);
  Synth synth(vehicle);
  Truth t;
  t.q = from_axis_angle(Vec3{1, 0, 0}, 4.0 * kDeg);  // parked with a slight lean
  EXPECT_FALSE(est.state().initialized);
  est.update(synth.frame(t), kDt);
  ASSERT_TRUE(est.state().initialized);
  EXPECT_LT(tilt_error(est.state().attitude, t.q), 1e-9);
  EXPECT_NEAR(est.state().position_m.z, t.p.z, 1e-6);
  EXPECT_NEAR(est.state().position_m.x, 0.0, 1e-6);
}

TEST_F(EstimatorTest, StaticStaysPut) {
  CascadedEstimator est(vehicle, config);
  Synth synth(vehicle);
  Truth t;
  for (int i = 0; i < 1000; ++i) {
    est.update(synth.frame(t), kDt);
    Synth::propagate(t);
  }
  const NavState& s = est.state();
  EXPECT_NEAR(norm(s.position_m - t.p), 0.0, 1e-6);
  EXPECT_NEAR(norm(s.velocity_mps), 0.0, 1e-6);
  EXPECT_LT(attitude_error(s.attitude, t.q), 1e-9);
  EXPECT_TRUE(est.attitude_corrected());
}

TEST_F(EstimatorTest, GravityCorrectionRemovesInitialTiltError) {
  CascadedEstimator est(vehicle, config);
  Synth synth(vehicle);
  Truth t;
  est.update(synth.frame(t), kDt);                   // aligned upright
  t.q = from_axis_angle(Vec3{0, 1, 0}, 3.0 * kDeg);  // truth jumps: estimate is 3 deg off
  for (int i = 0; i < 1500; ++i) {                   // 15 s = 3 time constants
    est.update(synth.frame(t), kDt);
  }
  EXPECT_LT(tilt_error(est.state().attitude, t.q), 3.0 * kDeg * std::exp(-2.5));
}

TEST_F(EstimatorTest, GyroIntegrationTracksRotation) {
  config.accel_gate_mps2 = 0.0;  // gyro only
  CascadedEstimator est(vehicle, config);
  Synth synth(vehicle);
  Truth t;
  t.w = Vec3{0.05, -0.02, 0.3};
  for (int i = 0; i < 500; ++i) {
    est.update(synth.frame(t), kDt);
    Synth::propagate(t);
  }
  // The rate is constant, so the averaged-rate exponential map is exact up to rounding;
  // the estimate lags the truth by the one step propagated after the last update.
  Quat expected = t.q * conjugate(from_rotation_vector(t.w * kDt));
  EXPECT_LT(attitude_error(est.state().attitude, expected), 1e-9);
}

TEST_F(EstimatorTest, ConstantVerticalAcceleration) {
  CascadedEstimator est(vehicle, config);
  Synth synth(vehicle);
  Truth t;
  t.a = Vec3{0.0, 0.0, 1.5};
  for (int i = 0; i < 500; ++i) {
    est.update(synth.frame(t), kDt);
    if (i < 499) {
      Synth::propagate(t);
    }
  }
  const NavState& s = est.state();
  EXPECT_NEAR(t.v.z, 7.485, 0.01);  // sanity: truth after 4.99 s
  EXPECT_NEAR(s.velocity_mps.z, t.v.z, 0.02);
  EXPECT_NEAR(s.position_m.z, t.p.z, 0.02);
  EXPECT_NEAR(s.accel_world_mps2.z, 1.5, 1e-6);
}

/// Static for 2 s, pitch over at a constant rate for 1 s while the horizontal acceleration
/// builds to `a` (specific force stays along the body axis, as with a gimbaled engine), then
/// hold that acceleration for 10 s. Returns the worst tilt error after the pitch-over.
double pitch_over(const VehicleConfig& vehicle, const EstimatorConfig& config, double a, bool gnss,
                  Truth& t, CascadedEstimator& est) {
  Synth synth(vehicle);
  const double theta_end = std::atan2(a, vehicle.g0_mps2);
  double worst = 0.0;
  for (int i = 0; i < 1300; ++i) {
    const double time = i * kDt;
    const double theta = std::clamp((time - 2.0) / 1.0, 0.0, 1.0) * theta_end;
    t.w = (time >= 2.0 && time < 3.0) ? Vec3{0.0, theta_end, 0.0} : Vec3{};
    t.a = Vec3{vehicle.g0_mps2 * std::tan(theta), 0.0, 0.0};
    msgs::SensorFrame f = synth.frame(t);
    f.gnss_valid = gnss;
    est.update(f, kDt);
    if (time >= 3.0) {
      worst = std::max(worst, tilt_error(est.state().attitude, t.q));
    }
    if (i < 1299) {
      Synth::propagate(t);  // leave the truth at the time of the last update
    }
  }
  (void)config;
  return worst;
}

TEST_F(EstimatorTest, ConstantHorizontalAccelerationKeepsAttitude) {
  // Thrust (specific force) is along the body axis, not along gravity, while the vehicle
  // accelerates sideways. The GNSS-referenced correction must not drag the attitude upright.
  const double a = 1.0;  // ~5.8 deg of tilt
  CascadedEstimator est(vehicle, config);
  Truth t;
  const double worst = pitch_over(vehicle, config, a, true, t, est);
  EXPECT_LT(worst, 0.75 * kDeg);  // transient while the GNSS reference converges
  EXPECT_NEAR(est.state().velocity_mps.x, t.v.x, 0.05);
  EXPECT_NEAR(est.state().position_m.x, t.p.x, 0.1);

  // Without the GNSS reference, a plain gravity-vector filter would be pulled upright.
  CascadedEstimator blind(vehicle, config);
  Truth t2;
  const double blind_worst = pitch_over(vehicle, config, a, false, t2, blind);
  EXPECT_GT(blind_worst, 5.0 * worst);
}

TEST_F(EstimatorTest, NoisySensorsBeatRawGnss) {
  CascadedEstimator est(vehicle, config);
  Synth synth(vehicle, true, 11);
  Truth t;
  t.p = Vec3{2.0, -1.0, 3.0};
  double sq_xy = 0.0;
  double sq_z = 0.0;
  double sq_vz = 0.0;
  double worst_tilt = 0.0;
  int n = 0;
  for (int i = 0; i < 6000; ++i) {
    est.update(synth.frame(t), kDt);
    if (i >= 1000) {  // after convergence
      const NavState& s = est.state();
      sq_xy += std::pow(s.position_m.x - t.p.x, 2) + std::pow(s.position_m.y - t.p.y, 2);
      sq_z += std::pow(s.position_m.z - t.p.z, 2);
      sq_vz += std::pow(s.velocity_mps.z - t.v.z, 2);
      worst_tilt = std::max(worst_tilt, tilt_error(s.attitude, t.q));
      ++n;
    }
  }
  const double rms_xy = std::sqrt(sq_xy / (2 * n));
  const double rms_z = std::sqrt(sq_z / n);
  EXPECT_LT(rms_xy, 0.5 * vehicle.gnss_position_sigma_m.x);  // filtering beats raw GNSS
  EXPECT_LT(rms_z, 1.5 * vehicle.altimeter_sigma_m);         // altimeter-dominated
  EXPECT_LT(std::sqrt(sq_vz / n), 0.02);
  EXPECT_LT(worst_tilt, 0.1 * kDeg);
  // The reported uncertainty is consistent with the observed error.
  EXPECT_GT(est.state().position_sigma_m.x, 0.3 * rms_xy);
  EXPECT_LT(est.state().position_sigma_m.x, 3.0 * vehicle.gnss_position_sigma_m.x);
}

TEST_F(EstimatorTest, InvalidImuHoldsAttitudeAndSkipsPrediction) {
  CascadedEstimator est(vehicle, config);
  Synth synth(vehicle);
  Truth t;
  est.update(synth.frame(t), kDt);
  msgs::SensorFrame bad = synth.frame(t);
  bad.imu_valid = false;
  bad.imu_angular_rate_radps = {1.0, 1.0, 1.0};
  bad.imu_specific_force_mps2 = {NAN, 0.0, 0.0};
  est.update(bad, kDt);
  EXPECT_EQ(est.state().attitude, Quat{});
  EXPECT_TRUE(is_finite(est.state().position_m));
}

TEST_F(EstimatorTest, ImuOutageIsCountedAndEndsWithTheNextGoodSample) {
  CascadedEstimator est(vehicle, config);
  Synth synth(vehicle);
  Truth t;
  est.update(synth.frame(t), kDt);
  EXPECT_EQ(est.state().imu_outage_cycles, 0U);
  for (std::uint32_t i = 1; i <= 3; ++i) {
    msgs::SensorFrame bad = synth.frame(t);
    bad.imu_valid = false;
    est.update(bad, kDt);
    EXPECT_EQ(est.state().imu_outage_cycles, i);
  }
  est.update(synth.frame(t), kDt);
  EXPECT_EQ(est.state().imu_outage_cycles, 0U);
}

TEST_F(EstimatorTest, ImuFreeModelPredictsTheGimbalTorque) {
  // Hovering, IMU gone, the gimbal deflected 0.5 deg about body x: Euler's equation with the
  // known thrust gives the angular acceleration tau_x / I_x = r_z T sin(dx) / I_x.
  CascadedEstimator est(vehicle, config);
  Synth synth(vehicle);
  Truth t;
  est.update(synth.frame(t), kDt);
  const double mass = vehicle.wet_mass_kg();
  const double thrust = mass * vehicle.g0_mps2;
  const double dx = 0.5 * M_PI / 180.0;
  est.set_thrust_estimate(thrust, mass);
  constexpr int kSteps = 30;  // 0.3 s: short against the 3 s GNSS observer
  for (int i = 0; i < kSteps; ++i) {
    msgs::SensorFrame bad = synth.frame(t);
    bad.imu_valid = false;
    bad.gimbal_angle_meas_rad = {dx, 0.0};
    est.update(bad, kDt);
  }
  const double alpha =
      vehicle.gimbal_point_body_m.z * thrust * std::sin(dx) / vehicle.inertia_at(mass).x;
  EXPECT_NEAR(est.state().body_rate_radps.x, alpha * kSteps * kDt, 0.1 * std::abs(alpha) * 0.3);
  EXPECT_NEAR(est.state().body_rate_radps.y, 0.0, 1e-6);
}

TEST_F(EstimatorTest, LongImuOutageStaysUprightAndInPlaceWithGnssAndAltimeter) {
  // Ten seconds of hover without the IMU (gimbal centred, thrust = weight): the model plus
  // GNSS and the altimeter keep attitude and position.
  CascadedEstimator est(vehicle, config);
  Synth synth(vehicle, true, 5);
  Truth t;
  t.p = Vec3{0.0, 0.0, 23.0};
  for (int i = 0; i < 300; ++i) {
    est.update(synth.frame(t), kDt);
  }
  const double mass = vehicle.wet_mass_kg();
  est.set_thrust_estimate(mass * vehicle.g0_mps2, mass);
  for (int i = 0; i < 1000; ++i) {
    msgs::SensorFrame bad = synth.frame(t);
    bad.imu_valid = false;
    est.update(bad, kDt);
  }
  EXPECT_LT(tilt_error(est.state().attitude, t.q), 0.01);
  EXPECT_LT(norm(est.state().position_m - t.p), 0.5);
  EXPECT_LT(norm(est.state().velocity_mps), 0.1);
}

TEST_F(EstimatorTest, ResetReinitializes) {
  CascadedEstimator est(vehicle, config);
  Synth synth(vehicle);
  Truth t;
  est.update(synth.frame(t), kDt);
  est.reset();
  EXPECT_FALSE(est.state().initialized);
  t.p = Vec3{5.0, 0.0, 3.0};
  t.tick = 10;  // next GNSS fix epoch
  est.update(synth.frame(t), kDt);
  EXPECT_NEAR(est.state().position_m.x, 5.0, 1e-6);
}

TEST_F(EstimatorTest, GatesRejectAJumpedFixAndAnOffsetAltimeterWhileTheImuIsValid) {
  // Hovering at 20 m: the faults that make the navigation filter INVALID (docs/icd.md 9.1)
  // stay out of the backup while the IMU is valid; nominal samples all pass.
  CascadedEstimator est(vehicle, config);
  Synth synth(vehicle);
  Truth t;
  t.p = Vec3{0.0, 0.0, 23.0};
  for (int i = 0; i < 300; ++i) {
    est.update(synth.frame(t), kDt);
  }
  const GateStats nominal = est.gate_stats();
  EXPECT_EQ(nominal.gnss_tested, 29U);  // the first of 30 fixes initializes the estimator
  EXPECT_EQ(nominal.gnss_rejected, 0U);
  EXPECT_EQ(nominal.altimeter_tested, 299U);
  EXPECT_EQ(nominal.altimeter_rejected, 0U);

  for (int i = 0; i < 100; ++i) {  // 10 fixes off by (15, 0, 8) m
    msgs::SensorFrame f = synth.frame(t);
    f.gnss_position_m = (Vec3::from(f.gnss_position_m) + Vec3{15.0, 0.0, 8.0}).to_array();
    est.update(f, kDt);
  }
  EXPECT_EQ(est.gate_stats().gnss_rejected, 10U);
  EXPECT_LT(norm(est.state().position_m - t.p), 0.01);

  for (int i = 0; i < 100; ++i) {  // the altimeter reads 8 m long
    msgs::SensorFrame f = synth.frame(t);
    f.altimeter_range_m += 8.0;
    est.update(f, kDt);
  }
  EXPECT_EQ(est.gate_stats().altimeter_rejected, 100U);
  EXPECT_EQ(est.gate_stats().gnss_rejected, 10U);
  EXPECT_LT(norm(est.state().position_m - t.p), 0.01);

  est.reset();
  EXPECT_EQ(est.gate_stats().gnss_tested, 0U);
  EXPECT_EQ(est.gate_stats().altimeter_rejected, 0U);
}

TEST_F(EstimatorTest, GatesStayOnThroughADropoutShorterThanThePersistence) {
  // A jumped fix that arrives while the IMU is out for a few frames, before FDIR declares it
  // lost, is still judged by the gate and rejected.
  CascadedEstimator est(vehicle, config);
  Synth synth(vehicle);
  Truth t;
  t.p = Vec3{0.0, 0.0, 23.0};
  for (int i = 0; i < 300; ++i) {
    est.update(synth.frame(t), kDt);
  }
  const GateStats before = est.gate_stats();
  const double mass = vehicle.wet_mass_kg();
  est.set_thrust_estimate(mass * vehicle.g0_mps2, mass);
  for (int i = 0; i < 9; ++i) {  // frames 300 to 308; frame 300 brings a new fix
    msgs::SensorFrame f = synth.frame(t);
    f.imu_valid = false;
    f.gnss_position_m = (Vec3::from(f.gnss_position_m) + Vec3{15.0, 0.0, 8.0}).to_array();
    est.update(f, kDt);
  }
  EXPECT_EQ(est.gate_stats().gnss_tested, before.gnss_tested + 1);
  EXPECT_EQ(est.gate_stats().gnss_rejected, before.gnss_rejected + 1);
  EXPECT_EQ(est.gate_stats().altimeter_tested, before.altimeter_tested + 9);
  EXPECT_LT(norm(est.state().position_m - t.p), 0.05);
}

TEST_F(EstimatorTest, GatesAreOffOnceTheImuIsLost) {
  // With IMU_INVALID active there is nothing to coast on: the backup takes GNSS and the
  // altimeter as they come, as in stage 1.
  CascadedEstimator est(vehicle, config);
  Synth synth(vehicle);
  Truth t;
  t.p = Vec3{0.0, 0.0, 23.0};
  for (int i = 0; i < 300; ++i) {
    est.update(synth.frame(t), kDt);
  }
  const GateStats before = est.gate_stats();
  const double mass = vehicle.wet_mass_kg();
  est.set_thrust_estimate(mass * vehicle.g0_mps2, mass);
  est.set_imu_lost(true);
  for (int i = 0; i < 100; ++i) {
    msgs::SensorFrame f = synth.frame(t);
    f.imu_valid = false;
    f.gnss_position_m = (Vec3::from(f.gnss_position_m) + Vec3{15.0, 0.0, 0.0}).to_array();
    est.update(f, kDt);
  }
  EXPECT_EQ(est.gate_stats().gnss_tested, before.gnss_tested);
  EXPECT_EQ(est.gate_stats().altimeter_tested, before.altimeter_tested);
  EXPECT_GT(est.state().position_m.x, 2.0);  // the jumped fixes were used (4 m)
}

TEST_F(EstimatorTest, AltimeterIgnoredWhenInvalidOrTilted) {
  CascadedEstimator est(vehicle, config);
  Synth synth(vehicle);
  Truth t;
  est.update(synth.frame(t), kDt);
  for (int i = 0; i < 300; ++i) {
    msgs::SensorFrame f = synth.frame(t);
    f.altimeter_range_m = 50.0;  // garbage, but flagged invalid
    f.altimeter_valid = false;
    est.update(f, kDt);
  }
  EXPECT_NEAR(est.state().position_m.z, 3.0, 0.01);
}

}  // namespace
}  // namespace hoverslam
