// Controllers and guidance against small internal plant models.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <vector>

#include <gtest/gtest.h>

#include "hoverslam/config.hpp"
#include "hoverslam/controllers.hpp"
#include "hoverslam/guidance.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"

namespace hoverslam {
namespace {

constexpr double kDt = 0.01;
constexpr double kDeg = M_PI / 180.0;

// --- Vertical ------------------------------------------------------------------------------

/// 1-D vertical plant: thrust with first-order lag and the engine's throttle clamp.
struct VerticalPlant {
  double mass;
  double g = 9.80665;
  double max_thrust = 20000.0;
  double tau = 0.1;
  double h = 0.0;
  double vz = 0.0;
  double throttle = 0.0;

  void step(double throttle_cmd, double dt) {
    throttle += (std::clamp(throttle_cmd, 0.4, 1.0) - throttle) * dt / (tau + dt);
    const double a = (throttle * max_thrust / mass) - g;
    vz += a * dt;
    h += vz * dt;
    if (h < 0.0) {
      h = 0.0;
      vz = std::max(vz, 0.0);
    }
  }
};

class VerticalTest : public ::testing::Test {
 protected:
  VehicleConfig v;
  VerticalConfig c;
  VerticalController ctl{c, v.g0_mps2, v.max_thrust_n, v.throttle_min, v.throttle_max};
};

TEST_F(VerticalTest, FeedforwardHoldsHoverWithZeroError) {
  const VerticalOutput out = ctl.update(10.0, 0.0, 0.0, 10.0, 0.0, 1100.0, 1.0, true, kDt);
  EXPECT_NEAR(out.thrust_n, 1100.0 * v.g0_mps2, 1e-9);
  EXPECT_NEAR(out.throttle, 1100.0 * v.g0_mps2 / v.max_thrust_n, 1e-12);
  EXPECT_FALSE(out.saturated);
  // Tilt compensation: same vertical force needs more thrust.
  const VerticalOutput tilted = ctl.update(10.0, 0.0, 0.0, 10.0, 0.0, 1100.0, 0.9, true, kDt);
  EXPECT_NEAR(tilted.thrust_n, out.thrust_n / 0.9, 1e-6);
}

TEST_F(VerticalTest, TracksShapedReferenceDespiteMassError) {
  // The controller believes 1200 kg; the plant weighs 1165 kg (3% model error). The
  // reference is shaped as in flight (Guidance::shape), with its acceleration fed forward.
  VerticalPlant p{1165.0};
  p.h = 5.0;
  p.throttle = 1165.0 * p.g / p.max_thrust;
  double ref = 5.0;
  double ref_v = 0.0;
  double overshoot = 0.0;
  double worst_tracking = 0.0;
  for (int i = 0; i < 3000; ++i) {
    const double ref_a = Guidance::shape(10.0, 2.5, 1.0, kDt, ref, ref_v);
    const VerticalOutput out = ctl.update(ref, ref_v, ref_a, p.h, p.vz, 1200.0, 1.0, true, kDt);
    p.step(out.throttle, kDt);
    overshoot = std::max(overshoot, p.h - 10.0);
    worst_tracking = std::max(worst_tracking, std::abs(p.h - ref));
  }
  EXPECT_NEAR(p.h, 10.0, 0.01);  // integral action removes the steady-state error
  EXPECT_NEAR(p.vz, 0.0, 0.01);
  EXPECT_LT(overshoot, 0.2);
  EXPECT_LT(worst_tracking, 0.3);
  EXPECT_LT(ctl.integral(), 0.0);  // it learned that the vehicle is lighter
}

TEST_F(VerticalTest, RawStepSettles) {
  VerticalPlant p{1200.0};
  p.h = 5.0;
  p.throttle = 1200.0 * p.g / p.max_thrust;
  for (int i = 0; i < 3000; ++i) {
    const VerticalOutput out = ctl.update(10.0, 0.0, 0.0, p.h, p.vz, 1200.0, 1.0, true, kDt);
    p.step(out.throttle, kDt);
  }
  EXPECT_NEAR(p.h, 10.0, 0.01);
}

TEST_F(VerticalTest, AntiWindupFreezesIntegratorWhileSaturated) {
  // Classic windup case: the vehicle is held down (too heavy to climb at full command)
  // for 5 s with a 5 m altitude error. Conditional integration must keep the integral at
  // zero, so once released the response is the plain PD one, not a windup overshoot.
  VerticalPlant p{2500.0};
  p.throttle = 0.6;
  for (int i = 0; i < 500; ++i) {
    const VerticalOutput out = ctl.update(5.0, 0.0, 0.0, p.h, p.vz, 1200.0, 1.0, true, kDt);
    EXPECT_TRUE(out.saturated);
    p.step(out.throttle, kDt);
  }
  EXPECT_DOUBLE_EQ(p.h, 0.0);
  EXPECT_DOUBLE_EQ(ctl.integral(), 0.0);

  p.mass = 1200.0;  // released
  double overshoot = 0.0;
  for (int i = 0; i < 3000; ++i) {
    const VerticalOutput out = ctl.update(5.0, 0.0, 0.0, p.h, p.vz, 1200.0, 1.0, true, kDt);
    p.step(out.throttle, kDt);
    overshoot = std::max(overshoot, p.h - 5.0);
  }
  EXPECT_NEAR(p.h, 5.0, 0.01);

  // Same step from the pad with a fresh controller: the response after the hold matches.
  VerticalController fresh{c, v.g0_mps2, v.max_thrust_n, v.throttle_min, v.throttle_max};
  VerticalPlant q{1200.0};
  q.throttle = 0.6;
  double fresh_overshoot = 0.0;
  for (int i = 0; i < 3000; ++i) {
    const VerticalOutput out = fresh.update(5.0, 0.0, 0.0, q.h, q.vz, 1200.0, 1.0, true, kDt);
    q.step(out.throttle, kDt);
    fresh_overshoot = std::max(fresh_overshoot, q.h - 5.0);
  }
  EXPECT_NEAR(overshoot, fresh_overshoot, 0.05);

  // Without anti-windup the integral would have reached its limit during the hold.
  EXPECT_GT(c.ki_per_s3 * 5.0 * 5.0, c.integrator_limit_mps2);
}

TEST_F(VerticalTest, IntegratorFrozenWhenDisabledAndOnReset) {
  for (int i = 0; i < 100; ++i) {
    (void)ctl.update(5.0, 0.0, 0.0, 0.0, 0.0, 1200.0, 1.0, false, kDt);
  }
  EXPECT_DOUBLE_EQ(ctl.integral(), 0.0);
  (void)ctl.update(5.0, 0.0, 0.0, 4.0, 0.0, 1200.0, 1.0, true, kDt);
  EXPECT_GT(ctl.integral(), 0.0);
  ctl.reset();
  EXPECT_DOUBLE_EQ(ctl.integral(), 0.0);
}

TEST_F(VerticalTest, ThrottleStaysWithinEngineLimits) {
  const VerticalOutput low = ctl.update(0.0, -5.0, 0.0, 30.0, 0.0, 1200.0, 1.0, true, kDt);
  EXPECT_DOUBLE_EQ(low.throttle, v.throttle_min);
  EXPECT_TRUE(low.saturated);
  const VerticalOutput high = ctl.update(30.0, 5.0, 0.0, 0.0, 0.0, 1200.0, 1.0, true, kDt);
  EXPECT_DOUBLE_EQ(high.accel_cmd_mps2, c.accel_limit_mps2);  // acceleration limit
  EXPECT_TRUE(high.saturated);
  EXPECT_LT(high.throttle, v.throttle_max);
  const VerticalOutput heavy = ctl.update(30.0, 5.0, 0.0, 0.0, 0.0, 1800.0, 1.0, true, kDt);
  EXPECT_DOUBLE_EQ(heavy.throttle, v.throttle_max);  // engine limit
}

// --- Attitude ------------------------------------------------------------------------------

/// Pitch/yaw rigid body with gimbal servo lag, thrust at the gimbal point below the CoM.
struct AttitudePlant {
  explicit AttitudePlant(const VehicleConfig& config) : v(config) {}
  VehicleConfig v;
  Quat q;
  Vec3 w;
  std::array<double, 2> gimbal{};
  double thrust = 11000.0;
  double mass = 1150.0;
  Vec3 offset_torque_nm;  ///< Constant body torque (a lateral CoM offset of offset / thrust).
  Vec3 com_offset_m;      ///< Lateral CoM offset: a torque that scales with the thrust.

  void step(const std::array<double, 2>& cmd, double dt) {
    for (std::size_t i = 0; i < 2; ++i) {
      const double goal = clamp_abs(element(cmd, i), v.gimbal_limit_rad);
      element(gimbal, i) += clamp_abs((goal - element(gimbal, i)) / v.gimbal_time_constant_s,
                                      v.gimbal_rate_limit_radps) *
                            dt;
    }
    const Vec3 d{std::sin(gimbal[1]) * std::cos(gimbal[0]), -std::sin(gimbal[0]),
                 std::cos(gimbal[1]) * std::cos(gimbal[0])};
    const Vec3 tau = cross(v.gimbal_point_body_m - com_offset_m, d * thrust) + offset_torque_nm;
    const Vec3 inertia = v.inertia_at(mass);
    w += Vec3{tau.x / inertia.x, tau.y / inertia.y, 0.0} * dt;
    q = normalized(q * from_rotation_vector(w * dt));
  }
  /// Thrust direction in the world frame (the body axis turned by the gimbal).
  [[nodiscard]] Vec3 thrust_world() const {
    const Vec3 d{std::sin(gimbal[1]) * std::cos(gimbal[0]), -std::sin(gimbal[0]),
                 std::cos(gimbal[1]) * std::cos(gimbal[0])};
    return rotate(q, d);
  }
};

class AttitudeTest : public ::testing::Test {
 protected:
  VehicleConfig v;
  AttitudeConfig c;
  AttitudeController ctl{c, v};
};

TEST_F(AttitudeTest, RecoversFromInitialTiltWithoutLargeOvershoot) {
  AttitudePlant p{v};
  p.q = from_axis_angle(Vec3{1, 1, 0}, 6.0 * kDeg);
  double min_dot_axis = 1.0;  // track overshoot: tilt about the original axis changing sign
  for (int i = 0; i < 600; ++i) {
    const AttitudeOutput out =
        ctl.update(Vec3{0, 0, 1}, p.q, p.w, p.thrust, v.inertia_at(p.mass), kDt);
    p.step(out.gimbal_rad, kDt);
    const Vec3 z = body_z_in_world(p.q);
    min_dot_axis = std::min(min_dot_axis, (z.x - z.y) / std::sqrt(2.0));
  }
  EXPECT_LT(tilt_angle(p.q), 0.05 * kDeg);
  EXPECT_LT(norm(p.w), 1e-3);
  // Initial tilt displaced the nose along (+y... ) direction; overshoot bounded to 25%.
  EXPECT_GT(min_dot_axis, -std::sin(6.0 * kDeg) * 0.25);
}

TEST_F(AttitudeTest, TracksTiltedThrustDirection) {
  AttitudePlant p{v};
  const Vec3 desired = normalized(Vec3{0.08, -0.05, 1.0}, Vec3{0, 0, 1});
  for (int i = 0; i < 800; ++i) {
    const AttitudeOutput out = ctl.update(desired, p.q, p.w, p.thrust, v.inertia_at(p.mass), kDt);
    p.step(out.gimbal_rad, kDt);
  }
  EXPECT_LT(std::acos(dot(body_z_in_world(p.q), desired)), 0.05 * kDeg);
}

TEST_F(AttitudeTest, RespectsGimbalAngleAndRateLimits) {
  // A huge error saturates; every step obeys the limits.
  const Quat q = from_axis_angle(Vec3{1, 0, 0}, 0.4);
  std::array<double, 2> prev{0.0, 0.0};
  bool saw_saturation = false;
  for (int i = 0; i < 100; ++i) {
    const AttitudeOutput out =
        ctl.update(Vec3{0, 0, 1}, q, Vec3{}, 11000.0, Vec3{3000, 3000, 200}, kDt);
    for (std::size_t k = 0; k < 2; ++k) {
      EXPECT_LE(std::abs(out.gimbal_rad[k]), v.gimbal_limit_rad + 1e-12);
      EXPECT_LE(std::abs(out.gimbal_rad[k] - prev[k]), v.gimbal_rate_limit_radps * kDt + 1e-12);
    }
    saw_saturation = saw_saturation || out.saturated;
    prev = out.gimbal_rad;
  }
  EXPECT_TRUE(saw_saturation);
  EXPECT_NEAR(std::abs(prev[0]), v.gimbal_limit_rad, 1e-12);
  ctl.reset();
  const AttitudeOutput after =
      ctl.update(Vec3{0, 0, 1}, q, Vec3{}, 11000.0, Vec3{3000, 3000, 200}, kDt);
  EXPECT_NEAR(std::abs(after.gimbal_rad[0]), v.gimbal_rate_limit_radps * kDt, 1e-12);
}

TEST_F(AttitudeTest, GimbalSignPushesNoseTowardTarget) {
  // To tilt the nose toward +x (positive rotation about +y), the thrust at the base must
  // push toward -x: delta_y < 0 with the gimbal below the CoM.
  const AttitudeOutput out =
      ctl.update(Vec3{0.1, 0.0, 1.0}, Quat{}, Vec3{}, 11000.0, Vec3{3000, 3000, 200}, kDt);
  EXPECT_LT(out.gimbal_rad[1], 0.0);
  EXPECT_DOUBLE_EQ(out.gimbal_rad[0], 0.0);
  EXPECT_GT(out.tilt_error_body.y, 0.0);
}

TEST_F(AttitudeTest, LimitTilt) {
  const Vec3 d = AttitudeController::limit_tilt(Vec3{1.0, 0.0, 1.0}, 0.1);
  EXPECT_NEAR(std::acos(d.z), 0.1, 1e-12);
  EXPECT_NEAR(norm(d), 1.0, 1e-12);
  EXPECT_GT(d.x, 0.0);
  const Vec3 small = AttitudeController::limit_tilt(Vec3{0.01, 0.0, 1.0}, 0.1);
  EXPECT_NEAR(small.x, 0.01 / std::sqrt(1.0001), 1e-12);
  EXPECT_EQ(AttitudeController::limit_tilt(Vec3{0, 0, -1}, 0.1), (Vec3{0, 0, 1}));
}

// --- Horizontal ----------------------------------------------------------------------------

TEST(Horizontal, PositionHoldConverges) {
  const HorizontalConfig c;
  const HorizontalController ctl(c);
  Vec3 p{2.0, -1.5, 0.0};
  Vec3 vel{0.3, 0.0, 0.0};
  double peak = 0.0;
  Vec3 a{};  // Lateral acceleration follows the command through a 0.3 s attitude-loop lag.
  for (int i = 0; i < 4000; ++i) {
    const Vec3 cmd = ctl.update(Vec3{}, Vec3{}, p, vel);
    peak = std::max(peak, norm(cmd));
    a += (cmd - a) * (kDt / 0.3);
    vel += a * kDt;
    p += vel * kDt;
  }
  EXPECT_LT(norm(p), 0.01);
  EXPECT_LT(norm(vel), 0.01);
  EXPECT_LE(peak, c.accel_limit_mps2 + 1e-12);
}

TEST(Horizontal, AccelerationIsLimited) {
  const HorizontalConfig c;
  const HorizontalController ctl(c);
  const Vec3 a = ctl.update(Vec3{}, Vec3{}, Vec3{100.0, 100.0, 0.0}, Vec3{});
  EXPECT_NEAR(norm(a), c.accel_limit_mps2, 1e-12);
  EXPECT_LT(a.x, 0.0);
  EXPECT_DOUBLE_EQ(a.z, 0.0);
}

// --- Guidance ------------------------------------------------------------------------------

TEST(Guidance, ShapeIsSpeedAndAccelLimitedWithoutOvershoot) {
  double pos = 0.0;
  double vel = 0.0;
  double max_v = 0.0;
  double max_a = 0.0;
  double max_pos = 0.0;
  int steps = 0;
  while (steps < 5000 && !(pos == 20.0 && vel == 0.0)) {
    const double a = Guidance::shape(20.0, 2.5, 1.0, kDt, pos, vel);
    max_v = std::max(max_v, std::abs(vel));
    max_a = std::max(max_a, std::abs(a));
    max_pos = std::max(max_pos, pos);
    ++steps;
  }
  EXPECT_DOUBLE_EQ(pos, 20.0);
  EXPECT_LE(max_v, 2.5 + 1e-12);
  EXPECT_LE(max_a, 1.0 + 1e-9);
  EXPECT_LE(max_pos, 20.0 + 1e-9);
  // Trapezoid: 2.5 s up, 5.5 s cruise, 2.5 s down = 10.5 s (plus discretization).
  EXPECT_NEAR(steps * kDt, 10.5, 0.3);
}

TEST(Guidance, AscentHoverDescentProfile) {
  const GuidanceConfig c;
  Guidance g(c);
  using msgs::FlightMode;
  GuidanceOutput out = g.update(FlightMode::kIdle, false, 0.0, 0.0, 0.0, 0.0, Vec3{}, kDt);
  EXPECT_FALSE(out.engine_on);
  EXPECT_FALSE(out.control_active);

  // Spool-up: reference holds on the pad.
  out = g.update(FlightMode::kAscent, true, 0.0, 20.0, 0.0, 0.0, Vec3{1.0, 2.0, 3.0}, kDt);
  EXPECT_TRUE(out.engine_on);
  EXPECT_DOUBLE_EQ(out.height_ref_m, 0.0);
  EXPECT_FALSE(out.integrate);
  EXPECT_DOUBLE_EQ(out.hold_position_m.x, 1.0);
  out = g.update(FlightMode::kAscent, false, c.spool_up_s - 0.01, 20.0, 0.0, 0.0, Vec3{}, kDt);
  EXPECT_DOUBLE_EQ(out.height_ref_m, 0.0);

  double t = c.spool_up_s;
  for (int i = 0; i < 1500; ++i, t += kDt) {
    out = g.update(FlightMode::kAscent, false, t, 20.0, out.height_ref_m, 0.0, Vec3{}, kDt);
  }
  EXPECT_NEAR(out.height_ref_m, 20.0, 1e-9);
  EXPECT_DOUBLE_EQ(out.hold_position_m.x, 1.0);  // launch point held

  out = g.update(FlightMode::kDescent, true, 0.0, 20.0, 20.0, 0.0, Vec3{}, kDt);
  double min_vz = 0.0;
  for (int i = 0; i < 3000 && out.height_ref_m > 0.0; ++i) {
    out = g.update(FlightMode::kDescent, false, i * kDt, 20.0, out.height_ref_m, 0.0, Vec3{}, kDt);
    min_vz = std::min(min_vz, out.vz_ref_mps);
    EXPECT_LE(std::abs(out.az_ref_mps2), c.descent_accel_mps2 + 1e-9);
  }
  EXPECT_NEAR(min_vz, -c.descent_speed_mps, 1e-9);
  EXPECT_NEAR(out.vz_ref_mps, -c.touchdown_speed_mps, 1e-9);  // slow at the ground
}

TEST(Guidance, AbortStartsFromMeasuredStateAndDescendsFaster) {
  const GuidanceConfig c;
  Guidance g(c);
  using msgs::FlightMode;
  GuidanceOutput out =
      g.update(FlightMode::kAbort, true, 0.0, 20.0, 12.0, 2.0, Vec3{3.0, 0.0, 0.0}, kDt);
  EXPECT_NEAR(out.vz_ref_mps, 2.0 - (c.descent_accel_mps2 * kDt), 1e-9);  // bumpless
  EXPECT_DOUBLE_EQ(out.hold_position_m.x, 3.0);
  double min_vz = 0.0;
  for (int i = 0; i < 2000; ++i) {
    out = g.update(FlightMode::kAbort, false, i * kDt, 20.0, out.height_ref_m, 0.0, Vec3{}, kDt);
    min_vz = std::min(min_vz, out.vz_ref_mps);
  }
  EXPECT_NEAR(min_vz, -c.abort_descent_speed_mps, 1e-9);
}

TEST(Guidance, ArrestHoldsTheVehicleAndSlowsTheDescent) {
  const GuidanceConfig c;
  const AbortConfig a;
  Guidance g(c, a);
  using msgs::FlightMode;
  // Entered at 6 m/s down (a divert's sink): the arrest brakes the descent at
  // arrest_descent_accel_mps2 to arrest_descent_speed_mps, and the hold point follows the
  // vehicle.
  g.set_arrest(true);
  GuidanceOutput out =
      g.update(FlightMode::kAbort, true, 0.0, 20.0, 20.0, -6.0, Vec3{3.0, 0.0, 0.0}, kDt);
  for (int i = 1; i < 400; ++i) {
    const Vec3 here{3.0 + (0.05 * i), 0.0, 0.0};
    out = g.update(FlightMode::kAbort, false, i * kDt, 20.0, out.height_ref_m, out.vz_ref_mps,
                   here, kDt);
    EXPECT_DOUBLE_EQ(out.hold_position_m.x, here.x);
    EXPECT_LE(std::abs(out.az_ref_mps2), a.arrest_descent_accel_mps2 + 1e-9);
  }
  EXPECT_NEAR(out.vz_ref_mps, -a.arrest_descent_speed_mps, 1e-9);
  // Arrest over: the hold point stays where it ended, the abort descent resumes.
  g.set_arrest(false);
  const double end_x = out.hold_position_m.x;
  double min_vz = 0.0;
  for (int i = 0; i < 1500; ++i) {
    out = g.update(FlightMode::kAbort, false, i * kDt, 20.0, out.height_ref_m, 0.0,
                   Vec3{end_x + 1.0, 0.0, 0.0}, kDt);
    EXPECT_DOUBLE_EQ(out.hold_position_m.x, end_x);
    min_vz = std::min(min_vz, out.vz_ref_mps);
  }
  EXPECT_LT(min_vz, -2.5 * a.arrest_descent_speed_mps);  // the faster ABORT descent again
}

TEST(AbortArrest, StartsOnlyOnARestartFromAMovingStateAndEnds) {
  const AbortConfig a;
  AbortArrest arrest(a);
  EXPECT_FALSE(arrest.update(true, true, 0.4, 0.0));   // slow: no arrest
  EXPECT_FALSE(arrest.update(true, false, 3.0, 0.1));  // fast, but not a (re)start
  EXPECT_FALSE(arrest.update(false, true, 3.0, 0.2));  // not DESCENT or ABORT
  EXPECT_TRUE(arrest.update(true, true, 3.0, 1.0));
  EXPECT_TRUE(arrest.update(true, false, 0.3, 1.5));  // between exit and entry: still on
  EXPECT_FALSE(arrest.update(true, false, 0.1, 2.0));  // below the exit speed
  EXPECT_FALSE(arrest.update(true, false, 3.0, 2.1));  // stays off until the next restart
  EXPECT_TRUE(arrest.update(true, true, 3.0, 3.0));
  EXPECT_TRUE(arrest.update(true, false, 1.0, 3.0 + a.arrest_timeout_s - 0.01));
  EXPECT_FALSE(arrest.update(true, false, 1.0, 3.0 + a.arrest_timeout_s));  // timeout
  EXPECT_TRUE(arrest.update(true, true, 3.0, 20.0));
  EXPECT_FALSE(arrest.update(false, false, 3.0, 20.01));  // LANDED (or any other mode)
  // A restart above the entry speed restarts a running arrest and its timeout; one below
  // the entry speed (DESCENT -> ABORT at 0.3 m/s) keeps the running arrest and its start.
  EXPECT_TRUE(arrest.update(true, true, 3.0, 30.0));
  EXPECT_TRUE(arrest.update(true, true, 3.0, 35.0));
  EXPECT_TRUE(arrest.update(true, false, 1.0, 35.0 + a.arrest_timeout_s - 0.01));
  EXPECT_TRUE(arrest.update(true, true, 0.3, 36.0));
  EXPECT_FALSE(arrest.update(true, false, 1.0, 35.0 + a.arrest_timeout_s));
  // The shipped exit speed (0.2 m/s) is what ends it, not a neighbouring value.
  EXPECT_TRUE(arrest.update(true, true, 3.0, 50.0));
  EXPECT_TRUE(arrest.update(true, false, 0.21, 50.1));
  EXPECT_FALSE(arrest.update(true, false, 0.19, 50.2));
}

TEST(AbortArrest, TheLimitedArrestLatchesUntilTheArrestEnds) {
  const AbortConfig a;
  AbortArrest arrest(a);
  ASSERT_TRUE(arrest.update(true, true, 3.0, 0.0, false));
  EXPECT_FALSE(arrest.limited());
  ASSERT_TRUE(arrest.update(true, false, 3.0, 0.1, true));  // ENGINE_PRESSURE raised meanwhile
  EXPECT_TRUE(arrest.limited());
  ASSERT_TRUE(arrest.update(true, false, 3.0, 0.2, false));  // the fault clears: still limited
  EXPECT_TRUE(arrest.limited());
  EXPECT_FALSE(arrest.update(true, false, 0.1, 0.3, false));  // the arrest ends
  EXPECT_FALSE(arrest.limited());
  ASSERT_TRUE(arrest.update(true, true, 3.0, 1.0, false));  // a new arrest starts unlimited
  EXPECT_FALSE(arrest.limited());
  ASSERT_TRUE(arrest.update(true, true, 3.0, 2.0, true));  // or limited, from its start
  EXPECT_TRUE(arrest.limited());
}

TEST(AbortArrest, LateralCommandIsAClampedVelocityNull) {
  const AbortConfig a;
  const AbortArrest arrest(a);
  const Vec3 slow = arrest.lateral_accel(Vec3{1.0, -0.5, 7.0});
  EXPECT_DOUBLE_EQ(slow.x, -a.arrest_gain_per_s * 1.0);
  EXPECT_DOUBLE_EQ(slow.y, a.arrest_gain_per_s * 0.5);
  EXPECT_DOUBLE_EQ(slow.z, 0.0);
  const Vec3 fast = arrest.lateral_accel(Vec3{6.0, 8.0, 0.0});  // 10 m/s
  EXPECT_NEAR(std::hypot(fast.x, fast.y), a.arrest_accel_limit_mps2, 1e-12);
  EXPECT_NEAR(fast.x / fast.y, 0.75, 1e-12);  // straight against the velocity
  EXPECT_LT(fast.x, 0.0);
  // The limited arrest's own clamp, never above the arrest's.
  const Vec3 limited = arrest.lateral_accel(Vec3{6.0, 8.0, 0.0}, 1.5);
  EXPECT_NEAR(std::hypot(limited.x, limited.y), 1.5, 1e-12);
  const Vec3 above = arrest.lateral_accel(Vec3{6.0, 8.0, 0.0}, 9.0);
  EXPECT_NEAR(std::hypot(above.x, above.y), a.arrest_accel_limit_mps2, 1e-12);
}

TEST(GroundStallDetector, ConfirmsAStalledDescentAfterTheHoldTime) {
  const TouchdownConfig c;
  GroundStallDetector d(c);
  constexpr double kG = 9.80665;
  constexpr double kWeight = 10000.0;
  constexpr double kMass = kWeight / kG;
  constexpr double kFloor = 8000.0;  // the engine at its floor, the ground carrying the rest
  // On the ground with the estimate 0.6 m high: the reference runs down at 0.5 m/s from the
  // estimate; it is 0.5 m below after 1 s, then the hold time starts.
  const int hold = static_cast<int>(std::lround(c.stall_time_s / kDt));
  double ref = 0.6;
  int cycles = 0;
  bool confirmed = false;
  while (!confirmed && cycles < 1000) {
    ref -= 0.5 * kDt;
    confirmed = d.update(true, 0.6, 0.02, ref, kFloor, kMass, kG, kDt);
    ++cycles;
  }
  EXPECT_TRUE(confirmed);
  const int below_at = static_cast<int>(std::ceil(c.stall_ref_below_m / (0.5 * kDt)));
  EXPECT_NEAR(cycles, below_at + hold, 2);
  // The thrust deficit is needed: an engine that holds the weight, or falls short of it by
  // less than the margin over the window, gathers less than margin g0 stall_time_s.
  const double thrust_inside_margin = (1.0 - (0.9 * c.stall_thrust_margin)) * kWeight;
  for (const double thrust : {kWeight, thrust_inside_margin}) {
    GroundStallDetector h(c);
    for (int i = 0; i < hold; ++i) {
      EXPECT_FALSE(h.update(true, 0.6, 0.0, -1.0, thrust, kMass, kG, kDt)) << thrust;
    }
  }
  // Every geometric condition is needed, and the hold restarts.
  GroundStallDetector e(c);
  for (int i = 0; i < 3 * hold; ++i) {
    EXPECT_FALSE(e.update(false, 0.6, 0.0, -1.0, kFloor, kMass, kG, kDt));  // not descending
    EXPECT_FALSE(e.update(true, c.stall_height_m + 0.01, 0.0, -1.0, kFloor, kMass, kG, kDt));
    EXPECT_FALSE(e.update(true, 0.6, -0.3, -1.0, kFloor, kMass, kG, kDt));  // still sinking
    EXPECT_FALSE(e.update(true, 0.6, 0.0, 0.6 - c.stall_ref_below_m + 0.01, kFloor, kMass, kG,
                          kDt));                                               // tracking
  }
  for (int i = 0; i < hold - 1; ++i) {
    EXPECT_FALSE(e.update(true, 0.6, 0.0, -1.0, kFloor, kMass, kG, kDt));
  }
  EXPECT_TRUE(e.update(true, 0.6, 0.0, -1.0, kFloor, kMass, kG, kDt));
  e.reset();
  EXPECT_FALSE(e.update(true, 0.6, 0.0, -1.0, kFloor, kMass, kG, kDt));
}

TEST(GroundStallDetector, AnEngineThatCannotDescendIsNoTouchdown) {
  // The review's counterexample: a light vehicle whose minimum thrust exceeds its weight
  // cannot descend. Below 1.5 m it hangs in the air, slower than 0.25 m/s, while the descent
  // reference runs on below it: every geometric condition holds. The thrust condition keeps
  // the engine on.
  const TouchdownConfig c;
  GroundStallDetector d(c);
  double ref = 1.2;
  for (int i = 0; i < 1000; ++i) {
    ref -= 0.5 * kDt;
    EXPECT_FALSE(d.update(true, 1.2, 0.05, ref, 8000.0, 7900.0 / 9.80665, 9.80665, kDt))
        << "cycle " << i;
  }
}

TEST(GroundStallDetector, ALightVehicleOnTheGroundConfirmsOnTheIntegratedDeficit) {
  // Issue #18 review: below about 868 kg the floor's 8 kN is above 0.94 of the weight, and
  // #30's per-cycle thrust test never held on the ground. The deficit, integrated, gathers
  // the margin over a longer window: margin g0 stall_time_s / (g0 - floor / m).
  const TouchdownConfig c;
  constexpr double kG = 9.80665;
  constexpr double kFloor = 8000.0;
  for (const double mass : {849.0, 840.0, 830.0}) {
    GroundStallDetector d(c);
    const double expected_s = c.stall_thrust_margin * kG * c.stall_time_s / (kG - (kFloor / mass));
    int cycles = 0;
    bool confirmed = false;
    while (!confirmed && cycles < 2000) {
      confirmed = d.update(true, 0.6, 0.01, -1.0, kFloor, mass, kG, kDt);
      ++cycles;
    }
    EXPECT_TRUE(confirmed) << mass;
    EXPECT_NEAR(cycles * kDt, std::max(expected_s, c.stall_time_s), 2 * kDt) << mass;
  }
}

TEST(GroundStallDetector, InTheAirTheDeficitCannotGatherInsideTheSpeedWindow) {
  // The in-air argument, flown: a vehicle in the air at thrust T gains (g - T/m) dt of
  // downward speed per cycle, so its integrated deficit is the change of vz, at most
  // 2 speed_mps while |vz| stays inside the window: below the margin g0 stall_time_s the
  // rule needs. Every mass from empty to full, the throttle anywhere from the floor to the
  // hover thrust, entering the window at its top, with the reference running away below.
  const TouchdownConfig c;
  constexpr double kG = 9.80665;
  for (double mass = 800.0; mass <= 1200.0; mass += 5.0) {
    for (double thrust = 8000.0; thrust <= mass * kG + 1.0; thrust += 25.0) {
      GroundStallDetector d(c);
      double vz = c.speed_mps - 1e-6;
      double height = 1.4;
      double ref = 0.0;
      for (int i = 0; i < 6000 && std::abs(vz) < c.speed_mps; ++i) {
        ASSERT_FALSE(d.update(true, height, vz, ref, thrust, mass, kG, kDt))
            << mass << " kg, " << thrust << " N, cycle " << i;
        vz += ((thrust / mass) - kG) * kDt;
        height = std::max(height + (vz * kDt), 0.2);  // inside the zone, whatever the height
        ref -= 0.5 * kDt;
      }
    }
  }
}

TEST(Touchdown, NeedsConsecutiveConfirmations) {
  const TouchdownConfig c;
  TouchdownDetector d(c);
  for (int i = 0; i < c.confirm_cycles - 1; ++i) {
    EXPECT_FALSE(d.update(true, 0.05, 0.0));
  }
  EXPECT_FALSE(d.update(true, 0.05, -0.5));  // still moving: count restarts
  for (int i = 0; i < c.confirm_cycles - 1; ++i) {
    EXPECT_FALSE(d.update(true, 0.05, 0.0));
  }
  EXPECT_TRUE(d.update(true, 0.05, 0.0));
  d.reset();
  EXPECT_FALSE(d.update(true, 0.05, 0.0));
  TouchdownDetector hovering(c);
  for (int i = 0; i < 20; ++i) {
    EXPECT_FALSE(hovering.update(false, 0.05, 0.0));  // only while descending
    EXPECT_FALSE(d.update(true, 1.0, 0.0));           // not near the ground
  }
}

// --- Impact assessment (docs/icd.md 7.1) ---------------------------------------------------

constexpr double kFootRadiusM = 1.5;
const VehicleConfig kLegs;  // four legs at 45, 135, 225 and 315 deg, r = 1.5 m (vehicle.toml)

/// Attitude tilted `tilt` rad so that the leg at body azimuth `leg_az` goes down the most.
Quat tilted_toward(double tilt, double leg_az = kLegs.first_leg_azimuth_rad) {
  // Rotating about (-sin az, cos az, 0) by +tilt takes the body direction (cos az, sin az, 0)
  // down by sin(tilt).
  return from_axis_angle(Vec3{-std::sin(leg_az), std::cos(leg_az), 0.0}, tilt);
}

/// One ImpactMonitor cycle while descending, tilted toward a leg (the lowest foot is then
/// base height - r sin(tilt), as on the old footprint circle).
void impact_cycle(ImpactMonitor& m, double height, double vz, double horizontal,
                  double tilt = 0.0) {
  m.update(true, height, tilted_toward(tilt), vz, horizontal);
}

TEST(ImpactMonitor, LowestFootIsTheLowestOfTheLegs) {
  const TouchdownConfig c;
  const ImpactMonitor m(c, kLegs);
  const double tilt = 10.0 * kDeg;
  EXPECT_NEAR(m.lowest_foot_m(0.3, Quat{}), 0.3, 1e-12);  // upright, or no attitude
  // Toward a leg: that foot is r sin(tilt) below the base centre.
  EXPECT_NEAR(m.lowest_foot_m(0.3, tilted_toward(tilt)), 0.3 - (kFootRadiusM * std::sin(tilt)),
              1e-12);
  // Between two legs (toward body +x, 45 deg from the legs): both are r sin(tilt) cos 45 deg
  // below. The footprint circle took r sin(tilt): 7.7 cm too low at 10 deg (issue #20).
  const double between = m.lowest_foot_m(0.3, tilted_toward(tilt, 0.0));
  EXPECT_NEAR(between, 0.3 - (kFootRadiusM * std::sin(tilt) * std::cos(45.0 * kDeg)), 1e-12);
  EXPECT_NEAR(between - (0.3 - (kFootRadiusM * std::sin(tilt))), 0.0763, 1e-4);
  // Yaw does not move the feet up or down; it only changes which leg is the lowest.
  const Quat yawed = from_axis_angle(Vec3{0.0, 0.0, 1.0}, 45.0 * kDeg);
  EXPECT_NEAR(m.lowest_foot_m(0.3, tilted_toward(tilt, 0.0) * yawed),
              0.3 - (kFootRadiusM * std::sin(tilt)), 1e-12);
  // The leg layout is the vehicle's: three legs from 90 deg, tilted toward 270 deg (between
  // two of them, 60 deg from each): both are r sin(tilt) cos 60 deg below.
  VehicleConfig three;
  three.leg_count = 3;
  three.first_leg_azimuth_rad = 90.0 * kDeg;
  const ImpactMonitor m3(c, three);
  EXPECT_NEAR(m3.lowest_foot_m(0.3, tilted_toward(tilt, 270.0 * kDeg)),
              0.3 - (kFootRadiusM * std::sin(tilt) * 0.5), 1e-12);
}

TEST(ImpactMonitor, TiltedBetweenTwoLegsLatchesOnTheFeetNotTheCircle) {
  // Tilted 10 deg between two legs, arrested with the base 0.24 m up: the two low feet are
  // 0.24 - 0.184 = 0.056 m up, under touchdown.height_m: contact. At 0.32 m they are 0.136 m
  // up: contact too; at 0.34 m (0.156 m) not, where the circle (0.34 - 0.260 = 0.080) took it.
  const TouchdownConfig c;
  const double tilt = 10.0 * kDeg;
  const Quat q = tilted_toward(tilt, 0.0);
  {
    ImpactMonitor m(c, kLegs);
    m.update(true, 0.34, q, -0.1, 0.3);
    EXPECT_FALSE(m.contact());
    m.update(true, 0.32, q, -0.1, 0.3);
    EXPECT_TRUE(m.contact());
  }
  {
    ImpactMonitor m(c, kLegs);
    m.update(true, 0.24, q, -0.1, 0.3);
    EXPECT_TRUE(m.contact());
  }
}

TEST(ImpactMonitor, ExcursionBrakedBeforeContactPasses) {
  // A gust pushes the vehicle to 0.65 m/s at 0.6 m; guidance brakes it to 0.3 m/s before the
  // feet touch. The approach maximum over the last metre (the old rule) was 0.65 m/s.
  const TouchdownConfig c;
  ImpactMonitor m(c, kLegs);
  double h = 1.2;
  while (h > 0.12) {
    const double lateral = (h < 0.7 && h > 0.5) ? 0.65 : 0.3;
    impact_cycle(m, h, -0.4, lateral);
    EXPECT_FALSE(m.contact()) << h;
    h -= 0.004;
  }
  impact_cycle(m, 0.1, -0.1, 0.3);
  ASSERT_TRUE(m.contact());
  EXPECT_DOUBLE_EQ(m.horizontal_mps(), 0.3);
  EXPECT_DOUBLE_EQ(m.sink_mps(), 0.4);
  // The horizontal speed is frozen while the vehicle stays on its feet; the sink rate is not.
  impact_cycle(m, 0.05, -1.0, 0.9);
  EXPECT_TRUE(m.contact());
  EXPECT_DOUBLE_EQ(m.horizontal_mps(), 0.3);
  EXPECT_DOUBLE_EQ(m.sink_mps(), 1.0);
}

TEST(ImpactMonitor, AGlitchThatRecoversReleasesTheContact) {
  // Review of #17: a 2-cycle estimate glitch at 0.5 m reads low and arrested, which latches
  // contact. Once the lowest foot is clearly airborne again the latch releases, and the real
  // contact, 0.7 m/s sideways, is judged.
  const TouchdownConfig c;
  ImpactMonitor m(c, kLegs);
  for (double h = 0.9; h > 0.5; h -= 0.005) {
    impact_cycle(m, h, -0.5, 0.2);
  }
  impact_cycle(m, 0.05, -0.05, 0.2);
  impact_cycle(m, 0.05, -0.05, 0.2);
  ASSERT_TRUE(m.contact());
  impact_cycle(m, c.height_m + ImpactMonitor::kReleaseM, -0.5, 0.2);  // not yet clearly up
  EXPECT_TRUE(m.contact());
  impact_cycle(m, 0.49, -0.5, 0.2);
  EXPECT_FALSE(m.contact());
  for (double h = 0.48; h > 0.12; h -= 0.005) {
    impact_cycle(m, h, -0.5, h < 0.3 ? 0.7 : 0.2);
    ASSERT_FALSE(m.contact()) << h;
  }
  impact_cycle(m, 0.1, -0.1, 0.7);
  ASSERT_TRUE(m.contact());
  EXPECT_DOUBLE_EQ(m.horizontal_mps(), 0.7);
}

TEST(ImpactMonitor, NoContactIsLatchedOnACycleWhoseSourceChanged) {
  // The estimate source switched (filter to backup) and the new source looks arrested and
  // low: that cycle is sampled but latches nothing; the next arrested cycle does.
  const TouchdownConfig c;
  ImpactMonitor m(c, kLegs);
  for (double h = 0.6; h > 0.2; h -= 0.005) {
    impact_cycle(m, h, -0.5, 0.2);
  }
  m.update(true, 0.08, Quat{}, -0.05, 0.3, false);
  EXPECT_FALSE(m.contact());
  EXPECT_DOUBLE_EQ(m.sink_mps(), 0.5);
  impact_cycle(m, 0.19, -0.5, 0.7);
  EXPECT_FALSE(m.contact());
  impact_cycle(m, 0.1, -0.1, 0.7);
  ASSERT_TRUE(m.contact());
  EXPECT_DOUBLE_EQ(m.horizontal_mps(), 0.7);
}

TEST(ImpactMonitor, LeavingTheZoneReleasesTheContact) {
  const TouchdownConfig c;
  ImpactMonitor m(c, kLegs);
  impact_cycle(m, 0.05, -0.05, 0.9);
  ASSERT_TRUE(m.contact());
  impact_cycle(m, ImpactMonitor::kZoneM, -0.5, 0.2);
  EXPECT_FALSE(m.contact());
  EXPECT_DOUBLE_EQ(m.horizontal_mps(), 0.9);  // the released contact's speed is kept
  EXPECT_DOUBLE_EQ(m.sink_mps(), 0.05);       // and so is the zone's sink maximum
  impact_cycle(m, 0.9, -0.5, 0.2);            // back in the zone: the look-back starts over
  impact_cycle(m, 0.8, -0.5, 0.2);
  EXPECT_DOUBLE_EQ(m.horizontal_mps(), 0.9);
  m.update(false, 0.8, Quat{}, 0.5, 0.2);  // not descending (a new descent): all forgotten
  EXPECT_DOUBLE_EQ(m.horizontal_mps(), 0.0);
}

TEST(ImpactMonitor, AHopDoesNotHideAHarderFirstContact) {
  // Review of #27: the first contact slides 0.7 m/s sideways, the vehicle hops clear of the
  // ground and comes down again at 0.1 m/s. The descent is judged on the harder contact.
  const TouchdownConfig c;
  ImpactMonitor m(c, kLegs);
  for (double h = 0.9; h > 0.12; h -= 0.005) {
    impact_cycle(m, h, -0.5, 0.2);
  }
  impact_cycle(m, 0.1, -0.1, 0.7);
  ASSERT_TRUE(m.contact());
  EXPECT_DOUBLE_EQ(m.horizontal_mps(), 0.7);
  for (double h = 0.1; h < 0.4; h += 0.01) {  // the hop
    impact_cycle(m, h, 0.3, 0.1);
  }
  ASSERT_FALSE(m.contact());
  for (double h = 0.4; h > 0.12; h -= 0.005) {  // its window is long past
    impact_cycle(m, h, -0.3, 0.1);
  }
  impact_cycle(m, 0.1, -0.1, 0.1);
  ASSERT_TRUE(m.contact());
  EXPECT_DOUBLE_EQ(m.horizontal_mps(), 0.7);
}

TEST(ImpactMonitor, SinkRateIsNeverFrozen) {
  // A fall after contact (here: a contact that holds, then a drop) still shows in the sink
  // rate, so fast_ground_contact stays armed.
  const TouchdownConfig c;
  ImpactMonitor m(c, kLegs);
  impact_cycle(m, 0.5, -0.5, 0.2);
  impact_cycle(m, 0.1, -0.1, 0.2);
  ASSERT_TRUE(m.contact());
  impact_cycle(m, 0.08, -3.5, 0.2);
  EXPECT_DOUBLE_EQ(m.sink_mps(), 3.5);
}

TEST(ImpactMonitor, OneLegPivotAfterContactPasses) {
  // Tilted 7 deg in a crosswind, the vehicle touches down on its downwind leg with the base
  // centre still 0.2 m up (above touchdown.height_m); the descent is arrested there. It then
  // pivots about that foot: the CoM swings sideways at 0.7 m/s while the base settles.
  const TouchdownConfig c;
  ImpactMonitor m(c, kLegs);
  const double tilt = 7.0 * kDeg;
  ASSERT_GT(0.2, c.height_m);
  ASSERT_LT(0.2 - kFootRadiusM * std::sin(tilt), c.height_m);
  for (double h = 0.9; h > 0.25; h -= 0.005) {
    impact_cycle(m, h, -0.4, 0.3, tilt);
  }
  impact_cycle(m, 0.21, -0.3, 0.32, tilt);
  EXPECT_FALSE(m.contact());  // still descending
  impact_cycle(m, 0.2, -0.1, 0.35, tilt);
  ASSERT_TRUE(m.contact());
  for (int i = 0; i < 20; ++i) {
    impact_cycle(m, 0.14, -0.05, 0.7, tilt * (1.0 - i / 20.0));
  }
  EXPECT_DOUBLE_EQ(m.horizontal_mps(), 0.35);
  EXPECT_DOUBLE_EQ(m.sink_mps(), 0.4);
}

TEST(ImpactMonitor, OneLegPivotJustOverTheArrestSpeedLatchesLate) {
  // One-leg landings in the sweep latch with as little as 0.002 m/s of margin on |vz|
  // (docs/sil.md). Pinned here: if |vz| stays at 0.26 m/s while the vehicle
  // pivots, contact latches only when the pivot slows below 0.25 m/s, with the CoM's swing in
  // the window, and the horizontal speed judged is the swing's.
  const TouchdownConfig c;
  ImpactMonitor m(c, kLegs);
  const double tilt = 8.5 * kDeg;
  for (double h = 0.9; h > 0.25; h -= 0.005) {
    impact_cycle(m, h, -0.4, 0.3, tilt);
  }
  for (int i = 0; i < 10; ++i) {
    impact_cycle(m, 0.21, -0.26, 0.7, tilt);  // on one leg, CoM swinging
    ASSERT_FALSE(m.contact()) << i;
  }
  impact_cycle(m, 0.2, -0.1, 0.4, tilt);
  ASSERT_TRUE(m.contact());
  EXPECT_DOUBLE_EQ(m.horizontal_mps(), 0.7);  // over the 0.5 m/s limit: HARD_IMPACT
}

TEST(ImpactMonitor, LateralAtContactCounts) {
  const TouchdownConfig c;
  ImpactMonitor m(c, kLegs);
  for (double h = 0.9; h > 0.2; h -= 0.005) {
    impact_cycle(m, h, -0.4, 0.6);
  }
  impact_cycle(m, 0.1, -0.1, 0.6);
  ASSERT_TRUE(m.contact());
  EXPECT_DOUBLE_EQ(m.horizontal_mps(), 0.6);
}

TEST(ImpactMonitor, LookBackReachesTheFirstFootFall) {
  // The speed of the last kLookbackCycles cycles before contact counts (the descent is
  // arrested 1-4 cycles after the first foot touches); earlier ones do not.
  const TouchdownConfig c;
  for (int back = 1; back <= ImpactMonitor::kLookbackCycles + 2; ++back) {
    ImpactMonitor m(c, kLegs);
    for (int i = 0; i < 50; ++i) {
      impact_cycle(m, 0.9 - 0.01 * i, -0.4, i == 50 - back ? 0.6 : 0.2);
    }
    impact_cycle(m, 0.1, -0.1, 0.2);
    ASSERT_TRUE(m.contact());
    EXPECT_DOUBLE_EQ(m.horizontal_mps(), back <= ImpactMonitor::kLookbackCycles ? 0.6 : 0.2)
        << back;
  }
}

TEST(ImpactMonitor, OnlyInTheZoneWhileDescending) {
  const TouchdownConfig c;
  ImpactMonitor m(c, kLegs);
  impact_cycle(m, 1.5, -3.0, 2.0);  // above the zone
  EXPECT_DOUBLE_EQ(m.sink_mps(), 0.0);
  EXPECT_DOUBLE_EQ(m.horizontal_mps(), 0.0);
  impact_cycle(m, 0.5, -0.5, 0.2);
  EXPECT_DOUBLE_EQ(m.sink_mps(), 0.5);
  m.update(false, 0.5, Quat{}, 0.0, 0.0);  // left DESCENT/ABORT: forget
  EXPECT_DOUBLE_EQ(m.sink_mps(), 0.0);
  EXPECT_DOUBLE_EQ(m.horizontal_mps(), 0.0);
  EXPECT_FALSE(m.contact());
  impact_cycle(m, 0.9, 0.1, 0.0);  // climbing in the zone: no sink
  EXPECT_DOUBLE_EQ(m.sink_mps(), 0.0);
}

// --- Attitude trim -------------------------------------------------------------------------

/// Flies the attitude loop against a constant offset torque for `seconds` and returns the
/// angle between the thrust and the desired direction at the end, rad.
double thrust_error_after(AttitudeController& ctl, AttitudePlant& p, const Vec3& desired,
                          double seconds, bool trim) {
  ctl.set_trim_integration(trim);
  const int steps = static_cast<int>(seconds / kDt);
  for (int i = 0; i < steps; ++i) {
    const AttitudeOutput out = ctl.update(desired, p.q, p.w, p.thrust, p.v.inertia_at(p.mass), kDt);
    p.step(out.gimbal_rad, kDt);
  }
  return std::acos(std::min(1.0, dot(normalized(p.thrust_world(), Vec3{0, 0, 1}), desired)));
}

TEST_F(AttitudeTest, TrimPointsTheThrustDespiteAnOffsetTorque) {
  // A lateral CoM offset of 23 mm (the worst SIL seed) at 11 kN: 253 N m about body x and
  // 115 N m about y (10 mm). Without the trim the PD holds the gimbal angle with a steady
  // attitude error and the thrust is off by about 2.3 times the trim angle; with it the
  // thrust points along the desired direction.
  const Vec3 desired = normalized(Vec3{0.03, -0.02, 1.0}, Vec3{0, 0, 1});
  const Vec3 torque{11000.0 * 0.023, 11000.0 * 0.010, 0.0};
  AttitudePlant pd{v};
  pd.offset_torque_nm = torque;
  AttitudeController plain{c, v};
  const double without = thrust_error_after(plain, pd, desired, 20.0, false);
  AttitudePlant tr{v};
  tr.offset_torque_nm = torque;
  const double with = thrust_error_after(ctl, tr, desired, 20.0, true);
  std::printf("[trim] thrust error without %.4f rad, with %.6f rad; trim (%.4f, %.4f) rad\n",
              without, with, ctl.trim_rad()[0], ctl.trim_rad()[1]);
  EXPECT_GT(without, 0.015);
  EXPECT_LT(with, 1e-4);
  // The trim is the gimbal angle that cancels the torque: tau = rz T delta.
  EXPECT_NEAR(ctl.trim_rad()[0], -torque.x / (v.gimbal_point_body_m.z * tr.thrust), 2e-4);
  EXPECT_NEAR(ctl.trim_rad()[1], -torque.y / (v.gimbal_point_body_m.z * tr.thrust), 2e-4);
}

TEST_F(AttitudeTest, TrimSettlesWithoutOvershootingTheTilt) {
  // The observer's poles (critically damped at 1 rad/s) are below the PD loop's (about
  // 2.5 rad/s): the loop stays damped.
  AttitudePlant p{v};
  p.offset_torque_nm = Vec3{150.0, 0.0, 0.0};
  ctl.set_trim_integration(true);
  double max_tilt = 0.0;
  for (int i = 0; i < 3000; ++i) {
    const AttitudeOutput out =
        ctl.update(Vec3{0, 0, 1}, p.q, p.w, p.thrust, v.inertia_at(p.mass), kDt);
    p.step(out.gimbal_rad, kDt);
    max_tilt = std::max(max_tilt, tilt_angle(p.q));
  }
  const double trim_angle = std::abs(ctl.trim_rad()[0]);
  // The body ends tilted by the trim angle (the thrust is vertical) and never beyond 1.5 times
  // it on the way.
  EXPECT_NEAR(tilt_angle(p.q), trim_angle, 1e-4);
  EXPECT_LT(max_tilt, 1.5 * trim_angle + 0.002);
  EXPECT_LT(norm(p.w), 1e-4);
}

TEST_F(AttitudeTest, TrimDoesNotWindUpAtTheGimbalLimit) {
  // A torque the gimbal cannot cancel (it needs 0.145 rad, beyond the 7 deg limit): the
  // command sits at the limit, the torque estimate stops at what the clamped trim can cancel
  // and the trim at trim_limit_rad. Once the torque is gone the trim unwinds within seconds.
  AttitudePlant p{v};
  p.offset_torque_nm = Vec3{-4000.0, 0.0, 0.0};
  ctl.set_trim_integration(true);
  bool saw_limit = false;
  const double torque_bound = std::abs(v.gimbal_point_body_m.z) * p.thrust * c.trim_limit_rad;
  for (int i = 0; i < 200; ++i) {
    const AttitudeOutput out =
        ctl.update(Vec3{0, 0, 1}, p.q, p.w, p.thrust, v.inertia_at(p.mass), kDt);
    p.step(out.gimbal_rad, kDt);
    saw_limit = saw_limit || std::abs(out.gimbal_rad[0]) >= v.gimbal_limit_rad - 1e-12;
    EXPECT_LE(std::abs(ctl.trim_rad()[0]), c.trim_limit_rad + 1e-15);
    EXPECT_LE(std::abs(ctl.offset_torque_nm()[0]), torque_bound + 1e-9);
  }
  EXPECT_TRUE(saw_limit);
  EXPECT_DOUBLE_EQ(std::abs(ctl.trim_rad()[0]), c.trim_limit_rad);
  EXPECT_NEAR(std::abs(ctl.offset_torque_nm()[0]), torque_bound, 1e-9);
  // Torque removed, vehicle levelled: the estimate returns to zero.
  AttitudePlant calm{v};
  ctl.reset();
  (void)thrust_error_after(ctl, calm, Vec3{0, 0, 1}, 10.0, true);
  EXPECT_LT(std::abs(ctl.trim_rad()[0]), 2e-4);
  EXPECT_LT(tilt_angle(calm.q), 2e-4);
}

TEST_F(AttitudeTest, TrimIsFrozenWhenIntegrationIsOffAndClearedByResetTrim) {
  AttitudePlant p{v};
  p.offset_torque_nm = Vec3{200.0, -100.0, 0.0};
  (void)thrust_error_after(ctl, p, Vec3{0, 0, 1}, 15.0, true);
  const std::array<double, 2> learned = ctl.trim_rad();
  EXPECT_GT(std::abs(learned[0]), 0.005);
  // On the ground (observer off) a large error and rate leave the trim as it is.
  ctl.set_trim_integration(false);
  const Quat tipped = from_axis_angle(Vec3{1, 0, 0}, 0.1);
  for (int i = 0; i < 500; ++i) {
    (void)ctl.update(Vec3{0, 0, 1}, tipped, Vec3{0.2, -0.1, 0.0}, 11000.0, v.inertia_at(1150.0),
                     kDt);
  }
  EXPECT_EQ(ctl.trim_rad(), learned);
  // reset() (gimbal rate limit restarted) keeps it; reset_trim() (ARM) clears it.
  ctl.reset();
  EXPECT_EQ(ctl.trim_rad(), learned);
  ctl.reset_trim();
  EXPECT_EQ(ctl.trim_rad()[0], 0.0);
  EXPECT_EQ(ctl.trim_rad()[1], 0.0);
}

TEST_F(AttitudeTest, TrimIsAnAngleSteadyAcrossTheThrottleRange) {
  // Review M1: a 10 mm CoM offset needs 10 mm / 2.5 m = 4.0 mrad of gimbal at any thrust.
  // The torque it makes scales with the thrust, so the estimate is an angle: learned at
  // 11 kN, it stays at 4.0 mrad and the thrust stays on the desired axis when the thrust
  // steps to 16 kN, 8 kN and the 20 kN maximum.
  AttitudePlant p{v};
  p.com_offset_m = Vec3{0.01, 0.0, 0.0};
  const double needed = -p.com_offset_m.x / v.gimbal_point_body_m.z;  // about body y
  (void)thrust_error_after(ctl, p, Vec3{0, 0, 1}, 20.0, true);
  std::printf("[trim vs thrust] needed %.2f mrad\n", needed * 1e3);
  for (const double thrust : {11000.0, 16000.0, 8000.0, 20000.0, 11000.0}) {
    p.thrust = thrust;
    double worst_trim = 0.0;
    double worst_error = 0.0;
    for (int i = 0; i < 500; ++i) {
      const AttitudeOutput out =
          ctl.update(Vec3{0, 0, 1}, p.q, p.w, p.thrust, v.inertia_at(p.mass), kDt);
      p.step(out.gimbal_rad, kDt);
      worst_trim = std::max(worst_trim, std::abs(ctl.trim_rad()[1] - needed));
      worst_error = std::max(
          worst_error, std::acos(std::min(
                           1.0, dot(normalized(p.thrust_world(), Vec3{0, 0, 1}), Vec3{0, 0, 1}))));
    }
    std::printf(
        "[trim vs thrust] %5.0f N: trim %.3f mrad (worst off %.3f), thrust error %.3f "
        "mrad\n",
        thrust, ctl.trim_rad()[1] * 1e3, worst_trim * 1e3, worst_error * 1e3);
    EXPECT_LT(worst_trim, 0.1e-3) << thrust;  // within 0.1 mrad of 4.0 mrad
    EXPECT_LT(worst_error, 0.2e-3) << thrust;
    EXPECT_LT(std::abs(ctl.trim_rad()[0]), 0.05e-3);
  }
}

TEST_F(AttitudeTest, ResetRestartsTheObserverFromTheGyro) {
  // Review S1: after a dropout the observer's rate estimate is stale. reset() makes the next
  // update restart it from the gyro, so the first sample after the dropout does not move the
  // estimate however far the rate has gone.
  AttitudePlant p{v};
  p.com_offset_m = Vec3{0.01, -0.005, 0.0};
  (void)thrust_error_after(ctl, p, Vec3{0, 0, 1}, 15.0, true);
  const std::array<double, 2> learned = ctl.trim_rad();
  ctl.reset();
  (void)ctl.update(Vec3{0, 0, 1}, p.q, Vec3{0.05, -0.03, 0.0}, p.thrust, v.inertia_at(p.mass), kDt);
  EXPECT_EQ(ctl.trim_rad(), learned);
  // Without the reset the same sample moves it.
  AttitudeController stale{c, v};
  AttitudePlant q{v};
  q.com_offset_m = p.com_offset_m;
  (void)thrust_error_after(stale, q, Vec3{0, 0, 1}, 15.0, true);
  const std::array<double, 2> before = stale.trim_rad();
  (void)stale.update(Vec3{0, 0, 1}, q.q, Vec3{0.05, -0.03, 0.0}, q.thrust, v.inertia_at(q.mass),
                     kDt);
  EXPECT_NE(stale.trim_rad(), before);
}

TEST_F(AttitudeTest, HoldTrimSlewsToTheTrimWithinTheRateLimit) {
  // Review S1: in a short IMU dropout the gimbal goes to the held trim (the angle that makes
  // no torque about the CoM), not the centre, at no more than the gimbal rate limit.
  AttitudePlant p{v};
  p.com_offset_m = Vec3{0.02, 0.01, 0.0};
  (void)thrust_error_after(ctl, p, Vec3{0, 0, 1}, 20.0, true);
  // From a command off the trim (a manoeuvre), step by step.
  const Quat tipped = from_axis_angle(Vec3{0, 1, 0}, 0.03);
  std::array<double, 2> last =
      ctl.update(Vec3{0, 0, 1}, tipped, Vec3{}, p.thrust, v.inertia_at(p.mass), kDt).gimbal_rad;
  const std::array<double, 2> trim = ctl.trim_rad();
  const double step = v.gimbal_rate_limit_radps * kDt;
  for (int i = 0; i < 24; ++i) {
    const std::array<double, 2> cmd = ctl.hold_trim(kDt);
    EXPECT_LE(std::abs(cmd[0] - last[0]), step + 1e-15);
    EXPECT_LE(std::abs(cmd[1] - last[1]), step + 1e-15);
    last = cmd;
  }
  EXPECT_EQ(last, trim);
  EXPECT_EQ(ctl.trim_rad(), trim);
  // Held at the trim, the CoM offset makes no torque: the body rate stays put.
  AttitudePlant held = p;
  held.w = Vec3{};
  for (int i = 0; i < 24; ++i) {
    held.step(ctl.hold_trim(kDt), kDt);
  }
  EXPECT_LT(norm(held.w), 2e-4);
}

TEST_F(AttitudeTest, ZeroObserverBandwidthIsThePlainPdLoop) {
  AttitudeConfig off = c;
  off.trim_observer_radps = 0.0;
  AttitudeController a{off, v};
  AttitudeController b{c, v};
  a.set_trim_integration(true);
  const Quat q = from_axis_angle(Vec3{1, 1, 0}, 0.05);
  for (int i = 0; i < 50; ++i) {
    const AttitudeOutput oa =
        a.update(Vec3{0, 0, 1}, q, Vec3{}, 11000.0, v.inertia_at(1150.0), kDt);
    const AttitudeOutput ob =
        b.update(Vec3{0, 0, 1}, q, Vec3{}, 11000.0, v.inertia_at(1150.0), kDt);
    EXPECT_EQ(oa.gimbal_rad, ob.gimbal_rad);  // b never integrates: trim stays 0
  }
}

}  // namespace
}  // namespace hoverslam
