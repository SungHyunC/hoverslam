#include <array>
#include <cmath>
#include <limits>
#include <numbers>

#include <gtest/gtest.h>

#include "hoverslam/linalg.hpp"

namespace hoverslam {
namespace {

constexpr double kTol = 1e-12;

void expect_near(const Vec3& a, const Vec3& b, double tol = kTol) {
  EXPECT_NEAR(a.x, b.x, tol);
  EXPECT_NEAR(a.y, b.y, tol);
  EXPECT_NEAR(a.z, b.z, tol);
}

TEST(Linalg, VectorBasics) {
  const Vec3 a{1.0, 2.0, 3.0};
  const Vec3 b{-2.0, 0.5, 4.0};
  expect_near(a + b, {-1.0, 2.5, 7.0});
  expect_near(a - b, {3.0, 1.5, -1.0});
  expect_near(a * 2.0, {2.0, 4.0, 6.0});
  expect_near(-a, {-1.0, -2.0, -3.0});
  EXPECT_DOUBLE_EQ(dot(a, b), -2.0 + 1.0 + 12.0);
  expect_near(cross(Vec3{1, 0, 0}, Vec3{0, 1, 0}), {0, 0, 1});
  EXPECT_DOUBLE_EQ(norm(Vec3{3.0, 4.0, 0.0}), 5.0);
  expect_near(normalized(Vec3{0, 0, 0}, Vec3{0, 0, 1}), {0, 0, 1});
  EXPECT_FALSE(is_finite(Vec3{0, std::numeric_limits<double>::quiet_NaN(), 0}));
  EXPECT_EQ(Vec3::from(a.to_array()), a);
}

TEST(Linalg, IdentityRotationIsNoOp) {
  expect_near(rotate(Quat{}, Vec3{1, 2, 3}), {1, 2, 3});
}

TEST(Linalg, RotationAboutZMapsXToY) {
  const Quat q = from_axis_angle(Vec3{0, 0, 1}, std::numbers::pi / 2);
  expect_near(rotate(q, Vec3{1, 0, 0}), {0, 1, 0});
  expect_near(rotate_inverse(q, Vec3{0, 1, 0}), {1, 0, 0});
}

TEST(Linalg, CompositionMatchesSequentialRotation) {
  const Quat a = from_axis_angle(Vec3{1, 0, 0}, 0.3);
  const Quat b = from_axis_angle(Vec3{0, 1, 0}, -0.7);
  const Vec3 v{0.2, -1.0, 0.5};
  expect_near(rotate(a * b, v), rotate(a, rotate(b, v)));
}

TEST(Linalg, SmallRotationVectorIsAccurate) {
  const Vec3 rv{1e-10, -2e-10, 3e-10};
  const Quat q = from_rotation_vector(rv);
  EXPECT_NEAR(q.w, 1.0, 1e-15);
  EXPECT_NEAR(q.x, 0.5e-10, 1e-20);
  const Quat big = from_rotation_vector(Vec3{0, 0, std::numbers::pi});
  EXPECT_NEAR(big.w, 0.0, kTol);
  EXPECT_NEAR(big.z, 1.0, kTol);
}

TEST(Linalg, BodyAxisAndTilt) {
  const Quat q = from_axis_angle(Vec3{0, 1, 0}, 0.2);
  expect_near(body_z_in_world(q), rotate(q, Vec3{0, 0, 1}));
  EXPECT_NEAR(tilt_angle(q), 0.2, 1e-12);
  EXPECT_NEAR(body_z_in_world(q).x, std::sin(0.2), 1e-12);  // nose tilts toward +x
}

TEST(Linalg, NormalizeKeepsScalarPositive) {
  const Quat q = normalized(Quat{-2.0, 0.0, 0.0, 0.0});
  EXPECT_DOUBLE_EQ(q.w, 1.0);
  const Quat bad = normalized(Quat{std::numeric_limits<double>::quiet_NaN(), 0, 0, 0});
  EXPECT_EQ(bad, Quat{});
  const auto f = Quat{}.to_float_array();
  EXPECT_FLOAT_EQ(f[0], 1.0F);
}

TEST(Linalg, ElementAccess) {
  std::array<int, 3> a{1, 2, 3};
  element(a, 2) = 7;
  const std::array<int, 3>& c = a;
  EXPECT_EQ(element(c, 2), 7);
  EXPECT_DOUBLE_EQ(clamp_abs(-5.0, 2.0), -2.0);
}

}  // namespace
}  // namespace hoverslam
