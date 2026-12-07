#pragma once

// Small fixed-size vector and quaternion math for the GNC loop.
// Header-only, constexpr where possible, no heap, no exceptions.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <iterator>

namespace hoverslam {

/// Bounds-unchecked element access by runtime index (callers do not index std::array
/// directly). The caller guarantees i < N.
template <typename T, std::size_t N>
[[nodiscard]] constexpr T& element(std::array<T, N>& a, std::size_t i) noexcept {
  return *std::next(a.begin(), static_cast<std::ptrdiff_t>(i));
}
template <typename T, std::size_t N>
[[nodiscard]] constexpr const T& element(const std::array<T, N>& a, std::size_t i) noexcept {
  return *std::next(a.begin(), static_cast<std::ptrdiff_t>(i));
}

/// 3-vector of doubles (SI units; the frame is implied by the variable name).
struct Vec3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;

  constexpr Vec3() noexcept = default;
  constexpr Vec3(double x_in, double y_in, double z_in) noexcept : x(x_in), y(y_in), z(z_in) {}

  [[nodiscard]] static constexpr Vec3 from(const std::array<double, 3>& a) noexcept {
    return {std::get<0>(a), std::get<1>(a), std::get<2>(a)};
  }
  [[nodiscard]] constexpr std::array<double, 3> to_array() const noexcept { return {x, y, z}; }
  [[nodiscard]] constexpr std::array<float, 3> to_float_array() const noexcept {
    return {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
  }

  constexpr Vec3& operator+=(const Vec3& o) noexcept {
    x += o.x;
    y += o.y;
    z += o.z;
    return *this;
  }
  constexpr Vec3& operator-=(const Vec3& o) noexcept {
    x -= o.x;
    y -= o.y;
    z -= o.z;
    return *this;
  }
  constexpr Vec3& operator*=(double s) noexcept {
    x *= s;
    y *= s;
    z *= s;
    return *this;
  }
  friend constexpr bool operator==(const Vec3&, const Vec3&) = default;
};

[[nodiscard]] constexpr Vec3 operator+(Vec3 a, const Vec3& b) noexcept {
  return a += b;
}
[[nodiscard]] constexpr Vec3 operator-(Vec3 a, const Vec3& b) noexcept {
  return a -= b;
}
[[nodiscard]] constexpr Vec3 operator-(const Vec3& a) noexcept {
  return {-a.x, -a.y, -a.z};
}
[[nodiscard]] constexpr Vec3 operator*(Vec3 a, double s) noexcept {
  return a *= s;
}
[[nodiscard]] constexpr Vec3 operator*(double s, Vec3 a) noexcept {
  return a *= s;
}

[[nodiscard]] constexpr double dot(const Vec3& a, const Vec3& b) noexcept {
  return (a.x * b.x) + (a.y * b.y) + (a.z * b.z);
}
[[nodiscard]] constexpr Vec3 cross(const Vec3& a, const Vec3& b) noexcept {
  return {(a.y * b.z) - (a.z * b.y), (a.z * b.x) - (a.x * b.z), (a.x * b.y) - (a.y * b.x)};
}
[[nodiscard]] inline double norm(const Vec3& a) noexcept {
  return std::sqrt(dot(a, a));
}
[[nodiscard]] inline bool is_finite(const Vec3& a) noexcept {
  return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z);
}
/// Unit vector along `a`, or `fallback` if `a` is (nearly) zero.
[[nodiscard]] inline Vec3 normalized(const Vec3& a, const Vec3& fallback) noexcept {
  const double n = norm(a);
  return n > 1e-12 ? a * (1.0 / n) : fallback;
}

/// Unit quaternion, scalar first, Hamilton convention, rotating body vectors into the world
/// frame: v_world = q ⊗ v_body ⊗ q* (docs/icd.md, section 1).
struct Quat {
  double w = 1.0;
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;

  constexpr Quat() noexcept = default;
  constexpr Quat(double w_in, double x_in, double y_in, double z_in) noexcept
      : w(w_in), x(x_in), y(y_in), z(z_in) {}

  [[nodiscard]] constexpr std::array<float, 4> to_float_array() const noexcept {
    return {
        static_cast<float>(w),
        static_cast<float>(x),
        static_cast<float>(y),
        static_cast<float>(z),
    };
  }
  friend constexpr bool operator==(const Quat&, const Quat&) = default;
};

[[nodiscard]] constexpr Quat operator*(const Quat& a, const Quat& b) noexcept {
  return {(a.w * b.w) - (a.x * b.x) - (a.y * b.y) - (a.z * b.z),
          (a.w * b.x) + (a.x * b.w) + (a.y * b.z) - (a.z * b.y),
          (a.w * b.y) - (a.x * b.z) + (a.y * b.w) + (a.z * b.x),
          (a.w * b.z) + (a.x * b.y) - (a.y * b.x) + (a.z * b.w)};
}

[[nodiscard]] constexpr Quat conjugate(const Quat& q) noexcept {
  return {q.w, -q.x, -q.y, -q.z};
}

[[nodiscard]] inline Quat normalized(const Quat& q) noexcept {
  const double n = std::sqrt((q.w * q.w) + (q.x * q.x) + (q.y * q.y) + (q.z * q.z));
  if (!(n > 1e-12) || !std::isfinite(n)) {
    return Quat{};
  }
  const double s = 1.0 / n;
  // Keep the scalar part non-negative so equal rotations have equal representations.
  const double sign = q.w < 0.0 ? -s : s;
  return {q.w * sign, q.x * sign, q.y * sign, q.z * sign};
}

/// Rotates a body-frame vector into the world frame.
[[nodiscard]] constexpr Vec3 rotate(const Quat& q, const Vec3& v) noexcept {
  // v' = v + 2 w (u × v) + 2 u × (u × v), u = vector part.
  const Vec3 u{q.x, q.y, q.z};
  const Vec3 t = cross(u, v) * 2.0;
  return v + (t * q.w) + cross(u, t);
}

/// Rotates a world-frame vector into the body frame.
[[nodiscard]] constexpr Vec3 rotate_inverse(const Quat& q, const Vec3& v) noexcept {
  return rotate(conjugate(q), v);
}

/// Quaternion of a rotation by the vector `rv` (axis × angle, rad).
[[nodiscard]] inline Quat from_rotation_vector(const Vec3& rv) noexcept {
  const double angle = norm(rv);
  if (angle < 1e-9) {
    // Second-order small-angle form keeps the integration accurate at tiny rates.
    return normalized(Quat{1.0 - (angle * angle / 8.0), rv.x / 2.0, rv.y / 2.0, rv.z / 2.0});
  }
  const double half = angle / 2.0;
  const double s = std::sin(half) / angle;
  return {std::cos(half), rv.x * s, rv.y * s, rv.z * s};
}

/// Quaternion for a rotation of `angle` rad about the unit vector `axis`.
[[nodiscard]] inline Quat from_axis_angle(const Vec3& axis, double angle) noexcept {
  return from_rotation_vector(normalized(axis, Vec3{0.0, 0.0, 1.0}) * angle);
}

/// Body +z axis expressed in the world frame (the vehicle's long axis).
[[nodiscard]] constexpr Vec3 body_z_in_world(const Quat& q) noexcept {
  return {2.0 * ((q.x * q.z) + (q.w * q.y)), 2.0 * ((q.y * q.z) - (q.w * q.x)),
          1.0 - (2.0 * ((q.x * q.x) + (q.y * q.y)))};
}

/// Tilt of the body +z axis from world vertical, rad.
[[nodiscard]] inline double tilt_angle(const Quat& q) noexcept {
  return std::acos(std::clamp(body_z_in_world(q).z, -1.0, 1.0));
}

[[nodiscard]] constexpr double clamp_abs(double v, double limit) noexcept {
  return std::clamp(v, -limit, limit);
}

}  // namespace hoverslam
