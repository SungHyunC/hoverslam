#include "hoverslam/nav/nav_filter.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <optional>
#include <string>
#include <utility>

#include "hoverslam/config.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/nav/matrix.hpp"
#include "hoverslam/sensor_units.hpp"

// Section numbers refer to docs/nav.md. Each function mirrors the function of the same name in
// tools/nav/hs_nav_ref.py; every expression keeps the grouping written there.

namespace hoverslam::nav {
namespace {

using V3 = Vector<3>;
using Quat4 = Vector<4>;  // (w, x, y, z)
using Mat3 = Matrix<3, 3>;
using ErrorVector = Vector<kErrorStates>;

constexpr double kExpSmallAngleRad = 1e-6;  // section 3.2

// --- Helpers (section 1, 3.2) --------------------------------------------------------------

/// Δt(t1, t0) of section 1: integer subtraction, conversion, then one multiplication by 1e-6.
[[nodiscard]] double interval_s(std::uint64_t t1_us, std::uint64_t t0_us) noexcept {
  return static_cast<double>(t1_us - t0_us) * 1e-6;
}

[[nodiscard]] bool finite3(const V3& v) noexcept {
  return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

[[nodiscard]] double norm3(const V3& v) noexcept {
  double s = 0.0;
  s += v[0] * v[0];
  s += v[1] * v[1];
  s += v[2] * v[2];
  return std::sqrt(s);
}

[[nodiscard]] V3 cross3(const V3& a, const V3& b) noexcept {
  return {(a[1] * b[2]) - (a[2] * b[1]), (a[2] * b[0]) - (a[0] * b[2]),
          (a[0] * b[1]) - (a[1] * b[0])};
}

/// [v]x, so that skew(a) b = a x b.
[[nodiscard]] Mat3 skew(const V3& v) noexcept {
  Mat3 m;
  m(0, 1) = -v[2];
  m(0, 2) = v[1];
  m(1, 0) = v[2];
  m(1, 2) = -v[0];
  m(2, 0) = -v[1];
  m(2, 1) = v[0];
  return m;
}

[[nodiscard]] Quat4 qmul(const Quat4& a, const Quat4& b) noexcept {
  return {
      (((a[0] * b[0]) - (a[1] * b[1])) - (a[2] * b[2])) - (a[3] * b[3]),
      (((a[0] * b[1]) + (a[1] * b[0])) + (a[2] * b[3])) - (a[3] * b[2]),
      (((a[0] * b[2]) - (a[1] * b[3])) + (a[2] * b[0])) + (a[3] * b[1]),
      (((a[0] * b[3]) + (a[1] * b[2])) - (a[2] * b[1])) + (a[3] * b[0]),
  };
}

/// Four divisions, no sign convention (section 3.2).
[[nodiscard]] Quat4 qnormalize(const Quat4& q) noexcept {
  const double n =
      std::sqrt((((q[0] * q[0]) + (q[1] * q[1])) + (q[2] * q[2])) + (q[3] * q[3]));
  return {q[0] / n, q[1] / n, q[2] / n, q[3] / n};
}

/// Exp map of a rotation vector (section 3.2).
[[nodiscard]] Quat4 qexp(const V3& phi) noexcept {
  const double t = std::sqrt(((phi[0] * phi[0]) + (phi[1] * phi[1])) + (phi[2] * phi[2]));
  if (t < kExpSmallAngleRad) {
    return qnormalize({1.0, 0.5 * phi[0], 0.5 * phi[1], 0.5 * phi[2]});
  }
  const double s = std::sin(0.5 * t) / t;
  return {std::cos(0.5 * t), s * phi[0], s * phi[1], s * phi[2]};
}

/// R(q), body -> world (section 1), each element as written there.
[[nodiscard]] Mat3 rot(const Quat4& q) noexcept {
  const double w = q[0];
  const double x = q[1];
  const double y = q[2];
  const double z = q[3];
  Mat3 r;
  r(0, 0) = 1.0 - (2.0 * ((y * y) + (z * z)));
  r(0, 1) = 2.0 * ((x * y) - (w * z));
  r(0, 2) = 2.0 * ((x * z) + (w * y));
  r(1, 0) = 2.0 * ((x * y) + (w * z));
  r(1, 1) = 1.0 - (2.0 * ((x * x) + (z * z)));
  r(1, 2) = 2.0 * ((y * z) - (w * x));
  r(2, 0) = 2.0 * ((x * z) - (w * y));
  r(2, 1) = 2.0 * ((y * z) + (w * x));
  r(2, 2) = 1.0 - (2.0 * ((x * x) + (y * y)));
  return r;
}

/// Error injection (section 6.3, steps 1 and 2).
[[nodiscard]] State inject(const State& x, const ErrorVector& dx) noexcept {
  State out;
  for (std::size_t i = 0; i < 3; ++i) {
    element(out.p, i) = element(x.p, i) + element(dx, kPos + i);
    element(out.v, i) = element(x.v, i) + element(dx, kVel + i);
    element(out.ba, i) = element(x.ba, i) + element(dx, kAccelBias + i);
    element(out.bg, i) = element(x.bg, i) + element(dx, kGyroBias + i);
    element(out.bp, i) = element(x.bp, i) + element(dx, kGnssBias + i);
  }
  out.bh = x.bh + dx[kAltBias];
  out.q = qnormalize(qmul(x.q, qexp({dx[kAtt], dx[kAtt + 1], dx[kAtt + 2]})));
  return out;
}

// --- Propagation (section 3) ---------------------------------------------------------------

/// The mechanization of section 3.1 and the values F is built from.
struct Mechanization {
  State x;   ///< Propagated nominal state.
  Mat3 rb;   ///< R̄
  V3 f{};    ///< Bias-corrected specific force.
  Quat4 dq{};
  V3 a{};  ///< Kinematic acceleration.
};

[[nodiscard]] Mechanization propagate_state(const State& x, const V3& f_meas, const V3& w_meas,
                                            double dt, double g0) noexcept {
  Mechanization m;
  m.f = {f_meas[0] - x.ba[0], f_meas[1] - x.ba[1], f_meas[2] - x.ba[2]};
  const V3 w{w_meas[0] - x.bg[0], w_meas[1] - x.bg[1], w_meas[2] - x.bg[2]};
  m.dq = qexp({w[0] * dt, w[1] * dt, w[2] * dt});
  const Quat4 q1 = qnormalize(qmul(x.q, m.dq));
  const Mat3 r0 = rot(x.q);
  const Mat3 r1 = rot(q1);
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      m.rb(i, j) = 0.5 * (r0(i, j) + r1(i, j));
    }
  }
  m.a = multiply(m.rb, m.f);
  m.a[2] = m.a[2] - g0;
  for (std::size_t i = 0; i < 3; ++i) {
    const double ai = element(m.a, i);
    element(m.x.p, i) =
        (element(x.p, i) + (element(x.v, i) * dt)) + (((0.5 * ai) * dt) * dt);
    element(m.x.v, i) = element(x.v, i) + (ai * dt);
  }
  m.x.q = q1;
  m.x.ba = x.ba;
  m.x.bg = x.bg;
  m.x.bp = x.bp;
  m.x.bh = x.bh;
  return m;
}

/// One row of F: its structurally non-zero elements in ascending column order. Every other
/// element of the row is a structural zero (section 3.3).
struct SparseRow {
  static constexpr std::size_t kMaxEntries = 7;
  std::array<std::size_t, kMaxEntries> col{};
  std::array<double, kMaxEntries> value{};
  std::size_t size = 0;

  void push(std::size_t c, double v) noexcept {
    element(col, size) = c;
    element(value, size) = v;
    ++size;
  }
};
using Transition = std::array<SparseRow, kErrorStates>;

/// F of section 3.3: the bias blocks are identity.
[[nodiscard]] Transition transition_matrix(const Mechanization& m, double dt) noexcept {
  Transition f{};
  const Mat3 rf = multiply(m.rb, skew(m.f));
  const Mat3 rdq = rot(m.dq);
  for (std::size_t i = 0; i < 3; ++i) {
    SparseRow& p = element(f, kPos + i);
    p.push(kPos + i, 1.0);
    p.push(kVel + i, dt);

    SparseRow& v = element(f, kVel + i);
    v.push(kVel + i, 1.0);
    for (std::size_t j = 0; j < 3; ++j) {
      v.push(kAtt + j, -rf(i, j) * dt);
    }
    for (std::size_t j = 0; j < 3; ++j) {
      v.push(kAccelBias + j, -m.rb(i, j) * dt);
    }

    SparseRow& t = element(f, kAtt + i);
    for (std::size_t j = 0; j < 3; ++j) {
      t.push(kAtt + j, rdq(j, i));  // R(Δq)ᵀ
    }
    t.push(kGyroBias + i, -dt);

    element(f, kAccelBias + i).push(kAccelBias + i, 1.0);
    element(f, kGyroBias + i).push(kGyroBias + i, 1.0);
    element(f, kGnssBias + i).push(kGnssBias + i, 1.0);
  }
  element(f, kAltBias).push(kAltBias, 1.0);
  return f;
}

/// Whether every element of `x` is finite.
[[nodiscard]] bool all_finite(const Covariance& x) noexcept {
  return std::ranges::all_of(x.data, [](double v) { return std::isfinite(v); });
}

/// F X: (FX)_ij = sum over k of F_ik X_kj, from 0.0 in ascending k (section 8.1). Section 8.1
/// allows skipping a term whose F_ik is a structural zero only when the other factor X_kj is
/// finite: the term is then ±0, and adding ±0 to a sum that starts at 0.0 changes nothing.
/// Next to an infinity or a NaN the term is NaN, and skipping it could leave a finite value
/// where the full sum is NaN. So the structural zeros are skipped only if all of X is finite,
/// and either way the result is the full sum bit for bit.
[[nodiscard]] Covariance multiply(const Transition& f, const Covariance& x) noexcept {
  Covariance out;
  const bool skip_zeros = all_finite(x);
  for (std::size_t i = 0; i < kErrorStates; ++i) {
    const SparseRow& row = element(f, i);
    std::size_t e = 0;  // the next non-zero element of the row
    for (std::size_t k = 0; k < kErrorStates; ++k) {
      double fik = 0.0;  // a structural zero of F
      if (e < row.size && element(row.col, e) == k) {
        fik = element(row.value, e);
        ++e;
      } else if (skip_zeros) {
        continue;
      }
      for (std::size_t j = 0; j < kErrorStates; ++j) {
        out(i, j) += fik * x(k, j);
      }
    }
  }
  return out;
}

/// Diagonal of Q (section 3.4).
[[nodiscard]] ErrorVector process_noise(const Params& p, double dt) noexcept {
  ErrorVector q{};
  const double vel = (p.accel_noise_density_mps2_rthz * p.accel_noise_density_mps2_rthz) * dt;
  const double att = (p.gyro_noise_density_radps_rthz * p.gyro_noise_density_radps_rthz) * dt;
  const double ba =
      (p.accel_bias_random_walk_mps2_rts * p.accel_bias_random_walk_mps2_rts) * dt;
  const double bg =
      (p.gyro_bias_random_walk_radps_rts * p.gyro_bias_random_walk_radps_rts) * dt;
  const double bp = (p.gnss_bias_random_walk_m_rts * p.gnss_bias_random_walk_m_rts) * dt;
  for (std::size_t i = 0; i < 3; ++i) {
    element(q, kVel + i) = vel;
    element(q, kAtt + i) = att;
    element(q, kAccelBias + i) = ba;
    element(q, kGyroBias + i) = bg;
    element(q, kGnssBias + i) = bp;
  }
  element(q, kAltBias) =
      (p.altimeter_bias_random_walk_m_rts * p.altimeter_bias_random_walk_m_rts) * dt;
  return q;
}

/// One propagation step of state and covariance (section 3). Returns the kinematic
/// acceleration of the step.
V3 propagate(const Params& params, State& x, Covariance& p, const V3& f_meas, const V3& w_meas,
             double dt) noexcept {
  const Mechanization m = propagate_state(x, f_meas, w_meas, dt, params.g0_mps2);
  const Transition f = transition_matrix(m, dt);
  // P <- sym((F P) Fᵀ + Q), section 3.5. C = (F P) Fᵀ is computed as its transpose
  // D = F (F P)ᵀ: C_ij and D_ji are the same terms F_jk (FP)_ik summed in the same ascending
  // k, so D_ji = C_ij exactly. Q is diagonal, and sym() reads both M_ij and M_ji, so
  // sym(D + Q) = sym(C + Q) element for element.
  Covariance d = multiply(f, transpose(multiply(f, p)));
  const ErrorVector q = process_noise(params, dt);
  for (std::size_t i = 0; i < kErrorStates; ++i) {
    d(i, i) += element(q, i);
  }
  p = symmetrized(d);
  x = m.x;
  return m.a;
}

// --- Measurement models (section 5) --------------------------------------------------------

template <std::size_t M>
struct Measurement {
  Vector<M> z{};
  Vector<M> h{};
  Matrix<M, kErrorStates> jacobian;  ///< H
  Vector<M> r{};                     ///< Diagonal of R_m.
};

/// GNSS position (section 5.1): the antenna position plus the receiver's bias.
[[nodiscard]] Measurement<3> gnss_position(const Params& params, const State& x,
                                           const V3& z) noexcept {
  Measurement<3> m;
  m.z = z;
  const Mat3 r = rot(x.q);
  const V3& ra = params.gnss_antenna_body_m;
  const V3 rr = multiply(r, ra);
  const Mat3 rs = multiply(r, skew(ra));
  for (std::size_t i = 0; i < 3; ++i) {
    element(m.h, i) = (element(x.p, i) + element(rr, i)) + element(x.bp, i);
    m.jacobian(i, kPos + i) = 1.0;
    m.jacobian(i, kGnssBias + i) = 1.0;
    for (std::size_t j = 0; j < 3; ++j) {
      m.jacobian(i, kAtt + j) = -rs(i, j);
    }
    const double s = element(params.gnss_position_sigma_m, i);
    element(m.r, i) = s * s;
  }
  return m;
}

/// Velocity of the body point `arm` (body frame, from the CoM), h = v + R (ω × arm), with the
/// IMU rate `w_meas` of the fused epoch (after the hold rule) less the estimated gyro bias
/// (sections 5.2 and 5.4). `var` is the variance of each component.
[[nodiscard]] Measurement<3> point_velocity(const State& x, const V3& w_meas, const V3& arm,
                                            const V3& z, double var) noexcept {
  Measurement<3> m;
  m.z = z;
  const Mat3 r = rot(x.q);
  const V3 w{w_meas[0] - x.bg[0], w_meas[1] - x.bg[1], w_meas[2] - x.bg[2]};
  const V3 wxr = cross3(w, arm);
  const V3 rw = multiply(r, wxr);
  const Mat3 rsw = multiply(r, skew(wxr));
  const Mat3 rsa = multiply(r, skew(arm));
  for (std::size_t i = 0; i < 3; ++i) {
    element(m.h, i) = element(x.v, i) + element(rw, i);
    m.jacobian(i, kVel + i) = 1.0;
    for (std::size_t j = 0; j < 3; ++j) {
      m.jacobian(i, kAtt + j) = -rsw(i, j);
      m.jacobian(i, kGyroBias + j) = rsa(i, j);
    }
    element(m.r, i) = var;
  }
  return m;
}

/// GNSS velocity (section 5.2): the antenna velocity.
[[nodiscard]] Measurement<3> gnss_velocity(const Params& params, const State& x,
                                           const V3& w_meas, const V3& z) noexcept {
  return point_velocity(x, w_meas, params.gnss_antenna_body_m, z,
                        params.gnss_velocity_sigma_mps * params.gnss_velocity_sigma_mps);
}

/// Laser altimeter: the slant range s plus the altimeter's bias (section 5.3), with c = R₃₃.
struct AltimeterModel {
  Measurement<1> m;
  double c = 0.0;
};

[[nodiscard]] AltimeterModel altimeter(const Params& params, const State& x,
                                       double range) noexcept {
  AltimeterModel a;
  const Mat3 r = rot(x.q);
  const V3& rm = params.altimeter_mount_body_m;
  a.c = r(2, 2);
  const V3 rho{r(2, 0), r(2, 1), r(2, 2)};  // third row of R
  double rho_rm = 0.0;
  rho_rm += rho[0] * rm[0];
  rho_rm += rho[1] * rm[1];
  rho_rm += rho[2] * rm[2];
  const double s = (x.p[2] + rho_rm) / a.c;  // the slant range; c = 0 at 90 degrees of tilt
  a.m.z = {range};
  a.m.h = {s + x.bh};
  a.m.jacobian(0, kPos + 2) = 1.0 / a.c;
  const V3 jt = cross3(rho, {-rm[0], -rm[1], s - rm[2]});
  for (std::size_t j = 0; j < 3; ++j) {
    a.m.jacobian(0, kAtt + j) = element(jt, j) / a.c;
  }
  a.m.jacobian(0, kAltBias) = 1.0;
  a.m.r = {params.altimeter_sigma_m * params.altimeter_sigma_m};
  return a;
}

/// r_b: the base center relative to the CoM, body frame (section 5.4).
[[nodiscard]] V3 base_arm(const Params& params) noexcept {
  return {0.0, 0.0, -params.com_height_above_base_m};
}

/// Zero-velocity pseudo-measurement (section 5.4): the base center is at rest, with the IMU rate
/// `w_meas` of the fused epoch.
[[nodiscard]] Measurement<3> zupt(const Params& params, const State& x,
                                  const V3& w_meas) noexcept {
  return point_velocity(x, w_meas, base_arm(params), {0.0, 0.0, 0.0},
                        params.zupt_sigma_mps * params.zupt_sigma_mps);
}

/// Height of the base center above z = 0 (section 5.4).
[[nodiscard]] double base_height_m(const Params& params, const State& x) noexcept {
  return x.p[2] - (rot(x.q)(2, 2) * params.com_height_above_base_m);
}

// --- Update (section 6, 8.2) ---------------------------------------------------------------

/// Cholesky S = L Lᵀ (section 8.2); false if a pivot is not > 0 (or NaN).
template <std::size_t M>
[[nodiscard]] bool cholesky(const Matrix<M, M>& s, Matrix<M, M>& lo) noexcept {
  for (std::size_t j = 0; j < M; ++j) {
    double d = s(j, j);
    for (std::size_t k = 0; k < j; ++k) {
      d -= lo(j, k) * lo(j, k);
    }
    if (!(d > 0.0)) {
      return false;
    }
    lo(j, j) = std::sqrt(d);
    for (std::size_t i = j + 1; i < M; ++i) {
      double t = s(i, j);
      for (std::size_t k = 0; k < j; ++k) {
        t -= lo(i, k) * lo(j, k);
      }
      lo(i, j) = t / lo(j, j);
    }
  }
  return true;
}

/// Solves L w = b (section 8.2).
template <std::size_t M>
[[nodiscard]] Vector<M> forward(const Matrix<M, M>& lo, const Vector<M>& b) noexcept {
  Vector<M> w{};
  for (std::size_t i = 0; i < M; ++i) {
    double t = element(b, i);
    for (std::size_t k = 0; k < i; ++k) {
      t -= lo(i, k) * element(w, k);
    }
    element(w, i) = t / lo(i, i);
  }
  return w;
}

/// Solves Lᵀ x = w (section 8.2).
template <std::size_t M>
[[nodiscard]] Vector<M> backward(const Matrix<M, M>& lo, const Vector<M>& w) noexcept {
  Vector<M> x{};
  for (std::size_t n = M; n > 0; --n) {
    const std::size_t i = n - 1;
    double t = element(w, i);
    for (std::size_t k = i + 1; k < M; ++k) {
      t -= lo(k, i) * element(x, k);
    }
    element(x, i) = t / lo(i, i);
  }
  return x;
}

/// Cholesky factor of S = H U + R with U = P Hᵀ (sections 6.1 and 8.2); U is returned too.
template <std::size_t M>
[[nodiscard]] bool innovation_factor(const Covariance& p, const Measurement<M>& meas,
                                     Matrix<kErrorStates, M>& u, Matrix<M, M>& lo) noexcept {
  u = multiply(p, transpose(meas.jacobian));  // U = P Hᵀ
  Matrix<M, M> s = multiply(meas.jacobian, u);  // S = H U
  for (std::size_t i = 0; i < M; ++i) {
    s(i, i) += element(meas.r, i);
  }
  return cholesky(s, lo);
}

/// Gated Joseph-form update with injection and reset (sections 6.1 to 6.3). Returns true if
/// the measurement was accepted (state and covariance updated), false if it was rejected
/// (both unchanged). `d2_out`, if given, receives the gate's d² once S has factored.
template <std::size_t M>
[[nodiscard]] bool update(State& x, Covariance& p, const Measurement<M>& meas, double gate,
                          std::optional<double>* d2_out = nullptr) noexcept {
  // 6.1: innovation, S and the gate.
  Vector<M> y{};
  for (std::size_t i = 0; i < M; ++i) {
    element(y, i) = element(meas.z, i) - element(meas.h, i);
  }
  Matrix<kErrorStates, M> u;
  Matrix<M, M> lo;
  if (!innovation_factor(p, meas, u, lo)) {
    return false;
  }
  const Vector<M> w = forward(lo, y);
  double d2 = 0.0;
  for (std::size_t i = 0; i < M; ++i) {
    d2 += element(w, i) * element(w, i);
  }
  if (d2_out != nullptr) {
    *d2_out = d2;
  }
  if (!(d2 <= gate)) {
    return false;
  }

  // 6.2: gain, row by row, and the Joseph form.
  Matrix<kErrorStates, M> k;
  for (std::size_t row = 0; row < kErrorStates; ++row) {
    Vector<M> ur{};
    for (std::size_t l = 0; l < M; ++l) {
      element(ur, l) = u(row, l);
    }
    const Vector<M> kr = backward(lo, forward(lo, ur));
    for (std::size_t l = 0; l < M; ++l) {
      k(row, l) = element(kr, l);
    }
  }
  const ErrorVector dx = multiply(k, y);
  Covariance a = multiply(k, meas.jacobian);
  for (std::size_t i = 0; i < kErrorStates; ++i) {
    for (std::size_t j = 0; j < kErrorStates; ++j) {
      a(i, j) = (i == j ? 1.0 : 0.0) - a(i, j);
    }
  }
  Covariance c1 = multiply(multiply(a, p), transpose(a));
  for (std::size_t i = 0; i < kErrorStates; ++i) {
    for (std::size_t j = 0; j < kErrorStates; ++j) {
      double b = 0.0;  // (K R Kᵀ)_ij in the form of section 6.2, step 4
      for (std::size_t l = 0; l < M; ++l) {
        b += (k(i, l) * element(meas.r, l)) * k(j, l);
      }
      c1(i, j) += b;
    }
  }
  const Covariance c1s = symmetrized(c1);

  // 6.3: injection and reset.
  x = inject(x, dx);
  Covariance g = identity<kErrorStates>();
  const Mat3 hs = skew({0.5 * dx[kAtt], 0.5 * dx[kAtt + 1], 0.5 * dx[kAtt + 2]});
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      g(kAtt + i, kAtt + j) -= hs(i, j);
    }
  }
  p = symmetrized(multiply(multiply(g, c1s), transpose(g)));
  return true;
}

[[nodiscard]] std::uint32_t saturating_increment(std::uint32_t n) noexcept {
  return n == std::numeric_limits<std::uint32_t>::max() ? n : n + 1U;
}

[[nodiscard]] std::uint32_t positive(int n) noexcept {
  return n < 1 ? 1U : static_cast<std::uint32_t>(n);
}

/// fusion.lag_frames, which load_nav_config bounds to [1, kMaxLagFrames] with the same constant.
/// Params built another way with a lag the buffer cannot hold stop the program: shortening the
/// lag would quietly run another filter than the reference.
[[nodiscard]] std::size_t checked_lag(int lag_frames) noexcept {
  if (lag_frames < 1 || std::cmp_greater(lag_frames, kMaxLagFrames)) {
    static_cast<void>(std::fputs(
        "NavFilter: fusion.lag_frames is outside [1, kMaxLagFrames] (docs/nav.md 9.2)\n", stderr));
    std::abort();
  }
  return static_cast<std::size_t>(lag_frames);
}

/// The nominal state vector from one value per element: a list that is too short or too long
/// does not compile.
template <typename... T>
[[nodiscard]] Vector<kNominalStates> nominal_vector(T... values) noexcept {
  static_assert(sizeof...(T) == kNominalStates, "one value per nominal state (section 2)");
  return {values...};
}

[[nodiscard]] double distance(const V3& a, const V3& b) noexcept {
  const V3 d{a[0] - b[0], a[1] - b[1], a[2] - b[2]};
  return norm3(d);
}

}  // namespace

// --- Building blocks of the measurement management (section 12) -----------------------------

Matrix<3, 3> rotation(const Vector<4>& q) noexcept { return rot(q); }

Vector<4> rotation_quaternion(const Vector<3>& phi) noexcept { return qexp(phi); }

void propagate_one(const Params& params, State& x, Covariance& p, const Vector<3>& f_meas,
                   const Vector<3>& w_meas, double dt) noexcept {
  (void)propagate(params, x, p, f_meas, w_meas, dt);
}

bool gnss_position_factor(const Params& params, const State& x, const Covariance& p,
                          Vector<3>& h, Matrix<3, 3>& lo) noexcept {
  const Measurement<3> m = gnss_position(params, x, {0.0, 0.0, 0.0});
  h = m.h;
  Matrix<kErrorStates, 3> u;
  return innovation_factor(p, m, u, lo);
}

bool altimeter_factor(const Params& params, const State& x, const Covariance& p, double& h,
                      double& lo) noexcept {
  const AltimeterModel a = altimeter(params, x, 0.0);
  h = a.m.h[0];
  Matrix<kErrorStates, 1> u;
  Matrix<1, 1> l;
  const bool ok = innovation_factor(p, a.m, u, l);
  lo = l(0, 0);
  return ok;
}

// --- Construction from the configuration files -----------------------------------------------

std::optional<std::string> make_params(const VehicleConfig& vehicle, const SiteConfig& site,
                                       const NavConfig& nav, Params& out) {
  const Pad* const launch = site.pad(site.launch_pad_id);
  if (launch == nullptr) {
    return "site: launch pad " + std::to_string(site.launch_pad_id) + " is not a pad";
  }
  Params p;
  p.g0_mps2 = vehicle.g0_mps2;
  p.com_height_above_base_m = vehicle.com_height_above_base_m;
  p.gyro_noise_density_radps_rthz = vehicle.gyro_noise_density_radps_rthz;
  p.gyro_bias_instability_radps = vehicle.gyro_bias_instability_radps;
  p.accel_noise_density_mps2_rthz = vehicle.accel_noise_density_mps2_rthz;
  p.accel_bias_instability_mps2 = vehicle.accel_bias_instability_mps2;
  p.gnss_position_sigma_m = vehicle.gnss_position_sigma_m.to_array();
  p.gnss_velocity_sigma_mps = vehicle.gnss_velocity_sigma_mps;
  p.gnss_antenna_body_m = vehicle.gnss_antenna_body_m.to_array();
  p.altimeter_max_range_m = vehicle.altimeter_max_range_m;
  p.altimeter_sigma_m = vehicle.altimeter_sigma_m;
  p.altimeter_mount_body_m = vehicle.altimeter_mount_body_m.to_array();
  p.launch_pad_position_m = launch->position_m.to_array();
  p.alignment_frames = nav.alignment.frames;
  p.initial_yaw_rad = nav.alignment.initial_yaw_rad;
  p.position_sigma_m = nav.alignment.position_sigma_m.to_array();
  p.velocity_sigma_mps = nav.alignment.velocity_sigma_mps;
  p.tilt_sigma_rad = nav.alignment.tilt_sigma_rad;
  p.yaw_sigma_rad = nav.alignment.yaw_sigma_rad;
  p.gnss_bias_sigma_m = nav.alignment.gnss_bias_sigma_m.to_array();
  p.altimeter_bias_sigma_m = nav.alignment.altimeter_bias_sigma_m;
  p.accel_bias_random_walk_mps2_rts = nav.process.accel_bias_random_walk_mps2_rts;
  p.gyro_bias_random_walk_radps_rts = nav.process.gyro_bias_random_walk_radps_rts;
  p.gnss_bias_random_walk_m_rts = nav.process.gnss_bias_random_walk_m_rts;
  p.altimeter_bias_random_walk_m_rts = nav.process.altimeter_bias_random_walk_m_rts;
  p.lag_frames = nav.fusion.lag_frames;
  p.max_gnss_latency_s = nav.fusion.max_gnss_latency_s;
  p.gnss_outage_degraded_s = nav.fusion.gnss_outage_degraded_s;
  p.gnss_position_chi2 = nav.gating.gnss_position_chi2;
  p.gnss_velocity_chi2 = nav.gating.gnss_velocity_chi2;
  p.altimeter_chi2 = nav.gating.altimeter_chi2;
  p.zupt_chi2 = nav.gating.zupt_chi2;
  p.altimeter_min_range_m = nav.altimeter.min_range_m;
  p.altimeter_max_tilt_rad = nav.altimeter.max_tilt_rad;
  p.zupt_window_frames = nav.zupt.window_frames;
  p.zupt_max_specific_force_error_mps2 = nav.zupt.max_specific_force_error_mps2;
  p.zupt_max_rate_radps = nav.zupt.max_rate_radps;
  p.zupt_max_base_height_m = nav.zupt.max_base_height_m;
  p.zupt_max_speed_mps = nav.zupt.max_speed_mps;
  p.zupt_sigma_mps = nav.zupt.sigma_mps;
  p.gnss_reject_limit = nav.recovery.gnss_reject_limit;
  p.altimeter_reject_limit = nav.recovery.altimeter_reject_limit;
  p.confirm_fixes = nav.recovery.confirm_fixes;
  p.max_imu_hold_frames = nav.recovery.max_imu_hold_frames;
  p.reset_attitude_sigma_rad = nav.recovery.reset_attitude_sigma_rad;
  // Section 12, as mm_ref.mgmt_params_from_config.
  ManagementParams& m = p.management;
  const auto units = [](const std::array<Vec3, kSensorUnits>& v) {
    UnitVectors out_units{};
    for (std::size_t u = 0; u < kManagedUnits; ++u) {
      element(out_units, u) = element(v, u).to_array();
    }
    return out_units;
  };
  m.enabled = nav.management.enabled;
  m.imu_mount_body_m = units(vehicle.imu_mount_body_m);
  m.imu_misalignment_rad = units(vehicle.imu_misalignment_rad);
  m.gyro_range_radps = vehicle.imu_gyro_range_radps;
  m.accel_range_mps2 = vehicle.imu_accel_range_mps2;
  m.accel_noise_density_mps2_rthz = vehicle.accel_noise_density_mps2_rthz;
  m.gyro_noise_density_radps_rthz = vehicle.gyro_noise_density_radps_rthz;
  m.accel_bias_instability_mps2 = vehicle.accel_bias_instability_mps2;
  m.gyro_bias_instability_radps = vehicle.gyro_bias_instability_radps;
  m.gnss_antenna_body_m = units(vehicle.gnss_antennas_body_m);
  m.gnss_position_range_m = vehicle.gnss_position_range_m;
  m.gnss_velocity_range_mps = vehicle.gnss_velocity_range_mps;
  m.gnss_position_sigma_m = vehicle.gnss_position_sigma_m.to_array();
  m.gnss_position_bias_sigma_m = vehicle.gnss_position_bias_sigma_m.to_array();
  m.gnss_velocity_sigma_mps = vehicle.gnss_velocity_sigma_mps;
  m.altimeter_mount_body_m = units(vehicle.altimeter_mounts_body_m);
  m.altimeter_max_range_m = vehicle.altimeter_max_range_m;
  m.altimeter_sigma_m = vehicle.altimeter_sigma_m;
  m.altimeter_bias_sigma_m = vehicle.altimeter_bias_sigma_m;
  m.imu_window = nav.imu_management.window_frames;
  m.accel_threshold_mps2 = nav.imu_management.accel_threshold_mps2;
  m.gyro_threshold_radps = nav.imu_management.gyro_threshold_radps;
  m.imu_isolate = nav.imu_management.isolate_frames;
  m.imu_implausible_isolate = nav.imu_management.implausible_isolate_frames;
  m.imu_set_change_misalignment_rad = nav.imu_management.set_change_misalignment_rad;
  m.gnss_window = nav.gnss_management.window_fixes;
  m.gnss_position_threshold_m = nav.gnss_management.position_threshold_m.to_array();
  m.gnss_velocity_threshold_mps = nav.gnss_management.velocity_threshold_mps;
  m.gnss_isolate = nav.gnss_management.isolate_fixes;
  m.gnss_implausible_isolate = nav.gnss_management.implausible_isolate_fixes;
  m.calibration_fixes = nav.gnss_management.calibration_fixes;
  m.calibration_limit_m = nav.gnss_management.calibration_limit_m.to_array();
  m.gnss_set_change_sigma_m = nav.gnss_management.set_change_sigma_m.to_array();
  m.gnss_tie_break_separation = nav.gnss_management.tie_break_separation;
  m.altimeter_window = nav.altimeter_management.window_samples;
  m.altimeter_threshold_m = nav.altimeter_management.threshold_m;
  m.altimeter_isolate = nav.altimeter_management.isolate_samples;
  m.altimeter_implausible_isolate = nav.altimeter_management.implausible_isolate_samples;
  m.altimeter_set_change_sigma_m = nav.altimeter_management.set_change_sigma_m;
  m.altimeter_tie_break_separation = nav.altimeter_management.tie_break_separation;
  m.gnss_bias_limit_sigmas = nav.monitor.gnss_bias_limit_sigmas;
  m.altimeter_bias_limit_sigmas = nav.monitor.altimeter_bias_limit_sigmas;
  m.nis_window = nav.monitor.nis_window;
  m.gnss_nis_limit = nav.monitor.gnss_nis_limit;
  m.altimeter_nis_limit = nav.monitor.altimeter_nis_limit;
  out = p;
  return std::nullopt;
}

Frame make_frame(const msgs::SensorFrame& packet, const msgs::PacketMeta& meta) noexcept {
  // Unit A of each kind: measurement management (section 12) is off.
  const SensorSample frame = unit_view(packet);
  Frame f;
  f.tick = meta.tick;
  f.met_us = meta.met_us;
  f.imu_specific_force_mps2 = frame.imu_specific_force_mps2;
  f.imu_angular_rate_radps = frame.imu_angular_rate_radps;
  f.imu_valid = frame.imu_valid;
  f.gnss_position_m = frame.gnss_position_m;
  f.gnss_velocity_mps = frame.gnss_velocity_mps;
  f.gnss_valid = frame.gnss_valid;
  f.gnss_fix_count = frame.gnss_fix_count;
  f.gnss_time_met_us = frame.gnss_time_met_us;
  f.altimeter_range_m = frame.altimeter_range_m;
  f.altimeter_valid = frame.altimeter_valid;
  f.altimeter_count = frame.altimeter_count;
  f.altimeter_time_met_us = frame.altimeter_time_met_us;
  return f;
}

Vector<kNominalStates> State::vector() const noexcept {
  return nominal_vector(p[0], p[1], p[2], v[0], v[1], v[2], q[0], q[1], q[2], q[3], ba[0], ba[1],
                        ba[2], bg[0], bg[1], bg[2], bp[0], bp[1], bp[2], bh);
}

// --- The filter (sections 4 and 7) -------------------------------------------------------------

NavFilter::NavFilter(const Params& params) noexcept
    : params_(params),
      lag_(checked_lag(params.lag_frames)),
      alignment_frames_(positive(params.alignment_frames)),
      zupt_window_(positive(params.zupt_window_frames)),
      reject_limit_(positive(params.gnss_reject_limit)),
      alt_reject_limit_(positive(params.altimeter_reject_limit)),
      confirm_fixes_(positive(params.confirm_fixes)),
      max_hold_(positive(params.max_imu_hold_frames)),
      degraded_after_us_(seconds_to_us(params.gnss_outage_degraded_s)),
      cos_max_tilt_(std::cos(params.altimeter_max_tilt_rad)) {}

void NavFilter::count(Counter c) noexcept {
  std::uint32_t& n = element(counts_, static_cast<std::size_t>(c));
  ++n;
}

NavFilter::Epoch& NavFilter::buffered(std::size_t i) noexcept {
  return element(buffer_, (head_ + i) % kBufferCapacity);
}

const NavFilter::Epoch& NavFilter::buffered(std::size_t i) const noexcept {
  return element(buffer_, (head_ + i) % kBufferCapacity);
}

NavFilter::Epoch* NavFilter::epoch_at(std::uint64_t met_us) noexcept {
  for (std::size_t i = 0; i < size_; ++i) {
    Epoch& e = buffered(i);
    if (e.met_us == met_us) {
      return &e;
    }
  }
  return nullptr;
}

// -- section 7.1 and 7.2: alignment and initialization --

void NavFilter::align(const Frame& frame, bool imu_ok) noexcept {
  if (imu_ok) {
    for (std::size_t i = 0; i < 3; ++i) {
      element(align_sum_, i) += element(frame.imu_specific_force_mps2, i);
    }
    ++align_n_;
    status_ = msgs::NavStatus::kAligning;
  } else {
    align_sum_ = {0.0, 0.0, 0.0};
    align_n_ = 0;
  }
  if (align_n_ == alignment_frames_) {
    initialize(frame);
  }
}

void NavFilter::initialize(const Frame& frame) noexcept {
  const Params& p = params_;
  const auto n = static_cast<double>(align_n_);
  const V3 m{align_sum_[0] / n, align_sum_[1] / n, align_sum_[2] / n};
  const double norm = std::sqrt(((m[0] * m[0]) + (m[1] * m[1])) + (m[2] * m[2]));
  const V3 u{m[0] / norm, m[1] / norm, m[2] / norm};
  const double roll = std::atan2(u[1], u[2]);
  const double pitch = std::atan2(-u[0], std::sqrt((u[1] * u[1]) + (u[2] * u[2])));
  const double yaw = p.initial_yaw_rad;
  const Quat4 qx{std::cos(0.5 * roll), std::sin(0.5 * roll), 0.0, 0.0};
  const Quat4 qy{std::cos(0.5 * pitch), 0.0, std::sin(0.5 * pitch), 0.0};
  const Quat4 qz{std::cos(0.5 * yaw), 0.0, 0.0, std::sin(0.5 * yaw)};
  const Quat4 q = qnormalize(qmul(qmul(qz, qy), qx));
  const V3 lever = multiply(rot(q), V3{0.0, 0.0, p.com_height_above_base_m});

  x_ = State{};
  for (std::size_t i = 0; i < 3; ++i) {
    element(x_.p, i) = element(p.launch_pad_position_m, i) + element(lever, i);
  }
  x_.q = q;

  const double vel = p.velocity_sigma_mps * p.velocity_sigma_mps;
  const double ba = p.accel_bias_instability_mps2 * p.accel_bias_instability_mps2;
  const double bg = p.gyro_bias_instability_radps * p.gyro_bias_instability_radps;
  // The 19 variances of section 7.2; every other entry is 0.
  p_ = Covariance{};
  for (std::size_t i = 0; i < 3; ++i) {
    const double s = element(p.position_sigma_m, i);
    p_(kPos + i, kPos + i) = s * s;
    p_(kVel + i, kVel + i) = vel;
    p_(kAccelBias + i, kAccelBias + i) = ba;
    p_(kGyroBias + i, kGyroBias + i) = bg;
    const double sb = element(p.gnss_bias_sigma_m, i);
    p_(kGnssBias + i, kGnssBias + i) = sb * sb;
  }
  p_(kAtt, kAtt) = p.tilt_sigma_rad * p.tilt_sigma_rad;
  p_(kAtt + 1, kAtt + 1) = p.tilt_sigma_rad * p.tilt_sigma_rad;
  p_(kAtt + 2, kAtt + 2) = p.yaw_sigma_rad * p.yaw_sigma_rad;
  p_(kAltBias, kAltBias) = p.altimeter_bias_sigma_m * p.altimeter_bias_sigma_m;

  fused_met_us_ = frame.met_us;
  init_met_us_ = frame.met_us;
  last_pos_time_us_ = frame.met_us;
  last_f_ = frame.imu_specific_force_mps2;
  last_w_ = frame.imu_angular_rate_radps;
  head_ = 0;
  size_ = 0;
  invalid_ = false;
  confirming_ = false;
  confirm_ = 0;
  reject_run_ = 0;
  alt_reject_run_ = 0;
  initialized_ = true;
  status_ = msgs::NavStatus::kNominal;
}

// -- section 4.3: attaching measurements --

void NavFilter::attach(const Frame& frame) noexcept {
  if (frame.gnss_fix_count != prev_gnss_count_ && frame.gnss_valid) {
    const std::uint64_t t = frame.gnss_time_met_us;
    if (t > init_met_us_ && finite3(frame.gnss_position_m) && finite3(frame.gnss_velocity_mps)) {
      Epoch* const target = epoch_at(t);
      if (target == nullptr) {
        count(Counter::kGnssLate);
      } else {
        if (target->has_gnss) {
          count(Counter::kGnssLate);  // the replaced fix
        }
        target->has_gnss = true;
        target->gnss_time_us = t;
        target->gnss_position = frame.gnss_position_m;
        target->gnss_velocity = frame.gnss_velocity_mps;
      }
    }
  }
  if (frame.altimeter_count != prev_alt_count_ && frame.altimeter_valid) {
    const std::uint64_t t = frame.altimeter_time_met_us;
    const double z = frame.altimeter_range_m;
    if (t > init_met_us_ && std::isfinite(z) && params_.altimeter_min_range_m <= z &&
        z <= params_.altimeter_max_range_m) {
      Epoch* const target = epoch_at(t);
      if (target == nullptr) {
        count(Counter::kAltimeterLate);
      } else {
        if (target->has_altimeter) {
          count(Counter::kAltimeterLate);  // the replaced sample
        }
        target->has_altimeter = true;
        target->altimeter_range = z;
      }
    }
  }
}

// -- section 7.4: divergence and GNSS reset --

void NavFilter::invalidate() noexcept {
  invalid_ = true;
  confirming_ = false;
  confirm_ = 0;
  // No effect, kept to follow hs_nav_ref.py line by line: the altimeter run counts only while
  // valid, and the reset that ends INVALID clears it.
  alt_reject_run_ = 0;
}

bool NavFilter::can_reset(const Epoch& e) const noexcept {
  // `e` has left the buffer: the epochs still in it are the newer ones.
  bool held = e.held;
  for (std::size_t i = 0; i < size_; ++i) {
    held = held || buffered(i).held;
  }
  return !held;
}

void NavFilter::gnss_reset(const Epoch& e) noexcept {
  const Params& p = params_;
  const V3 before = x_.p;
  const Mat3 r = rot(x_.q);
  const V3& ra = p.gnss_antenna_body_m;
  const V3 rr = multiply(r, ra);
  const V3 w{e.imu_w[0] - x_.bg[0], e.imu_w[1] - x_.bg[1], e.imu_w[2] - x_.bg[2]};
  const V3 rw = multiply(r, cross3(w, ra));
  // Step 1: the fix less the lever arm and the estimated receiver bias.
  for (std::size_t i = 0; i < 3; ++i) {
    element(x_.p, i) = (element(e.gnss_position, i) - element(rr, i)) - element(x_.bp, i);
    element(x_.v, i) = element(e.gnss_velocity, i) - element(rw, i);
  }
  // Step 2: clear the rows and columns of δp and δv, against all 19 states.
  for (std::size_t i = kPos; i < kVel + 3; ++i) {
    for (std::size_t j = 0; j < kErrorStates; ++j) {
      p_(i, j) = 0.0;
      p_(j, i) = 0.0;
    }
  }
  // Step 3: the new position error is -δb_p minus the fix's noise. The position takes the bias's
  // covariance, negated against every other state from δθ on, plus the fix's variance.
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = kAtt; j < kErrorStates; ++j) {
      p_(kPos + i, j) = -p_(kGnssBias + i, j);
      p_(j, kPos + i) = p_(kPos + i, j);
    }
  }
  for (std::size_t i = 0; i < 3; ++i) {
    for (std::size_t j = 0; j < 3; ++j) {
      p_(kPos + i, kPos + j) = p_(kGnssBias + i, kGnssBias + j);
    }
    const double s = element(p.gnss_position_sigma_m, i);
    p_(kPos + i, kPos + i) = p_(kGnssBias + i, kGnssBias + i) + (s * s);
  }
  // Step 4: the velocity variance of the fix.
  const double vel = p.gnss_velocity_sigma_mps * p.gnss_velocity_sigma_mps;
  for (std::size_t i = 0; i < 3; ++i) {
    p_(kVel + i, kVel + i) = vel;
  }
  // Step 5: the attitude floor.
  const double floor = p.reset_attitude_sigma_rad * p.reset_attitude_sigma_rad;
  for (std::size_t i = kAtt; i < kAtt + 3; ++i) {
    // std::max(a, b) is (a < b) ? b : a: "if P_ii < floor, P_ii <- floor", NaN included.
    p_(i, i) = std::max(p_(i, i), floor);
  }
  // Step 6.
  count(Counter::kNavResets);
  last_pos_time_us_ = e.gnss_time_us;
  invalid_ = true;
  confirming_ = true;
  confirm_ = 0;
  reject_run_ = 0;
  alt_reject_run_ = 0;
  last_reset_shift_m_ = distance(x_.p, before);
}

// -- section 4.4: fusing the oldest epoch --

void NavFilter::fuse_gnss(const Epoch& e) noexcept {
  const Params& p = params_;
  if (invalid_ && !confirming_) {
    // Waiting for a reset.
    if (can_reset(e)) {
      gnss_reset(e);
    }
    return;  // the fix is used up, not counted
  }
  std::optional<double> d2;
  const bool position_accepted =
      update(x_, p_, gnss_position(p, x_, e.gnss_position), p.gnss_position_chi2, &d2);
  note_gate(GatedUpdate::Kind::kGnssPosition, d2);
  if (position_accepted) {
    count(Counter::kGnssPosAccepted);
    last_pos_time_us_ = e.gnss_time_us;
    reject_run_ = 0;
    if (confirming_) {
      ++confirm_;
      if (confirm_ >= confirm_fixes_) {
        confirming_ = false;
        invalid_ = false;
      }
    }
  } else {
    count(Counter::kGnssPosRejected);
    reject_run_ = saturating_increment(reject_run_);
    if (confirming_) {
      // The reset was not confirmed: wait for the next reset.
      confirming_ = false;
      // No effect, kept to follow hs_nav_ref.py line by line: waiting for a reset never reads
      // the run, and the reset clears it.
      reject_run_ = 0;
      return;
    }
    if (reject_run_ >= reject_limit_) {
      if (can_reset(e)) {
        gnss_reset(e);
      } else {
        invalidate();  // a held IMU: the next usable fix resets
      }
      return;
    }
  }
  const bool accepted =
      update(x_, p_, gnss_velocity(p, x_, e.imu_w, e.gnss_velocity), p.gnss_velocity_chi2);
  count(accepted ? Counter::kGnssVelAccepted : Counter::kGnssVelRejected);
}

void NavFilter::fuse_oldest() noexcept {
  const Params& p = params_;
  const Epoch e = buffered(0);
  head_ = (head_ + 1) % kBufferCapacity;
  --size_;

  (void)propagate(p, x_, p_, e.imu_f, e.imu_w, interval_s(e.met_us, fused_met_us_));
  fused_met_us_ = e.met_us;
  if (e.has_gnss) {
    fuse_gnss(e);
  }
  if (e.has_altimeter) {
    fuse_altimeter(e);
  }
  if (e.zupt && base_height_m(p, x_) <= p.zupt_max_base_height_m &&
      norm3(x_.v) <= p.zupt_max_speed_mps) {
    const bool accepted = update(x_, p_, zupt(p, x_, e.imu_w), p.zupt_chi2);
    count(accepted ? Counter::kZuptAccepted : Counter::kZuptRejected);
  }
}

void NavFilter::fuse_altimeter(const Epoch& e) noexcept {
  const AltimeterModel alt = altimeter(params_, x_, e.altimeter_range);
  // Skipped (not counted) when too tilted. No h > 0 condition: an in-range return with h <= 0
  // is a gross disagreement for the gate and the recovery logic (section 5.3).
  const bool usable = alt.c >= cos_max_tilt_;  // false for NaN, as in the reference
  if (!usable) {
    return;
  }
  std::optional<double> d2;
  const bool accepted = update(x_, p_, alt.m, params_.altimeter_chi2, &d2);
  note_gate(GatedUpdate::Kind::kAltimeter, d2);
  count(accepted ? Counter::kAltimeterAccepted : Counter::kAltimeterRejected);
  // Altimeter with recovery (section 7.4).
  if (accepted) {
    alt_reject_run_ = 0;
  } else if (confirming_) {
    confirming_ = false;  // the altimeter refuses the reset: the next usable fix resets
  } else if (!invalid_) {
    // `!invalid_` changes nothing (kept as in hs_nav_ref.py): while waiting for a reset,
    // invalidate() would set the state it is already in, and the run itself is not read.
    alt_reject_run_ = saturating_increment(alt_reject_run_);
    if (alt_reject_run_ >= alt_reject_limit_) {
      invalidate();  // no reset: the next fix decides
    }
  }
}

// -- section 4.2: one SensorFrame --

bool NavFilter::stationary(const V3& f, const V3& w) const noexcept {
  return std::abs(norm3(f) - params_.g0_mps2) <= params_.zupt_max_specific_force_error_mps2 &&
         norm3(w) <= params_.zupt_max_rate_radps;
}

const Record& NavFilter::step(const Frame& frame) noexcept {
  if (have_prev_ && frame.met_us <= prev_met_us_) {
    // Not after the previous processed frame: ignored, nothing changes (step 1).
    record_.tick = frame.tick;
    record_.met_us = frame.met_us;
    return record_;
  }
  gated_size_ = 0;
  const V3& f = frame.imu_specific_force_mps2;
  const V3& w = frame.imu_angular_rate_radps;
  const bool imu_ok = frame.imu_valid && finite3(f) && finite3(w);
  still_run_ = imu_ok && stationary(f, w) ? saturating_increment(still_run_) : 0U;
  imu_hold_ = imu_ok ? 0U : saturating_increment(imu_hold_);

  if (!initialized_) {
    align(frame, imu_ok);
  } else {
    if (imu_ok) {
      last_f_ = f;
      last_w_ = w;
    }
    Epoch& e = element(buffer_, (head_ + size_) % kBufferCapacity);
    e = Epoch{};
    e.met_us = frame.met_us;
    e.imu_f = last_f_;
    e.imu_w = last_w_;
    e.held = !imu_ok;
    e.zupt = still_run_ >= zupt_window_;
    ++size_;
    attach(frame);
    while (size_ > lag_) {
      fuse_oldest();
    }
    if (imu_hold_ >= max_hold_) {
      invalidate();
    }
    // Integer microseconds: the comparison is exact (section 7.3).
    const std::int64_t outage_us =
        static_cast<std::int64_t>(frame.met_us) - static_cast<std::int64_t>(last_pos_time_us_);
    if (invalid_) {
      status_ = msgs::NavStatus::kInvalid;
    } else if (outage_us > degraded_after_us_) {
      status_ = msgs::NavStatus::kDegraded;
    } else {
      status_ = msgs::NavStatus::kNominal;
    }
  }
  prev_gnss_count_ = frame.gnss_fix_count;
  prev_alt_count_ = frame.altimeter_count;
  prev_met_us_ = frame.met_us;
  have_prev_ = true;
  make_record(frame);
  return record_;
}

// -- section 12: what the measurement management reads and widens --

void NavFilter::note_gate(GatedUpdate::Kind kind, std::optional<double> d2) noexcept {
  // At most one epoch is fused per step (section 4.2), so the array never fills; a full array
  // would drop the newest entry rather than write out of bounds.
  if (d2.has_value() && gated_size_ < gated_.size()) {
    element(gated_, gated_size_) = GatedUpdate{.kind = kind, .d2 = *d2};
    ++gated_size_;
  }
}

bool NavFilter::state_at(std::uint64_t tau, const V3& f, const V3& w, State& x,
                         Covariance& p) const noexcept {
  if (!initialized_ || tau < fused_met_us_) {
    return false;
  }
  x = x_;
  p = p_;
  std::uint64_t t = fused_met_us_;
  for (std::size_t i = 0; i < size_; ++i) {
    const Epoch& e = buffered(i);
    if (e.met_us > tau) {
      break;
    }
    (void)propagate(params_, x, p, e.imu_f, e.imu_w, interval_s(e.met_us, t));
    t = e.met_us;
  }
  if (t < tau) {
    (void)propagate(params_, x, p, f, w, interval_s(tau, t));
  }
  return true;
}

void NavFilter::widen(std::size_t index, double variance) noexcept {
  if (initialized_ && index < kErrorStates) {
    p_(index, index) += variance;
  }
}

// -- section 4.5: output --

void NavFilter::make_record(const Frame& frame) noexcept {
  record_.tick = frame.tick;
  record_.met_us = frame.met_us;
  record_.status = status_;
  record_.counts = counts_;
  output_accel_ = {0.0, 0.0, 0.0};
  if (!initialized_) {
    record_.fused_met_us = 0;
    record_.state = State{};
    record_.covariance = Covariance{};
    return;
  }
  record_.fused_met_us = fused_met_us_;
  record_.state = x_;
  record_.covariance = p_;
  std::uint64_t t = fused_met_us_;
  for (std::size_t i = 0; i < size_; ++i) {
    const Epoch& e = buffered(i);
    output_accel_ = propagate(params_, record_.state, record_.covariance, e.imu_f, e.imu_w,
                              interval_s(e.met_us, t));
    t = e.met_us;
  }
}

}  // namespace hoverslam::nav
