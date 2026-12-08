#include "hoverslam/guidance/pdg.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <span>

#include "hoverslam/guidance/socp.hpp"
#include "hoverslam/linalg.hpp"

namespace hoverslam::guidance {
namespace {

constexpr std::size_t kN = kPdgIntervals;
// Variable layout: [u_0 (3), sigma_0, ..., u_{N-2} (3), sigma_{N-2}, sigma_{N-1}, e_r (3),
// e_v (3), s_g, s_c, s_m]. The last interval has only sigma: its thrust is vertical.
constexpr std::size_t kSlackBase = (4 * (kN - 1)) + 1;
constexpr std::size_t kEr = kSlackBase;
constexpr std::size_t kEv = kSlackBase + 3;
constexpr std::size_t kSg = kSlackBase + 6;
constexpr std::size_t kSc = kSlackBase + 7;
constexpr std::size_t kSm = kSlackBase + 8;
static_assert(kSm + 1 == kPdgDims.vars());

[[nodiscard]] constexpr std::size_t iu(std::size_t k, std::size_t axis) noexcept {
  return (4 * k) + axis;
}
[[nodiscard]] constexpr std::size_t isig(std::size_t k) noexcept {
  return k + 1 < kN ? (4 * k) + 3 : 4 * (kN - 1);
}

[[nodiscard]] double axis_of(const Vec3& v, std::size_t a) noexcept {
  if (a == 0) {
    return v.x;
  }
  return a == 1 ? v.y : v.z;
}

/// Writes condensed affine expressions of the states into rows of G. Each add_* call adds
/// `scale` times the linear part of the expression to G(row, .) and returns `scale` times
/// its constant part.
class RowWriter {
 public:
  RowWriter(PdgSolver& solver, const PdgInput& in, double dt, double alpha, double g0) noexcept
      : s_(&solver), in_(&in), dt_(dt), alpha_(alpha), g0_(g0), z_init_(std::log(in.mass_kg)) {}

  void add_u(std::size_t row, std::size_t j, std::size_t axis, double coef) noexcept {
    if (j + 1 < kN) {
      s_->g(row, iu(j, axis)) += coef;
    } else if (axis == 2) {
      s_->g(row, isig(j)) += coef;
    }
  }
  double add_r(std::size_t row, std::size_t k, std::size_t axis, double scale) noexcept {
    const double dt2 = dt_ * dt_;
    for (std::size_t j = 0; j < k; ++j) {
      add_u(row, j, axis, scale * dt2 * (static_cast<double>(k - j) - 0.5));
    }
    const double t = static_cast<double>(k) * dt_;
    const double g = axis == 2 ? -g0_ : 0.0;
    return scale * (axis_of(in_->position_m, axis) + (t * axis_of(in_->velocity_mps, axis)) +
                    (0.5 * g * t * t));
  }
  double add_v(std::size_t row, std::size_t k, std::size_t axis, double scale) noexcept {
    for (std::size_t j = 0; j < k; ++j) {
      add_u(row, j, axis, scale * dt_);
    }
    const double g = axis == 2 ? -g0_ : 0.0;
    return scale * (axis_of(in_->velocity_mps, axis) + (static_cast<double>(k) * dt_ * g));
  }
  double add_z(std::size_t row, std::size_t k, double scale) noexcept {
    for (std::size_t j = 0; j < k; ++j) {
      s_->g(row, isig(j)) += scale * (-alpha_ * dt_);
    }
    return scale * z_init_;
  }
  [[nodiscard]] double z_init() const noexcept { return z_init_; }

 private:
  PdgSolver* s_;
  const PdgInput* in_;
  double dt_;
  double alpha_;
  double g0_;
  double z_init_;
};

/// Equilibrates rows: each orthant row, and each cone as a whole, to unit 2-norm in G.
void equilibrate(PdgSolver& s, std::size_t linear_rows, std::span<const std::size_t> cone_dims) {
  const std::size_t n = s.num_vars();
  const auto row_norm = [&](std::size_t r) {
    double sum = 0.0;
    for (std::size_t j = 0; j < n; ++j) {
      sum += s.g(r, j) * s.g(r, j);
    }
    return std::sqrt(sum);
  };
  for (std::size_t r = 0; r < linear_rows; ++r) {
    const double nr = row_norm(r);
    if (nr > 0.0) {
      s.scale_rows(r, 1, 1.0 / nr);
    }
  }
  std::size_t row = linear_rows;
  for (const std::size_t d : cone_dims) {
    double nr = 0.0;
    for (std::size_t r = row; r < row + d; ++r) {
      nr = std::max(nr, row_norm(r));
    }
    if (nr > 0.0) {
      s.scale_rows(row, d, 1.0 / nr);
    }
    row += d;
  }
}

/// True if the glide-slope cone applies at node k (k >= 1).
[[nodiscard]] bool cone_applies(const PdgInput& in, std::size_t k, double dt) noexcept {
  return static_cast<double>(k) * dt >= in.glide_slope_from_s;
}

}  // namespace

double glide_slope_deficit_m(const PdgLimits& limits, const Vec3& position_m,
                             const Vec3& target_m) noexcept {
  const Vec3 d = position_m - target_m;
  return (std::tan(limits.glide_slope_rad) * std::hypot(d.x, d.y)) - d.z;
}

double pdg_ceiling_m(const PdgLimits& limits, const PdgInput& input) noexcept {
  return std::max({limits.max_position_z_m, input.position_m.z, input.target_position_m.z});
}

bool valid_pdg_input(const PdgLimits& limits, const PdgInput& input) noexcept {
  const bool finite = is_finite(input.position_m) && is_finite(input.velocity_mps) &&
                      is_finite(input.target_position_m) && is_finite(input.target_velocity_mps) &&
                      is_finite(input.thrust_accel_mps2) && std::isfinite(input.mass_kg);
  const bool limits_ok =
      limits.g0_mps2 > 0.0 && limits.isp_s > 0.0 && limits.thrust_min_n > 0.0 &&
      limits.max_lateral_jerk_mps3 > 0.0 && limits.thrust_max_n > limits.thrust_min_n &&
      limits.min_final_mass_kg > 0.0 && limits.max_tilt_rad > 0.0 && limits.max_tilt_rad < 1.5 &&
      limits.glide_slope_rad >= 0.0 && limits.glide_slope_rad < 1.5;
  // Keep inputs within a physically meaningful envelope (also bounds the problem data).
  const bool range_ok = finite && input.mass_kg > 0.0 && input.mass_kg < 1e6 &&
                        norm(input.position_m - input.target_position_m) < 1e5 &&
                        norm(input.velocity_mps) < 1e3 && norm(input.target_velocity_mps) < 1e3 &&
                        norm(input.thrust_accel_mps2) < 1e3 &&
                        std::isfinite(input.glide_slope_from_s) &&
                        input.glide_slope_from_s >= 0.0 && input.glide_slope_from_s < 1e3;
  return finite && limits_ok && range_ok;
}

bool build_pdg_problem(const PdgLimits& limits, const PdgWeights& weights, const PdgInput& input,
                       double tf_s, PdgSolver& solver) noexcept {
  constexpr std::size_t kCones = kPdgDims.cones();
  std::array<std::size_t, kCones> dims{};
  std::size_t c = 0;
  for (std::size_t k = 0; k + 1 < kN; ++k) {
    element(dims, c++) = 4;  // ||u_k|| <= sigma_k
  }
  for (std::size_t k = 0; k < kN; ++k) {
    element(dims, c++) = 3;  // thrust lower bound (rotated cone)
  }
  for (std::size_t k = 1; k < kN; ++k) {
    element(dims, c++) = 3;  // glide slope at node k
  }
  for (std::size_t k = 0; k < kN; ++k) {
    element(dims, c++) = 3;  // horizontal thrust-acceleration rate into interval k
  }
  if (!solver.reset(kPdgDims.vars(), kPdgDims.linear_rows(), dims)) {
    return false;
  }
  if (!valid_pdg_input(limits, input) || !(tf_s > 0.0) || !std::isfinite(tf_s)) {
    return false;
  }
  const double alpha = 1.0 / (limits.isp_s * limits.g0_mps2);
  const double rho1 = limits.thrust_min_n;
  const double rho2 = limits.thrust_max_n;
  // z0(t) = ln(m0 - alpha rho2 t) must exist for the whole flight.
  if (input.mass_kg - (alpha * rho2 * tf_s) < 1.0) {
    return false;
  }
  const double dt = tf_s / static_cast<double>(kN);
  RowWriter w(solver, input, dt, alpha, limits.g0_mps2);
  const auto z0 = [&](std::size_t k) {
    return std::log(input.mass_kg - (alpha * rho2 * static_cast<double>(k) * dt));
  };
  const double z_req = std::log(limits.min_final_mass_kg);
  const double cos_tilt = std::cos(limits.max_tilt_rad);
  const double tan_gs = std::tan(limits.glide_slope_rad);
  const double ceiling = pdg_ceiling_m(limits, input);

  // --- Orthant rows: G x <= h --------------------------------------------------------
  std::size_t row = 0;
  for (std::size_t a = 0; a < 3; ++a) {
    const double tr = axis_of(input.target_position_m, a);
    const double tv = axis_of(input.target_velocity_mps, a);
    // |r_N - t| <= e_r, |v_N - t_v| <= e_v (componentwise)
    double k0 = w.add_r(row, kN, a, 1.0);
    solver.g(row, kEr + a) = -1.0;
    solver.h(row++) = tr - k0;
    k0 = w.add_r(row, kN, a, -1.0);
    solver.g(row, kEr + a) = -1.0;
    solver.h(row++) = -tr - k0;
    k0 = w.add_v(row, kN, a, 1.0);
    solver.g(row, kEv + a) = -1.0;
    solver.h(row++) = tv - k0;
    k0 = w.add_v(row, kN, a, -1.0);
    solver.g(row, kEv + a) = -1.0;
    solver.h(row++) = -tv - k0;
  }
  solver.g(row++, kSg) = -1.0;  // s_g >= 0
  solver.g(row++, kSc) = -1.0;  // s_c >= 0
  solver.g(row++, kSm) = -1.0;  // s_m >= 0
  for (std::size_t k = 1; k <= kN; ++k) {
    // r_z,k - s_c <= ceiling
    const double k0 = w.add_r(row, k, 2, 1.0);
    solver.g(row, kSc) = -1.0;
    solver.h(row++) = ceiling - k0;
  }
  {
    // z_N + s_m >= z_req
    const double k0 = w.add_z(row, kN, -1.0);
    solver.g(row, kSm) = -1.0;
    solver.h(row++) = -z_req - k0;
  }
  for (std::size_t k = 0; k < kN; ++k) {
    // sigma_k <= mu2 (1 - (z_k - z0_k)): the heaviest point of interval k.
    const double z0k = z0(k);
    const double mu2 = rho2 * std::exp(-z0k);
    solver.g(row, isig(k)) += 1.0;
    const double k0 = w.add_z(row, k, mu2);
    solver.h(row++) = (mu2 * (1.0 + z0k)) - k0;
  }
  for (std::size_t k = 0; k + 1 < kN; ++k) {
    // cos(theta) sigma_k <= u_z,k
    solver.g(row, isig(k)) = cos_tilt;
    solver.g(row, iu(k, 2)) = -1.0;
    solver.h(row++) = 0.0;
  }

  // --- Second-order cones: (t, y) with G = -(linear part), h = constant part ----------
  for (std::size_t k = 0; k + 1 < kN; ++k) {
    solver.g(row, isig(k)) = -1.0;
    for (std::size_t a = 0; a < 3; ++a) {
      solver.g(row + 1 + a, iu(k, a)) = -1.0;
    }
    row += 4;
  }
  for (std::size_t k = 0; k < kN; ++k) {
    // sigma_k >= mu1 (1 - d + d^2 / 2) at the lightest point (node k + 1), d = z - z0:
    // with q = 2 (sigma_k - mu1 (1 - d)) / mu1, the cone ((q + 1)/2, d, (q - 1)/2).
    const double z0k = z0(k + 1);
    const double mu1 = rho1 * std::exp(-z0k);
    // t = sigma/mu1 - 1/2 + d ; y1 = d ; y2 = sigma/mu1 - 3/2 + d ; d = z_{k+1} - z0k.
    const std::array<double, 3> sig_coef{1.0 / mu1, 0.0, 1.0 / mu1};
    const std::array<double, 3> offset{-0.5, 0.0, -1.5};
    for (std::size_t i = 0; i < 3; ++i) {
      solver.g(row + i, isig(k)) -= element(sig_coef, i);
      const double k0 = w.add_z(row + i, k + 1, -1.0);  // -(linear part of z), returns -z_init
      solver.h(row + i) = element(offset, i) - z0k - k0;
    }
    row += 3;
  }
  for (std::size_t k = 1; k < kN; ++k) {
    if (!cone_applies(input, k, dt)) {
      // Recovery interval of a re-plan: the constant cone (1, 0, 0) always holds.
      solver.h(row) = 1.0;
      row += 3;
      continue;
    }
    // (r_z - t_z) + s_g >= tan(gamma) ||r_xy - t_xy||
    double k0 = w.add_r(row, k, 2, -1.0);
    solver.g(row, kSg) = -1.0;
    solver.h(row) = -k0 - input.target_position_m.z;
    for (std::size_t a = 0; a < 2; ++a) {
      k0 = w.add_r(row + 1 + a, k, a, -tan_gs);
      solver.h(row + 1 + a) = -k0 - (tan_gs * axis_of(input.target_position_m, a));
    }
    row += 3;
  }

  for (std::size_t k = 0; k < kN; ++k) {
    // ||u_xy,k - u_xy,k-1|| <= j dt, with u_xy,-1 the current value (input) and u_xy,N-1 = 0.
    solver.h(row) = limits.max_lateral_jerk_mps3 * dt;
    for (std::size_t a = 0; a < 2; ++a) {
      w.add_u(row + 1 + a, k, a, -1.0);
      if (k > 0) {
        w.add_u(row + 1 + a, k - 1, a, 1.0);
      } else {
        solver.h(row + 1 + a) = -axis_of(input.thrust_accel_mps2, a);
      }
    }
    row += 3;
  }

  // --- Objective: integral of sigma (fuel) plus the slack penalties --------------------
  for (std::size_t k = 0; k < kN; ++k) {
    solver.c(isig(k)) = dt;
  }
  for (std::size_t a = 0; a < 3; ++a) {
    solver.c(kEr + a) = weights.terminal_position_per_m;
    solver.c(kEv + a) = weights.terminal_velocity_per_mps;
  }
  solver.c(kSg) = weights.glide_slope_per_m;
  solver.c(kSc) = weights.ceiling_per_m;
  solver.c(kSm) = weights.final_mass_per_log;

  equilibrate(solver, kPdgDims.linear_rows(), dims);
  return row == kPdgDims.rows();
}

void extract_pdg_trajectory(const PdgLimits& limits, const PdgInput& input, double tf_s,
                            std::span<const double> x, double cost, PdgTrajectory& out) noexcept {
  const double alpha = 1.0 / (limits.isp_s * limits.g0_mps2);
  const double dt = tf_s / static_cast<double>(kN);
  const Vec3 g{0.0, 0.0, -limits.g0_mps2};
  out.tf_s = tf_s;
  out.dt_s = dt;
  out.cost = cost;
  element(out.position_m, 0) = input.position_m;
  element(out.velocity_mps, 0) = input.velocity_mps;
  element(out.mass_kg, 0) = input.mass_kg;
  for (std::size_t k = 0; k < kN; ++k) {
    Vec3 u{0.0, 0.0, at(x, isig(k))};
    if (k + 1 < kN) {
      u = Vec3{at(x, iu(k, 0)), at(x, iu(k, 1)), at(x, iu(k, 2))};
    }
    element(out.thrust_accel_mps2, k) = u;
    const Vec3 a = u + g;
    const Vec3& r = element(out.position_m, k);
    const Vec3& v = element(out.velocity_mps, k);
    element(out.position_m, k + 1) = r + (v * dt) + (a * (0.5 * dt * dt));
    element(out.velocity_mps, k + 1) = v + (a * dt);
    element(out.mass_kg, k + 1) = element(out.mass_kg, k) * std::exp(-alpha * norm(u) * dt);
  }
  out.propellant_kg = input.mass_kg - element(out.mass_kg, kN);
  out.terminal_position_slack_m =
      std::abs(at(x, kEr)) + std::abs(at(x, kEr + 1)) + std::abs(at(x, kEr + 2));
  out.terminal_velocity_slack_mps =
      std::abs(at(x, kEv)) + std::abs(at(x, kEv + 1)) + std::abs(at(x, kEv + 2));
  out.glide_slope_slack_m = std::max(0.0, at(x, kSg));
  out.ceiling_slack_m = std::max(0.0, at(x, kSc));
  out.final_mass_slack = std::max(0.0, at(x, kSm));
}

PdgSample PdgTrajectory::sample(double t, double g0_mps2) const noexcept {
  PdgSample s;
  if (!(dt_s > 0.0)) {
    return s;
  }
  if (!(t < tf_s)) {
    s.position_m = element(position_m, kN);
    s.velocity_mps = element(velocity_mps, kN);
    s.thrust_accel_mps2 = Vec3{0.0, 0.0, g0_mps2};
    s.mass_kg = element(mass_kg, kN);
    return s;
  }
  const double tc = std::max(t, 0.0);
  const auto k = std::min(static_cast<std::size_t>(tc / dt_s), kN - 1);
  const double tau = tc - (static_cast<double>(k) * dt_s);
  const Vec3& u = element(thrust_accel_mps2, k);
  const Vec3 a = u + Vec3{0.0, 0.0, -g0_mps2};
  s.position_m =
      element(position_m, k) + (element(velocity_mps, k) * tau) + (a * (0.5 * tau * tau));
  s.velocity_mps = element(velocity_mps, k) + (a * tau);
  s.thrust_accel_mps2 = u;
  const double f = tau / dt_s;
  s.mass_kg = (element(mass_kg, k) * (1.0 - f)) + (element(mass_kg, k + 1) * f);
  return s;
}

PdgViolations check_pdg_trajectory(const PdgLimits& limits, const PdgInput& input,
                                   const PdgTrajectory& traj) noexcept {
  PdgViolations v;
  const double tan_gs = std::tan(limits.glide_slope_rad);
  for (std::size_t k = 0; k < kN; ++k) {
    const Vec3& u = element(traj.thrust_accel_mps2, k);
    const double un = norm(u);
    const double t_start = element(traj.mass_kg, k) * un;
    const double t_end = element(traj.mass_kg, k + 1) * un;
    v.thrust_low_n = std::max(v.thrust_low_n, limits.thrust_min_n - std::min(t_start, t_end));
    v.thrust_high_n = std::max(v.thrust_high_n, std::max(t_start, t_end) - limits.thrust_max_n);
    const double tilt = un > 0.0 ? std::acos(std::clamp(u.z / un, -1.0, 1.0)) : 0.0;
    v.tilt_rad = std::max(v.tilt_rad, tilt - limits.max_tilt_rad);
    if (k + 1 == kN) {
      v.final_tilt_rad = tilt;
    }
  }
  const double ceiling = pdg_ceiling_m(limits, input);
  for (std::size_t k = 1; k <= kN; ++k) {
    const Vec3 d = element(traj.position_m, k) - input.target_position_m;
    if (cone_applies(input, k, traj.dt_s)) {
      v.glide_slope_m = std::max(v.glide_slope_m, (tan_gs * std::hypot(d.x, d.y)) - d.z);
    }
    v.ceiling_m = std::max(v.ceiling_m, element(traj.position_m, k).z - ceiling);
  }
  for (std::size_t k = 0; k < kN; ++k) {
    const Vec3 prev = k == 0 ? input.thrust_accel_mps2 : element(traj.thrust_accel_mps2, k - 1);
    const Vec3& u = element(traj.thrust_accel_mps2, k);
    const double rate = std::hypot(u.x - prev.x, u.y - prev.y) / traj.dt_s;
    v.lateral_jerk_mps3 = std::max(v.lateral_jerk_mps3, rate - limits.max_lateral_jerk_mps3);
  }
  v.terminal_position_m = norm(element(traj.position_m, kN) - input.target_position_m);
  v.terminal_velocity_mps = norm(element(traj.velocity_mps, kN) - input.target_velocity_mps);
  v.final_mass_kg = std::max(0.0, limits.min_final_mass_kg - element(traj.mass_kg, kN));
  v.thrust_low_n = std::max(v.thrust_low_n, 0.0);
  v.thrust_high_n = std::max(v.thrust_high_n, 0.0);
  v.tilt_rad = std::max(v.tilt_rad, 0.0);
  v.glide_slope_m = std::max(v.glide_slope_m, 0.0);
  v.ceiling_m = std::max(v.ceiling_m, 0.0);
  v.lateral_jerk_mps3 = std::max(v.lateral_jerk_mps3, 0.0);
  return v;
}

}  // namespace hoverslam::guidance
