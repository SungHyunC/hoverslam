#pragma once

// Fixed-size second-order cone program (SOCP) solver for onboard guidance.
//
//   minimize    c^T x
//   subject to  G x + s = h,   s in K = R_+^l  x  Q^{p_1} x ... x Q^{p_q}
//
// where Q^p = { (t, y) in R x R^{p-1} : ||y|| <= t } is the second-order (Lorentz) cone.
// The first `l` rows of G are the nonnegative orthant; the second-order cones follow in order.
//
// Algorithm: an infeasible-start primal-dual interior-point method with Nesterov-Todd scaling
// and Mehrotra's predictor-corrector, the method of the CVXOPT cone solvers (Vandenberghe,
// "The CVXOPT linear and quadratic cone program solvers", 2010) without equality constraints.
// Each iteration solves the reduced KKT system with the normal equations
//
//   (W^-1 G)^T (W^-1 G) dx = rhs
//
// by a dense Cholesky factorization. The rows of G are usually sparse, so the normal matrix is
// accumulated per block (one orthant row or one cone) over that block's column pattern, which
// is computed once when the problem is loaded.
//
// Real-time properties: all storage is fixed at compile time (template sizes are maxima, the
// actual sizes are set per problem); no heap, no exceptions, no recursion. The work per
// iteration depends only on the problem dimensions and the sparsity pattern, not on the data,
// and the iteration count is bounded by `SocpSettings::max_iterations`. The solver is a
// resumable state machine: start() and each iterate() call are separate units of work, so a
// caller can spread a solve over several control cycles. It is deterministic: the same
// inputs give bit-identical results.
//
// The solver assumes the problem is strictly feasible and bounded (the guidance problem is
// built that way with elastic slack variables); it does not detect infeasibility itself. A
// problem that is not ends with kMaxIterations or kNumericalError.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <limits>
#include <span>

#include "hoverslam/linalg.hpp"

namespace hoverslam::guidance {

/// Bounds-unchecked element access into a span by runtime index (the counterpart of
/// hoverslam::element for std::array). The caller guarantees i < s.size().
template <typename T>
[[nodiscard]] constexpr T& at(std::span<T> s, std::size_t i) noexcept {
  return *std::next(s.begin(), static_cast<std::ptrdiff_t>(i));
}

enum class SocpStatus : std::uint8_t {
  kNotStarted,      ///< No problem loaded yet, or start() not called.
  kRunning,         ///< Iterating.
  kOptimal,         ///< Converged to the tolerances.
  kMaxIterations,   ///< Iteration limit reached before convergence.
  kNumericalError,  ///< Factorization failed or a non-finite value appeared.
  kInvalidProblem,  ///< Dimensions out of range or non-finite data.
};

struct SocpSettings {
  int max_iterations = 40;      ///< Hard bound on iterate() calls that do work.
  double feas_tol = 1e-8;       ///< Relative primal and dual residual tolerance.
  double abs_tol = 1e-8;        ///< Absolute duality-gap tolerance.
  double rel_tol = 1e-8;        ///< Relative duality-gap tolerance.
  double step_fraction = 0.99;  ///< Fraction of the step to the cone boundary.
  /// Static regularization added to the normal-matrix diagonal, relative to its largest
  /// diagonal entry. Keep it at or near zero: it biases the directions of weakly constrained
  /// variables, which stalls the dual residual (measured: 1e-12 stalls at 1e-6 relative).
  double regularization = 0.0;
};

/// Dense row-major storage helpers (pointer arithmetic on fixed arrays; callers keep indices
/// inside the problem dimensions).
namespace detail {
[[nodiscard]] inline double dot(const double* a, const double* b, std::size_t n) noexcept {
  double sum = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    sum += a[i] * b[i];
  }
  return sum;
}
[[nodiscard]] inline double norm(const double* a, std::size_t n) noexcept {
  return std::sqrt(dot(a, a, n));
}
}  // namespace detail

/// `MaxVars` columns, `MaxRows` constraint rows, `MaxCones` second-order cones (all maxima).
template <std::size_t MaxVars, std::size_t MaxRows, std::size_t MaxCones>
class SocpSolver {
 public:
  static constexpr std::size_t kMaxVars = MaxVars;
  static constexpr std::size_t kMaxRows = MaxRows;
  static constexpr std::size_t kMaxCones = MaxCones;
  /// Refinement passes per KKT solve (fixed, so the work per iteration is fixed).
  static constexpr int kRefinementPasses = 2;
  /// Smallest Cholesky pivot, relative to the largest diagonal entry of the normal matrix.
  static constexpr double kPivotFloor = 1e-15;
  /// A step that multiplies the primal or dual residual by more than this has lost accuracy.
  /// Kept steps grow a residual by 0.95x at the median and 15x at the 99th percentile; at
  /// 100x a kept step cannot take a residual at feas_tol past the planner's 1e-5 dual
  /// acceptance (pdg_planner.cpp pins kBlowUp * feas_tol below it).
  static constexpr double kBlowUp = 1e2;

  SocpSolver() noexcept = default;

  /// Sets the dimensions and clears G, h and c. `cone_dims` lists the second-order cone
  /// dimensions (each >= 2); rows = num_linear + sum(cone_dims). Returns false if a size
  /// exceeds the compile-time maximum (the solver then refuses to start).
  bool reset(std::size_t num_vars, std::size_t num_linear,
             std::span<const std::size_t> cone_dims) noexcept {
    status_ = SocpStatus::kNotStarted;
    iterations_ = 0;
    n_ = 0;
    m_ = 0;
    l_ = 0;
    q_ = 0;
    std::size_t rows = num_linear;
    for (const std::size_t d : cone_dims) {
      if (d < 2) {
        status_ = SocpStatus::kInvalidProblem;
        return false;
      }
      rows += d;
    }
    if (num_vars == 0 || num_vars > MaxVars || rows > MaxRows || cone_dims.size() > MaxCones ||
        rows == 0) {
      status_ = SocpStatus::kInvalidProblem;
      return false;
    }
    n_ = num_vars;
    m_ = rows;
    l_ = num_linear;
    q_ = cone_dims.size();
    std::size_t start = l_;
    for (std::size_t k = 0; k < q_; ++k) {
      element(cone_start_, k) = start;
      element(cone_dim_, k) = at(cone_dims, k);
      start += at(cone_dims, k);
    }
    std::fill_n(g_.begin(), m_ * n_, 0.0);
    std::fill_n(h_.begin(), m_, 0.0);
    std::fill_n(c_.begin(), n_, 0.0);
    return true;
  }

  /// Problem data accessors (valid after reset()).
  [[nodiscard]] double& g(std::size_t row, std::size_t col) noexcept {
    return g_.data()[(row * n_) + col];
  }
  [[nodiscard]] double g(std::size_t row, std::size_t col) const noexcept {
    return g_.data()[(row * n_) + col];
  }
  [[nodiscard]] double& h(std::size_t row) noexcept { return h_.data()[row]; }
  [[nodiscard]] double& c(std::size_t col) noexcept { return c_.data()[col]; }

  /// Scales the rows of one block (an orthant row, or a whole cone) of G and h by `factor`
  /// (> 0). The feasible set and the primal solution are unchanged; this equilibrates rows.
  void scale_rows(std::size_t first_row, std::size_t count, double factor) noexcept {
    for (std::size_t r = first_row; r < first_row + count; ++r) {
      double* row = g_.data() + (r * n_);
      for (std::size_t j = 0; j < n_; ++j) {
        row[j] *= factor;
      }
      h_.data()[r] *= factor;
    }
  }

  /// First unit of work: validates the data, builds the sparsity patterns and computes the
  /// initial point. Returns the status (kRunning on success).
  SocpStatus start(const SocpSettings& settings) noexcept {
    settings_ = settings;
    iterations_ = 0;
    if (n_ == 0 || status_ == SocpStatus::kInvalidProblem) {
      status_ = SocpStatus::kInvalidProblem;
      return status_;
    }
    if (!finite(g_.data(), m_ * n_) || !finite(h_.data(), m_) || !finite(c_.data(), n_)) {
      status_ = SocpStatus::kInvalidProblem;
      return status_;
    }
    build_patterns();
    h_norm_ = std::max(1.0, detail::norm(h_.data(), m_));
    c_norm_ = std::max(1.0, detail::norm(c_.data(), n_));

    // Initial point (CVXOPT): with W = I, x minimizes ||G x - h||, z is the least-norm
    // solution of G^T z + c = 0; then s and z are shifted into the cone interior.
    std::copy_n(g_.begin(), m_ * n_, gs_.begin());
    if (!factor_normal_matrix()) {
      status_ = SocpStatus::kNumericalError;
      return status_;
    }
    // x = H^-1 G^T h
    mul_gs_transpose(h_.data(), x_.data());
    cholesky_solve(x_.data());
    // s = h - G x
    mul_g(x_.data(), s_.data());
    for (std::size_t i = 0; i < m_; ++i) {
      element(s_, i) = element(h_, i) - element(s_, i);
    }
    // z = G H^-1 (-c)
    for (std::size_t j = 0; j < n_; ++j) {
      element(work_x_, j) = -element(c_, j);
    }
    cholesky_solve(work_x_.data());
    mul_g(work_x_.data(), z_.data());
    shift_into_cone(s_.data());
    shift_into_cone(z_.data());
    if (!finite(x_.data(), n_) || !finite(s_.data(), m_) || !finite(z_.data(), m_)) {
      status_ = SocpStatus::kNumericalError;
      return status_;
    }
    status_ = SocpStatus::kRunning;
    update_residuals();
    return status_;
  }

  /// One interior-point iteration (one unit of work). Returns the new status; kRunning means
  /// call again.
  SocpStatus iterate() noexcept {
    if (status_ != SocpStatus::kRunning) {
      return status_;
    }
    if (converged()) {
      status_ = SocpStatus::kOptimal;
      return status_;
    }
    if (iterations_ >= settings_.max_iterations) {
      status_ = SocpStatus::kMaxIterations;
      return status_;
    }
    ++iterations_;

    compute_scaling();
    if (!finite(lambda_.data(), m_)) {
      status_ = SocpStatus::kNumericalError;
      return status_;
    }
    scale_g();
    if (!factor_normal_matrix()) {
      status_ = SocpStatus::kNumericalError;
      return status_;
    }

    const double mu = gap_ / static_cast<double>(degree());

    // Predictor (affine scaling): r1 = -rx, r2 = -rz, r3 = -lambda o lambda.
    cone_product(lambda_.data(), lambda_.data(), r3_.data());
    for (std::size_t i = 0; i < m_; ++i) {
      element(r3_, i) = -element(r3_, i);
      element(r2_, i) = -element(rz_, i);
    }
    for (std::size_t j = 0; j < n_; ++j) {
      element(r1_, j) = -element(rx_, j);
    }
    solve_kkt(dx_a_.data(), ds_a_.data(), dz_a_.data(), dsl_a_.data(), dzl_a_.data());
    const double step_a = std::min(
        1.0, std::min(max_step(s_.data(), ds_a_.data()), max_step(z_.data(), dz_a_.data())));
    const double sigma = std::clamp(std::pow(1.0 - step_a, 3.0), 0.0, 1.0);

    // Corrector: residuals scaled by (1 - sigma), second-order term and centring.
    cone_product(lambda_.data(), lambda_.data(), r3_.data());
    cone_product(dsl_a_.data(), dzl_a_.data(), work_m_.data());
    for (std::size_t i = 0; i < m_; ++i) {
      element(r3_, i) = -element(r3_, i) - element(work_m_, i);
      element(r2_, i) = -(1.0 - sigma) * element(rz_, i);
    }
    for (std::size_t i = 0; i < l_; ++i) {
      element(r3_, i) += sigma * mu;
    }
    for (std::size_t k = 0; k < q_; ++k) {
      element(r3_, element(cone_start_, k)) += sigma * mu;
    }
    for (std::size_t j = 0; j < n_; ++j) {
      element(r1_, j) = -(1.0 - sigma) * element(rx_, j);
    }
    solve_kkt(dx_.data(), ds_.data(), dz_.data(), dsl_.data(), dzl_.data());
    const double step =
        std::min(1.0, settings_.step_fraction * std::min(max_step(s_.data(), ds_.data()),
                                                         max_step(z_.data(), dz_.data())));
    // A non-finite direction (lost accuracy very close to the optimum) leaves the last
    // iterate untouched, so the caller can still use it if it is accurate enough.
    if (!std::isfinite(step) || !finite(dx_.data(), n_) || !finite(ds_.data(), m_) ||
        !finite(dz_.data(), m_)) {
      status_ = SocpStatus::kNumericalError;
      return status_;
    }

    // The iterate before the step, to fall back on if the step loses accuracy.
    std::copy_n(x_.begin(), n_, prev_x_.begin());
    std::copy_n(s_.begin(), m_, prev_s_.begin());
    std::copy_n(z_.begin(), m_, prev_z_.begin());
    const double pres_before = pres_;
    const double dres_before = dres_;
    // step_scale_ is 1 except in a test (set_step_scale_for_test); a product with 1 is exact.
    const double taken = step * step_scale_;
    for (std::size_t j = 0; j < n_; ++j) {
      element(x_, j) += taken * element(dx_, j);
    }
    for (std::size_t i = 0; i < m_; ++i) {
      element(s_, i) += taken * element(ds_, i);
      element(z_, i) += taken * element(dz_, i);
    }
    bool lost = !finite(x_.data(), n_) || !finite(s_.data(), m_) || !finite(z_.data(), m_);
    if (!lost) {
      update_residuals();
      // In exact arithmetic a step never increases the residuals (they shrink by
      // 1 - step (1 - sigma)); a step that multiplies one by more than kBlowUp has lost
      // accuracy (an ill-conditioned system next to the optimum).
      lost = !(pres_ <= kBlowUp * std::max(pres_before, settings_.feas_tol)) ||
             !(dres_ <= kBlowUp * std::max(dres_before, settings_.feas_tol)) ||
             !std::isfinite(gap_);
    }
    if (lost) {
      // Keep the last iterate, so the caller can still use it if it is accurate enough.
      std::copy_n(prev_x_.begin(), n_, x_.begin());
      std::copy_n(prev_s_.begin(), m_, s_.begin());
      std::copy_n(prev_z_.begin(), m_, z_.begin());
      update_residuals();
      status_ = SocpStatus::kNumericalError;
      return status_;
    }
    if (converged()) {
      status_ = SocpStatus::kOptimal;
    } else if (iterations_ >= settings_.max_iterations) {
      status_ = SocpStatus::kMaxIterations;
    }
    return status_;
  }

  /// Runs start() and iterate() to completion (for tests and offline use).
  SocpStatus solve(const SocpSettings& settings) noexcept {
    if (start(settings) != SocpStatus::kRunning) {
      return status_;
    }
    while (iterate() == SocpStatus::kRunning) {
    }
    return status_;
  }

  /// Test hook: every step the solver takes is multiplied by `scale` (1, the default, in
  /// flight). A test sets it to force a step that loses accuracy and checks that the step is
  /// undone (`GuidanceSocp.AStepThatBlowsUpAResidualIsUndone`).
  void set_step_scale_for_test(double scale) noexcept { step_scale_ = scale; }

  [[nodiscard]] SocpStatus status() const noexcept { return status_; }
  [[nodiscard]] int iterations() const noexcept { return iterations_; }
  [[nodiscard]] std::size_t num_vars() const noexcept { return n_; }
  [[nodiscard]] std::size_t num_rows() const noexcept { return m_; }
  [[nodiscard]] std::span<const double> x() const noexcept { return {x_.data(), n_}; }
  [[nodiscard]] std::span<const double> s() const noexcept { return {s_.data(), m_}; }
  [[nodiscard]] std::span<const double> z() const noexcept { return {z_.data(), m_}; }
  [[nodiscard]] double primal_cost() const noexcept {
    return detail::dot(c_.data(), x_.data(), n_);
  }
  [[nodiscard]] double dual_cost() const noexcept { return -detail::dot(h_.data(), z_.data(), m_); }
  [[nodiscard]] double gap() const noexcept { return gap_; }
  /// Dual residual G^T z + c and primal residual s + G x - h of the current iterate.
  [[nodiscard]] std::span<const double> dual_residual_vector() const noexcept {
    return {rx_.data(), n_};
  }
  [[nodiscard]] std::span<const double> primal_residual_vector() const noexcept {
    return {rz_.data(), m_};
  }
  [[nodiscard]] double primal_residual() const noexcept { return pres_; }
  [[nodiscard]] double dual_residual() const noexcept { return dres_; }

 private:
  [[nodiscard]] static bool finite(const double* a, std::size_t n) noexcept {
    for (std::size_t i = 0; i < n; ++i) {
      if (!std::isfinite(a[i])) {
        return false;
      }
    }
    return true;
  }

  [[nodiscard]] std::size_t degree() const noexcept { return l_ + q_; }

  [[nodiscard]] bool converged() const noexcept {
    const double pcost = primal_cost();
    const double dcost = dual_cost();
    const double rel_gap = gap_ / std::max(1e-12, std::min(std::abs(pcost), std::abs(dcost)));
    return pres_ <= settings_.feas_tol && dres_ <= settings_.feas_tol &&
           (gap_ <= settings_.abs_tol || rel_gap <= settings_.rel_tol);
  }

  void update_residuals() noexcept {
    // rx = G^T z + c, rz = s + G x - h, gap = s^T z.
    for (std::size_t j = 0; j < n_; ++j) {
      element(rx_, j) = element(c_, j);
    }
    for (std::size_t i = 0; i < m_; ++i) {
      const double zi = element(z_, i);
      if (zi == 0.0) {
        continue;
      }
      const double* row = g_.data() + (i * n_);
      for (std::size_t j = 0; j < n_; ++j) {
        element(rx_, j) += row[j] * zi;
      }
    }
    mul_g(x_.data(), rz_.data());
    for (std::size_t i = 0; i < m_; ++i) {
      element(rz_, i) += element(s_, i) - element(h_, i);
    }
    gap_ = detail::dot(s_.data(), z_.data(), m_);
    pres_ = detail::norm(rz_.data(), m_) / h_norm_;
    dres_ = detail::norm(rx_.data(), n_) / c_norm_;
  }

  /// Column patterns: one per orthant row, one per cone (the union over its rows).
  void build_patterns() noexcept {
    const std::size_t blocks = l_ + q_;
    for (std::size_t b = 0; b < blocks; ++b) {
      const std::size_t first = b < l_ ? b : element(cone_start_, b - l_);
      const std::size_t count = b < l_ ? 1 : element(cone_dim_, b - l_);
      std::size_t nnz = 0;
      std::uint16_t* cols = pattern_.data() + (b * MaxVars);
      for (std::size_t j = 0; j < n_; ++j) {
        bool used = false;
        for (std::size_t r = first; r < first + count && !used; ++r) {
          used = g(r, j) != 0.0;
        }
        if (used) {
          cols[nnz++] = static_cast<std::uint16_t>(j);
        }
      }
      element(pattern_nnz_, b) = nnz;
    }
  }

  /// y = G x (unscaled G).
  void mul_g(const double* x, double* y) const noexcept {
    for (std::size_t i = 0; i < m_; ++i) {
      y[i] = detail::dot(g_.data() + (i * n_), x, n_);
    }
  }

  /// y = G^T v (unscaled G), over the block patterns.
  void mul_g_transpose(const double* v, double* y) const noexcept {
    std::fill_n(y, n_, 0.0);
    for_each_block(
        [&](std::size_t first, std::size_t count, const std::uint16_t* cols, std::size_t nnz) {
          for (std::size_t r = first; r < first + count; ++r) {
            const double vr = v[r];
            const double* row = g_.data() + (r * n_);
            for (std::size_t p = 0; p < nnz; ++p) {
              y[cols[p]] += row[cols[p]] * vr;
            }
          }
        });
  }

  /// y = Gs^T v (scaled G), over the block patterns.
  void mul_gs_transpose(const double* v, double* y) const noexcept {
    std::fill_n(y, n_, 0.0);
    for_each_block(
        [&](std::size_t first, std::size_t count, const std::uint16_t* cols, std::size_t nnz) {
          for (std::size_t r = first; r < first + count; ++r) {
            const double vr = v[r];
            const double* row = gs_.data() + (r * n_);
            for (std::size_t p = 0; p < nnz; ++p) {
              y[cols[p]] += row[cols[p]] * vr;
            }
          }
        });
  }

  /// y = Gs x (scaled G), over the block patterns.
  void mul_gs(const double* x, double* y) const noexcept {
    for_each_block(
        [&](std::size_t first, std::size_t count, const std::uint16_t* cols, std::size_t nnz) {
          for (std::size_t r = first; r < first + count; ++r) {
            const double* row = gs_.data() + (r * n_);
            double sum = 0.0;
            for (std::size_t p = 0; p < nnz; ++p) {
              sum += row[cols[p]] * x[cols[p]];
            }
            y[r] = sum;
          }
        });
  }

  template <typename F>
  void for_each_block(const F& f) const noexcept {
    for (std::size_t b = 0; b < l_ + q_; ++b) {
      const std::size_t first = b < l_ ? b : element(cone_start_, b - l_);
      const std::size_t count = b < l_ ? 1 : element(cone_dim_, b - l_);
      f(first, count, pattern_.data() + (b * MaxVars), element(pattern_nnz_, b));
    }
  }

  /// H = Gs^T Gs (lower triangle) plus regularization, then in-place Cholesky. False if not
  /// positive definite.
  bool factor_normal_matrix() noexcept {
    double* hm = hmat_.data();
    for (std::size_t i = 0; i < n_; ++i) {
      std::fill_n(hm + (i * n_), i + 1, 0.0);
    }
    for_each_block(
        [&](std::size_t first, std::size_t count, const std::uint16_t* cols, std::size_t nnz) {
          for (std::size_t r = first; r < first + count; ++r) {
            const double* row = gs_.data() + (r * n_);
            for (std::size_t p = 0; p < nnz; ++p) {
              const std::size_t i = cols[p];
              const double gi = row[i];
              if (gi == 0.0) {
                continue;
              }
              double* hrow = hm + (i * n_);
              // Patterns are sorted, so cols[0..p] <= i: the lower triangle.
              for (std::size_t t = 0; t <= p; ++t) {
                hrow[cols[t]] += gi * row[cols[t]];
              }
            }
          }
        });
    double scale = 0.0;
    for (std::size_t i = 0; i < n_; ++i) {
      scale = std::max(scale, hm[(i * n_) + i]);
    }
    if (!(scale > 0.0) || !std::isfinite(scale)) {
      return false;
    }
    const double reg = settings_.regularization * scale;
    const double pivot_floor = std::max(kPivotFloor * scale, reg);
    for (std::size_t i = 0; i < n_; ++i) {
      hm[(i * n_) + i] += reg;
    }
    // Cholesky, lower triangle: H = L L^T.
    for (std::size_t j = 0; j < n_; ++j) {
      double* rj = hm + (j * n_);
      double d = rj[j] - detail::dot(rj, rj, j);
      if (!std::isfinite(d)) {
        return false;
      }
      // Dynamic regularization: a pivot lost to cancellation is replaced by a small positive
      // one; iterative refinement in solve_kkt() recovers the accuracy.
      d = std::max(d, pivot_floor);
      d = std::sqrt(d);
      rj[j] = d;
      const double inv = 1.0 / d;
      for (std::size_t i = j + 1; i < n_; ++i) {
        double* ri = hm + (i * n_);
        ri[j] = (ri[j] - detail::dot(ri, rj, j)) * inv;
      }
    }
    return true;
  }

  /// Solves H y = b in place with the factor from factor_normal_matrix().
  void cholesky_solve(double* b) const noexcept {
    const double* hm = hmat_.data();
    for (std::size_t i = 0; i < n_; ++i) {
      const double* ri = hm + (i * n_);
      b[i] = (b[i] - detail::dot(ri, b, i)) / ri[i];
    }
    for (std::size_t ii = n_; ii-- > 0;) {
      double sum = b[ii];
      for (std::size_t k = ii + 1; k < n_; ++k) {
        sum -= hm[(k * n_) + ii] * b[k];
      }
      b[ii] = sum / hm[(ii * n_) + ii];
    }
  }

  /// s or z: shift into the interior along the cone identity e if not strictly inside.
  void shift_into_cone(double* u) const noexcept {
    double worst = -std::numeric_limits<double>::infinity();  // max of -lambda_min
    for (std::size_t i = 0; i < l_; ++i) {
      worst = std::max(worst, -u[i]);
    }
    for (std::size_t k = 0; k < q_; ++k) {
      const double* v = u + element(cone_start_, k);
      worst = std::max(worst, detail::norm(v + 1, element(cone_dim_, k) - 1) - v[0]);
    }
    const double nrm = std::max(1.0, detail::norm(u, m_));
    if (worst >= -1e-8 * nrm) {
      const double shift = 1.0 + std::max(worst, 0.0);
      for (std::size_t i = 0; i < l_; ++i) {
        u[i] += shift;
      }
      for (std::size_t k = 0; k < q_; ++k) {
        u[element(cone_start_, k)] += shift;
      }
    }
  }

  /// Nesterov-Todd scaling W (W z = W^-1 s = lambda) from the current s and z.
  void compute_scaling() noexcept {
    for (std::size_t i = 0; i < l_; ++i) {
      element(wdiag_, i) = std::sqrt(element(s_, i) / element(z_, i));
      element(lambda_, i) = std::sqrt(element(s_, i) * element(z_, i));
    }
    for (std::size_t k = 0; k < q_; ++k) {
      const std::size_t o = element(cone_start_, k);
      const std::size_t p = element(cone_dim_, k);
      const double* s = s_.data() + o;
      const double* z = z_.data() + o;
      const double s1 = detail::norm(s + 1, p - 1);
      const double z1 = detail::norm(z + 1, p - 1);
      const double sn = std::sqrt(std::max((s[0] - s1) * (s[0] + s1), 1e-300));
      const double zn = std::sqrt(std::max((z[0] - z1) * (z[0] + z1), 1e-300));
      // Normalized points and the scaling point w = (s/sn + J z/zn) / (2 gamma).
      double sz = 0.0;
      for (std::size_t i = 0; i < p; ++i) {
        sz += (s[i] / sn) * (z[i] / zn);
      }
      const double gamma = std::sqrt(std::max((1.0 + sz) / 2.0, 1e-300));
      double* v = v_.data() + o;
      for (std::size_t i = 0; i < p; ++i) {
        const double zj = i == 0 ? z[i] / zn : -z[i] / zn;
        v[i] = ((s[i] / sn) + zj) / (2.0 * gamma);  // w-bar, overwritten with v below
      }
      // v = (w + e) / sqrt(2 (w0 + 1)), so that W = beta (2 v v^T - J) and v^T J v = 1.
      const double a = 1.0 / std::sqrt(2.0 * (v[0] + 1.0));
      v[0] += 1.0;
      for (std::size_t i = 0; i < p; ++i) {
        v[i] *= a;
      }
      element(beta_, k) = std::sqrt(sn / zn);
      apply_w(k, z, lambda_.data() + o);
    }
  }

  /// y = W_k x for cone k (x and y may alias only if equal).
  void apply_w(std::size_t k, const double* x, double* y) const noexcept {
    const std::size_t o = element(cone_start_, k);
    const std::size_t p = element(cone_dim_, k);
    const double* v = v_.data() + o;
    const double vx = detail::dot(v, x, p);
    const double b = element(beta_, k);
    const double x0 = x[0];
    for (std::size_t i = 1; i < p; ++i) {
      y[i] = b * ((2.0 * v[i] * vx) + x[i]);
    }
    y[0] = b * ((2.0 * v[0] * vx) - x0);
  }

  /// y = W_k^-1 x = (1/beta) (2 J v (J v)^T x - J x).
  void apply_w_inv(std::size_t k, const double* x, double* y) const noexcept {
    const std::size_t o = element(cone_start_, k);
    const std::size_t p = element(cone_dim_, k);
    const double* v = v_.data() + o;
    double jvx = v[0] * x[0];
    for (std::size_t i = 1; i < p; ++i) {
      jvx -= v[i] * x[i];
    }
    const double ib = 1.0 / element(beta_, k);
    const double x0 = x[0];
    for (std::size_t i = 1; i < p; ++i) {
      y[i] = ib * ((-2.0 * v[i] * jvx) + x[i]);
    }
    y[0] = ib * ((2.0 * v[0] * jvx) - x0);
  }

  /// Full-vector W^-1 and W.
  void apply_w_inv_all(const double* x, double* y) const noexcept {
    for (std::size_t i = 0; i < l_; ++i) {
      y[i] = x[i] / element(wdiag_, i);
    }
    for (std::size_t k = 0; k < q_; ++k) {
      apply_w_inv(k, x + element(cone_start_, k), y + element(cone_start_, k));
    }
  }
  void apply_w_all(const double* x, double* y) const noexcept {
    for (std::size_t i = 0; i < l_; ++i) {
      y[i] = x[i] * element(wdiag_, i);
    }
    for (std::size_t k = 0; k < q_; ++k) {
      apply_w(k, x + element(cone_start_, k), y + element(cone_start_, k));
    }
  }

  /// Gs = W^-1 G over the block patterns (entries outside the patterns stay zero).
  void scale_g() noexcept {
    for (std::size_t i = 0; i < l_; ++i) {
      const double inv = 1.0 / element(wdiag_, i);
      const std::uint16_t* cols = pattern_.data() + (i * MaxVars);
      const double* src = g_.data() + (i * n_);
      double* dst = gs_.data() + (i * n_);
      for (std::size_t p = 0; p < element(pattern_nnz_, i); ++p) {
        dst[cols[p]] = src[cols[p]] * inv;
      }
    }
    std::array<double, MaxRows> col_in{};
    std::array<double, MaxRows> col_out{};
    for (std::size_t k = 0; k < q_; ++k) {
      const std::size_t b = l_ + k;
      const std::size_t o = element(cone_start_, k);
      const std::size_t p = element(cone_dim_, k);
      const std::uint16_t* cols = pattern_.data() + (b * MaxVars);
      for (std::size_t t = 0; t < element(pattern_nnz_, b); ++t) {
        const std::size_t j = cols[t];
        for (std::size_t r = 0; r < p; ++r) {
          col_in.data()[r] = g_.data()[((o + r) * n_) + j];
        }
        apply_w_inv(k, col_in.data(), col_out.data());
        for (std::size_t r = 0; r < p; ++r) {
          gs_.data()[((o + r) * n_) + j] = col_out.data()[r];
        }
      }
    }
  }

  /// u o v (Jordan product).
  void cone_product(const double* u, const double* v, double* y) const noexcept {
    for (std::size_t i = 0; i < l_; ++i) {
      y[i] = u[i] * v[i];
    }
    for (std::size_t k = 0; k < q_; ++k) {
      const std::size_t o = element(cone_start_, k);
      const std::size_t p = element(cone_dim_, k);
      const double* a = u + o;
      const double* b = v + o;
      double* out = y + o;
      const double a0 = a[0];
      const double b0 = b[0];
      const double ab = detail::dot(a, b, p);
      for (std::size_t i = 1; i < p; ++i) {
        out[i] = (a0 * b[i]) + (b0 * a[i]);
      }
      out[0] = ab;
    }
  }

  /// Solves lambda o y = r for y.
  void cone_divide(const double* lam, const double* r, double* y) const noexcept {
    for (std::size_t i = 0; i < l_; ++i) {
      y[i] = r[i] / lam[i];
    }
    for (std::size_t k = 0; k < q_; ++k) {
      const std::size_t o = element(cone_start_, k);
      const std::size_t p = element(cone_dim_, k);
      const double* a = lam + o;
      const double* b = r + o;
      double* out = y + o;
      const double l1 = detail::norm(a + 1, p - 1);
      const double det = (a[0] - l1) * (a[0] + l1);
      double l1r1 = 0.0;
      for (std::size_t i = 1; i < p; ++i) {
        l1r1 += a[i] * b[i];
      }
      const double y0 = ((a[0] * b[0]) - l1r1) / det;
      for (std::size_t i = 1; i < p; ++i) {
        out[i] = (b[i] - (y0 * a[i])) / a[0];
      }
      out[0] = y0;
    }
  }

  /// Solves the linearized KKT system for the right-hand sides r1_, r2_, r3_:
  ///   G^T dz = r1,  G dx + ds = r2,  lambda o (W dz + W^-1 ds) = r3.
  /// Also returns the scaled directions dsl = W^-1 ds and dzl = W dz.
  void solve_kkt(double* dx, double* ds, double* dz, double* dsl, double* dzl) noexcept {
    // d = lambda \ r3;  rhs = r1 - Gs^T (d - W^-1 r2)
    cone_divide(lambda_.data(), r3_.data(), d_.data());
    apply_w_inv_all(r2_.data(), work_m_.data());  // W^-1 r2
    for (std::size_t i = 0; i < m_; ++i) {
      element(work_m_, i) = element(d_, i) - element(work_m_, i);
    }
    mul_gs_transpose(work_m_.data(), work_x_.data());
    for (std::size_t j = 0; j < n_; ++j) {
      dx[j] = element(r1_, j) - element(work_x_, j);
    }
    cholesky_solve(dx);
    // W dz = Gs dx + d - W^-1 r2 = Gs dx + work_m
    mul_gs(dx, dzl);
    for (std::size_t i = 0; i < m_; ++i) {
      dzl[i] += element(work_m_, i);
    }
    apply_w_inv_all(dzl, dz);
    // Iterative refinement of the only equation the elimination does not satisfy by
    // construction, G^T dz = r1: the normal matrix becomes ill-conditioned near the optimum.
    for (int pass = 0; pass < kRefinementPasses; ++pass) {
      mul_g_transpose(dz, work_x_.data());
      for (std::size_t j = 0; j < n_; ++j) {
        element(work_x_, j) = element(r1_, j) - element(work_x_, j);
      }
      cholesky_solve(work_x_.data());
      mul_gs(work_x_.data(), work_m2_.data());
      for (std::size_t j = 0; j < n_; ++j) {
        dx[j] += element(work_x_, j);
      }
      for (std::size_t i = 0; i < m_; ++i) {
        dzl[i] += element(work_m2_, i);
      }
      apply_w_inv_all(dzl, dz);
    }
    for (std::size_t i = 0; i < m_; ++i) {
      dsl[i] = element(d_, i) - dzl[i];
    }
    apply_w_all(dsl, ds);
  }

  /// Largest t >= 0 (capped at 1e30) with u + t du in the cone.
  [[nodiscard]] double max_step(const double* u, const double* du) const noexcept {
    double t_max = 1e30;
    for (std::size_t i = 0; i < l_; ++i) {
      if (du[i] < 0.0) {
        t_max = std::min(t_max, -u[i] / du[i]);
      }
    }
    for (std::size_t k = 0; k < q_; ++k) {
      const std::size_t o = element(cone_start_, k);
      const std::size_t p = element(cone_dim_, k);
      const double* x = u + o;
      const double* d = du + o;
      // q(t) = a t^2 + 2 b t + c, the J-norm of x + t d; x is interior so c > 0.
      double x1x1 = 0.0;
      double d1d1 = 0.0;
      double x1d1 = 0.0;
      for (std::size_t i = 1; i < p; ++i) {
        x1x1 += x[i] * x[i];
        d1d1 += d[i] * d[i];
        x1d1 += x[i] * d[i];
      }
      const double a = (d[0] * d[0]) - d1d1;
      const double b = (x[0] * d[0]) - x1d1;
      const double c = std::max((x[0] * x[0]) - x1x1, 0.0);
      double t = 1e30;
      if (std::abs(a) < 1e-300) {
        if (b < 0.0) {
          t = -c / (2.0 * b);
        }
      } else {
        const double disc = (b * b) - (a * c);
        if (disc >= 0.0) {
          const double sq = std::sqrt(disc);
          const double qq = -(b + std::copysign(sq, b));
          // Roots qq / a and c / qq; take the smallest positive one.
          const double r1 = qq / a;
          const double r2 = qq != 0.0 ? c / qq : 1e30;
          if (r1 > 0.0) {
            t = std::min(t, r1);
          }
          if (r2 > 0.0) {
            t = std::min(t, r2);
          }
        }
      }
      // The scalar part must stay positive as well (guards the second sheet of the cone).
      if (d[0] < 0.0) {
        t = std::min(t, -x[0] / d[0]);
      }
      t_max = std::min(t_max, t);
    }
    return std::max(t_max, 0.0);
  }

  SocpSettings settings_{};
  SocpStatus status_ = SocpStatus::kNotStarted;
  int iterations_ = 0;
  std::size_t n_ = 0;
  std::size_t m_ = 0;
  std::size_t l_ = 0;
  std::size_t q_ = 0;
  std::array<std::size_t, MaxCones> cone_start_{};
  std::array<std::size_t, MaxCones> cone_dim_{};

  std::array<double, MaxRows * MaxVars> g_{};
  std::array<double, MaxRows * MaxVars> gs_{};
  std::array<double, MaxVars * MaxVars> hmat_{};
  std::array<std::uint16_t, MaxRows * MaxVars> pattern_{};
  std::array<std::size_t, MaxRows> pattern_nnz_{};
  std::array<double, MaxRows> h_{};
  std::array<double, MaxVars> c_{};

  std::array<double, MaxVars> x_{};
  std::array<double, MaxRows> s_{};
  std::array<double, MaxRows> z_{};
  std::array<double, MaxVars> prev_x_{};  ///< The iterate before the last step.
  std::array<double, MaxRows> prev_s_{};
  std::array<double, MaxRows> prev_z_{};
  std::array<double, MaxVars> rx_{};
  std::array<double, MaxRows> rz_{};
  std::array<double, MaxRows> wdiag_{};
  std::array<double, MaxRows> v_{};
  std::array<double, MaxCones> beta_{};
  std::array<double, MaxRows> lambda_{};

  std::array<double, MaxVars> r1_{};
  std::array<double, MaxRows> r2_{};
  std::array<double, MaxRows> r3_{};
  std::array<double, MaxRows> d_{};
  std::array<double, MaxRows> work_m_{};
  std::array<double, MaxVars> work_x_{};
  std::array<double, MaxRows> work_m2_{};
  std::array<double, MaxVars> dx_a_{};
  std::array<double, MaxRows> ds_a_{};
  std::array<double, MaxRows> dz_a_{};
  std::array<double, MaxRows> dsl_a_{};
  std::array<double, MaxRows> dzl_a_{};
  std::array<double, MaxVars> dx_{};
  std::array<double, MaxRows> ds_{};
  std::array<double, MaxRows> dz_{};
  std::array<double, MaxRows> dsl_{};
  std::array<double, MaxRows> dzl_{};

  double gap_ = 0.0;
  double pres_ = 0.0;
  double dres_ = 0.0;
  double h_norm_ = 1.0;
  double c_norm_ = 1.0;
  double step_scale_ = 1.0;
};

}  // namespace hoverslam::guidance
