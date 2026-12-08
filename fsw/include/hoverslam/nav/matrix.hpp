#pragma once

// Small fixed-size dense matrices for the navigation filter (docs/nav.md).
//
// docs/nav.md section 8.1 fixes the arithmetic: every sum over an index starts at 0.0 and
// adds its terms one at a time in ascending index order. The loops below do exactly that and
// nothing else: each output element is accumulated in its own variable, starting at 0.0, in
// ascending k (the i-k-j loop order only interleaves independent sums, it never reorders the
// terms of one). fsw is built with -ffp-contract=off and without -ffast-math, so every product
// and every sum is rounded separately. Header-only, no heap, no exceptions.

#include <array>
#include <cstddef>

#include "hoverslam/linalg.hpp"

namespace hoverslam::nav {

/// Column vector of binary64 values.
template <std::size_t N>
using Vector = std::array<double, N>;

/// R x C matrix of binary64 values, row-major, zero-initialized.
template <std::size_t R, std::size_t C>
struct Matrix {
  std::array<double, R * C> data{};

  [[nodiscard]] constexpr double& operator()(std::size_t i, std::size_t j) noexcept {
    return element(data, (i * C) + j);
  }
  [[nodiscard]] constexpr const double& operator()(std::size_t i, std::size_t j) const noexcept {
    return element(data, (i * C) + j);
  }
  friend constexpr bool operator==(const Matrix&, const Matrix&) = default;
};

/// The N x N identity (1.0 on the diagonal, 0.0 elsewhere).
template <std::size_t N>
[[nodiscard]] constexpr Matrix<N, N> identity() noexcept {
  Matrix<N, N> m;
  for (std::size_t i = 0; i < N; ++i) {
    m(i, i) = 1.0;
  }
  return m;
}

/// Transpose (moves values, no arithmetic).
template <std::size_t R, std::size_t C>
[[nodiscard]] constexpr Matrix<C, R> transpose(const Matrix<R, C>& a) noexcept {
  Matrix<C, R> t;
  for (std::size_t i = 0; i < R; ++i) {
    for (std::size_t j = 0; j < C; ++j) {
      t(j, i) = a(i, j);
    }
  }
  return t;
}

/// A B, with (AB)_ij = sum over k = 0 .. K-1 of A_ik B_kj, from 0.0 in ascending k.
template <std::size_t R, std::size_t K, std::size_t C>
[[nodiscard]] constexpr Matrix<R, C> multiply(const Matrix<R, K>& a,
                                              const Matrix<K, C>& b) noexcept {
  Matrix<R, C> out;  // every element starts at 0.0
  for (std::size_t i = 0; i < R; ++i) {
    for (std::size_t k = 0; k < K; ++k) {
      const double aik = a(i, k);
      for (std::size_t j = 0; j < C; ++j) {
        out(i, j) += aik * b(k, j);
      }
    }
  }
  return out;
}

/// A x, with (Ax)_i = sum over k of A_ik x_k, from 0.0 in ascending k.
template <std::size_t R, std::size_t C>
[[nodiscard]] constexpr Vector<R> multiply(const Matrix<R, C>& a, const Vector<C>& x) noexcept {
  Vector<R> out{};
  for (std::size_t i = 0; i < R; ++i) {
    double s = 0.0;
    for (std::size_t k = 0; k < C; ++k) {
      s += a(i, k) * element(x, k);
    }
    element(out, i) = s;
  }
  return out;
}

/// sym(M) of docs/nav.md section 8.1: a new matrix with 0.5 (M_ij + M_ji), every element
/// read from M (never updated in place).
template <std::size_t N>
[[nodiscard]] constexpr Matrix<N, N> symmetrized(const Matrix<N, N>& m) noexcept {
  Matrix<N, N> s;
  for (std::size_t i = 0; i < N; ++i) {
    for (std::size_t j = 0; j < N; ++j) {
      s(i, j) = 0.5 * (m(i, j) + m(j, i));
    }
  }
  return s;
}

}  // namespace hoverslam::nav
