#pragma once

// Fuel-optimal powered-descent guidance (PDG) by lossless convexification.
//
// The problem: from the current position r0, velocity v0 and mass m0, reach the target
// position at the target velocity with the thrust vertical at the end, using the least
// propellant, subject to
//   * thrust magnitude bounds  T_min <= ||T|| <= T_max        (non-convex lower bound),
//   * a thrust-pointing (tilt) limit  T_z >= ||T|| cos(theta_max),
//   * a glide-slope cone over the target  (r_z - t_z) >= tan(gamma) ||r_xy - t_xy||,
//   * a rate limit on the horizontal thrust acceleration ||u_xy,k+1 - u_xy,k|| <= j dt, so
//     the thrust vector swings no faster than the attitude loop can follow,
//   * an altitude ceiling  r_z <= z_max  (the highest point LAUNCH may reach),
//   * a final mass of at least m_min (dry mass plus reserve and the terminal descent).
//
// Lossless convexification (Acikmese and Ploen 2007; Blackmore, Acikmese and Scharf 2010):
// with u = T/m, the slack sigma >= ||u|| and z = ln m, the dynamics become linear
// (r'' = u + g, z' = -alpha sigma with alpha = 1/(Isp g0)) and the thrust bounds become
// rho_1 e^-z <= sigma <= rho_2 e^-z. Around z0(t) = ln(m0 - alpha rho_2 t), the lower bound is
// replaced by its second-order Taylor expansion (a second-order cone) and the upper bound by
// its first-order expansion (linear). Both expansions are conservative, so a solution always
// meets the true thrust bounds. At the optimum ||u|| = sigma, which is what makes the
// relaxation lossless.
//
// Discretization: N intervals of dt = tf / N with u and sigma held constant on each interval
// (zero-order hold), propagated exactly. The states are eliminated (condensed), so the
// decision variables are only u_k, sigma_k and five elastic slack groups:
//   e_r, e_v  terminal position and velocity miss (L1-penalized),
//   s_g       glide-slope violation,
//   s_c       ceiling violation,
//   s_m       final-mass shortfall.
// With the slacks the problem is always strictly feasible, which the onboard solver relies
// on; a solution with non-zero slack is reported as infeasible, with the reason. The upper
// thrust bound applies at the start of each interval (heaviest point) and the lower bound at
// its end (lightest point), so the bounds hold for the whole interval. The last interval's
// thrust is vertical (upright at the target).
//
// See docs/fsw/guidance.md for the derivation, the sizes and the measured limits.

#include <array>
#include <cstddef>
#include <cstdint>

#include "hoverslam/guidance/socp.hpp"
#include "hoverslam/linalg.hpp"

namespace hoverslam::guidance {

/// Number of time intervals of the onboard problem (fixed: sizes all storage).
inline constexpr std::size_t kPdgIntervals = 20;

/// Problem dimensions for N intervals.
struct PdgDims {
  std::size_t intervals;
  [[nodiscard]] constexpr std::size_t vars() const noexcept { return (4 * intervals) + 6; }
  [[nodiscard]] constexpr std::size_t linear_rows() const noexcept { return (3 * intervals) + 15; }
  [[nodiscard]] constexpr std::size_t cones() const noexcept { return (4 * intervals) - 2; }
  [[nodiscard]] constexpr std::size_t rows() const noexcept {
    return linear_rows() + (4 * (intervals - 1)) + (3 * intervals) + (3 * (intervals - 1)) +
           (3 * intervals);
  }
};
inline constexpr PdgDims kPdgDims{kPdgIntervals};

using PdgSolver = SocpSolver<kPdgDims.vars(), kPdgDims.rows(), kPdgDims.cones()>;

/// Vehicle and mission limits of the problem (SI units).
struct PdgLimits {
  double g0_mps2 = 9.80665;
  double isp_s = 250.0;
  double thrust_min_n = 8000.0;      ///< Smallest thrust while the engine runs.
  double thrust_max_n = 20000.0;     ///< Largest thrust.
  double min_final_mass_kg = 840.0;  ///< Dry mass plus the propellant reserve.
  double max_tilt_rad = 0.2;         ///< Thrust-vector angle from vertical.
  double glide_slope_rad = 0.17;     ///< Minimum elevation above the target, seen from it.
  /// Rate limit of the horizontal thrust acceleration, m/s^3: how fast the thrust vector
  /// may swing, which the attitude loop has to follow (12 deg/s of tilt is about 2 m/s^3).
  double max_lateral_jerk_mps3 = 2.0;
  /// Ceiling on the CoM height (world z): the highest point LAUNCH may take the vehicle to.
  /// A start or target above it raises the ceiling to that height.
  double max_position_z_m = 1.0e4;
};

/// Penalty weights of the elastic slacks, in units of the objective (integral of thrust
/// acceleration, m/s) per unit of slack. They must exceed the Lagrange multipliers of the
/// hard constraints for the penalty to be exact (see docs/fsw/guidance.md).
struct PdgWeights {
  double terminal_position_per_m = 50.0;
  double terminal_velocity_per_mps = 50.0;
  double glide_slope_per_m = 50.0;
  double ceiling_per_m = 50.0;
  double final_mass_per_log = 1.0e4;
};

/// Initial state and target of one problem (world ENU frame, CoM position).
struct PdgInput {
  Vec3 position_m;
  Vec3 velocity_mps;
  double mass_kg = 0.0;
  Vec3 target_position_m;
  Vec3 target_velocity_mps;
  /// Thrust acceleration at the start (only x and y are used): the first interval's
  /// horizontal thrust acceleration is rate-limited from it. Its tilt in a hover in wind.
  Vec3 thrust_accel_mps2;
  /// The glide-slope cone applies to the nodes at or after this time (s from the start).
  /// 0 for a first plan, which must start inside the cone; a re-plan gets a short recovery
  /// interval, so the small dips below the cone that tracking errors cause are not fatal.
  double glide_slope_from_s = 0.0;
};

/// Why a plan is not usable: bits of a std::uint8_t mask (0 = usable).
inline constexpr std::uint8_t kPdgOk = 0;
/// Non-finite or out-of-range input.
inline constexpr std::uint8_t kPdgInvalidInput = 1U << 0U;
/// Terminal position or velocity cannot be met.
inline constexpr std::uint8_t kPdgUnreachable = 1U << 1U;
/// The glide-slope cone cannot be respected.
inline constexpr std::uint8_t kPdgGlideSlope = 1U << 2U;
/// Not enough propellant above the reserve.
inline constexpr std::uint8_t kPdgPropellant = 1U << 3U;
/// No solve converged.
inline constexpr std::uint8_t kPdgSolverFailure = 1U << 4U;
/// The extracted trajectory failed the constraint check.
inline constexpr std::uint8_t kPdgConstraintCheck = 1U << 5U;
/// The altitude ceiling cannot be respected.
inline constexpr std::uint8_t kPdgCeiling = 1U << 6U;

/// Thrust acceleration, position and velocity of a trajectory at one time.
struct PdgSample {
  Vec3 position_m;
  Vec3 velocity_mps;
  Vec3 thrust_accel_mps2;  ///< u = T/m (world frame), excluding gravity.
  double mass_kg = 0.0;
};

/// A discretized trajectory: nodes 0..N, intervals 0..N-1.
struct PdgTrajectory {
  static constexpr std::size_t kN = kPdgIntervals;
  double tf_s = 0.0;
  double dt_s = 0.0;
  std::array<Vec3, kN + 1> position_m{};
  std::array<Vec3, kN + 1> velocity_mps{};
  std::array<double, kN + 1> mass_kg{};
  std::array<Vec3, kN> thrust_accel_mps2{};  ///< u_k on interval k.
  double propellant_kg = 0.0;                ///< m0 - m_N.
  double cost = 0.0;                         ///< Objective value of the solve.
  // Slack values of the solve (0 when the problem is feasible).
  double terminal_position_slack_m = 0.0;    ///< Sum of |e_r|.
  double terminal_velocity_slack_mps = 0.0;  ///< Sum of |e_v|.
  double glide_slope_slack_m = 0.0;
  double ceiling_slack_m = 0.0;
  double final_mass_slack = 0.0;  ///< In log-mass units.

  /// Sample at `t` seconds after the start (clamped to [0, tf]; after tf the terminal state
  /// with the gravity-cancelling thrust acceleration).
  [[nodiscard]] PdgSample sample(double t, double g0_mps2) const noexcept;
};

/// Worst constraint violations of a trajectory (all >= 0; 0 means satisfied).
struct PdgViolations {
  double thrust_low_n = 0.0;
  double thrust_high_n = 0.0;
  double tilt_rad = 0.0;
  double glide_slope_m = 0.0;
  double ceiling_m = 0.0;
  double terminal_position_m = 0.0;
  double terminal_velocity_mps = 0.0;
  double final_mass_kg = 0.0;
  double final_tilt_rad = 0.0;     ///< Thrust tilt on the last interval.
  double lateral_jerk_mps3 = 0.0;  ///< Excess horizontal thrust-acceleration rate.
};

/// Builds the SOCP for `input` and time of flight `tf_s` into `solver` (reset, G, h, c).
/// Returns false if the input is invalid (non-finite, non-positive mass or tf, or a tf so
/// long that full thrust would burn the whole mass).
bool build_pdg_problem(const PdgLimits& limits, const PdgWeights& weights, const PdgInput& input,
                       double tf_s, PdgSolver& solver) noexcept;

/// Propagates the solver's solution into a trajectory (exact discrete dynamics).
/// `x` is the solver's primal solution; `cost` its objective value.
void extract_pdg_trajectory(const PdgLimits& limits, const PdgInput& input, double tf_s,
                            std::span<const double> x, double cost, PdgTrajectory& out) noexcept;

/// Checks a trajectory against the true (non-convexified) constraints.
[[nodiscard]] PdgViolations check_pdg_trajectory(const PdgLimits& limits, const PdgInput& input,
                                                 const PdgTrajectory& traj) noexcept;

/// How far `position_m` lies below the glide-slope cone over `target_m`, m (<= 0: inside).
[[nodiscard]] double glide_slope_deficit_m(const PdgLimits& limits, const Vec3& position_m,
                                           const Vec3& target_m) noexcept;

/// The effective ceiling of a problem: the limit, raised to the start or the target.
[[nodiscard]] double pdg_ceiling_m(const PdgLimits& limits, const PdgInput& input) noexcept;

/// True if `input` is finite and physically meaningful.
[[nodiscard]] bool valid_pdg_input(const PdgLimits& limits, const PdgInput& input) noexcept;

}  // namespace hoverslam::guidance
