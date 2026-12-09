#pragma once

// The stage-2 navigation filter (docs/nav.md): a 19-state error-state extended Kalman filter
// that fuses the IMU, GNSS position and velocity, the laser altimeter and a zero-velocity
// pseudo-measurement, estimates the GNSS position bias and the altimeter range bias, and fuses
// delayed measurements at their own epoch with a fixed lag (section 4).
//
// fsw flies this code, and hs-fsw-nav-replay runs the same code on recorded sensor logs. It follows
// docs/nav.md and its Python reference (tools/nav/hs_nav_ref.py) step by step, with the
// arithmetic of section 8: binary64 throughout, no fused multiply-add (-ffp-contract=off),
// every sum from 0.0 in ascending index order (nav/matrix.hpp), divisions as written, and a
// new matrix for every symmetrization. Fixed-size storage, no heap and no exceptions: step()
// is safe to call in the real-time loop.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>

#include "hoverslam/config.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/nav/matrix.hpp"
#include "hoverslam/state_access.hpp"

namespace hoverslam::nav {

// The state layout (section 2), in one place: the first index of each block of the error
// state. Every block has 3 elements except the last, δb_h, which has 1. The nominal state has
// the same blocks, with the 4-element quaternion where the error state has δθ.
inline constexpr std::size_t kPos = 0;         ///< δp
inline constexpr std::size_t kVel = 3;         ///< δv
inline constexpr std::size_t kAtt = 6;         ///< δθ
inline constexpr std::size_t kAccelBias = 9;   ///< δb_a
inline constexpr std::size_t kGyroBias = 12;   ///< δb_g
inline constexpr std::size_t kGnssBias = 15;   ///< δb_p, world E N U
inline constexpr std::size_t kAltBias = 18;    ///< δb_h, 1 element
inline constexpr std::size_t kErrorStates = kAltBias + 1;        ///< 19
/// p, v, q (w, x, y, z), b_a, b_g, b_p, b_h.
inline constexpr std::size_t kNominalStates = kErrorStates + 1;
/// Upper triangle of the covariance with the diagonal (section 10.2).
inline constexpr std::size_t kCovarianceEntries = kErrorStates * (kErrorStates + 1) / 2;
inline constexpr std::size_t kCounters = 11;      ///< Section 6.4.
/// Largest fusion.lag_frames (9.2): load_nav_config reads this constant, and the epoch buffer
/// holds that many frames.
inline constexpr std::size_t kMaxLagFrames = 64;
static_assert(kErrorStates == 19 && kNominalStates == 20 && kCovarianceEntries == 190,
              "docs/nav.md section 2");
static_assert(kMaxLagFrames == 64, "docs/nav.md section 9.2: fusion.lag_frames is in [1, 64]");

using Covariance = Matrix<kErrorStates, kErrorStates>;
using Counts = std::array<std::uint32_t, kCounters>;

/// The counters of docs/nav.md section 6.4, in TelemetryState and nav output order.
enum class Counter : std::uint8_t {
  kGnssPosAccepted = 0,
  kGnssPosRejected = 1,
  kGnssVelAccepted = 2,
  kGnssVelRejected = 3,
  kAltimeterAccepted = 4,
  kAltimeterRejected = 5,
  kGnssLate = 6,
  kAltimeterLate = 7,
  kZuptAccepted = 8,
  kZuptRejected = 9,
  kNavResets = 10,
};

/// Units per redundant sensor kind (docs/nav.md section 12).
inline constexpr std::size_t kManagedUnits = 3;
using UnitVectors = std::array<Vector<3>, kManagedUnits>;

/// Every value measurement management uses (docs/nav.md sections 9.1 and 12), named as in
/// mm_ref.MgmtParams. `enabled` false: the filter reads unit A only (section 12).
struct ManagementParams {
  bool enabled = false;
  // config/vehicle.toml, per unit (unit A first)
  UnitVectors imu_mount_body_m{};
  UnitVectors imu_misalignment_rad{};
  double gyro_range_radps = 0.0;
  double accel_range_mps2 = 0.0;
  double accel_noise_density_mps2_rthz = 0.0;
  double gyro_noise_density_radps_rthz = 0.0;
  double accel_bias_instability_mps2 = 0.0;
  double gyro_bias_instability_radps = 0.0;
  UnitVectors gnss_antenna_body_m{};
  double gnss_position_range_m = 0.0;
  double gnss_velocity_range_mps = 0.0;
  Vector<3> gnss_position_sigma_m{};
  Vector<3> gnss_position_bias_sigma_m{};
  double gnss_velocity_sigma_mps = 0.0;
  UnitVectors altimeter_mount_body_m{};
  double altimeter_max_range_m = 0.0;
  double altimeter_sigma_m = 0.0;
  double altimeter_bias_sigma_m = 0.0;
  // config/nav.toml
  int imu_window = 1;
  double accel_threshold_mps2 = 0.0;
  double gyro_threshold_radps = 0.0;
  int imu_isolate = 1;
  int imu_implausible_isolate = 1;
  double imu_set_change_misalignment_rad = 0.0;
  int gnss_window = 1;
  Vector<3> gnss_position_threshold_m{};
  double gnss_velocity_threshold_mps = 0.0;
  int gnss_isolate = 1;
  int gnss_implausible_isolate = 1;
  int calibration_fixes = 1;
  Vector<3> calibration_limit_m{};
  Vector<3> gnss_set_change_sigma_m{};
  double gnss_tie_break_separation = 0.0;
  int altimeter_window = 1;
  double altimeter_threshold_m = 0.0;
  int altimeter_isolate = 1;
  int altimeter_implausible_isolate = 1;
  double altimeter_set_change_sigma_m = 0.0;
  double altimeter_tie_break_separation = 0.0;
  double gnss_bias_limit_sigmas = 0.0;
  double altimeter_bias_limit_sigmas = 0.0;
  int nis_window = 1;
  double gnss_nis_limit = 0.0;
  double altimeter_nis_limit = 0.0;
};

/// Every value the filter uses (docs/nav.md section 9.1), named as in hs_nav_ref.Params, and
/// the measurement management in front of it (section 12).
struct Params {
  // config/vehicle.toml
  double g0_mps2 = 0.0;
  double com_height_above_base_m = 0.0;
  double gyro_noise_density_radps_rthz = 0.0;
  double gyro_bias_instability_radps = 0.0;
  double accel_noise_density_mps2_rthz = 0.0;
  double accel_bias_instability_mps2 = 0.0;
  Vector<3> gnss_position_sigma_m{};
  double gnss_velocity_sigma_mps = 0.0;
  Vector<3> gnss_antenna_body_m{};
  double altimeter_max_range_m = 0.0;
  double altimeter_sigma_m = 0.0;
  Vector<3> altimeter_mount_body_m{};
  // config/site.toml: the launch pad
  Vector<3> launch_pad_position_m{};
  // config/nav.toml
  int alignment_frames = 1;
  double initial_yaw_rad = 0.0;
  Vector<3> position_sigma_m{};
  double velocity_sigma_mps = 0.0;
  double tilt_sigma_rad = 0.0;
  double yaw_sigma_rad = 0.0;
  Vector<3> gnss_bias_sigma_m{};
  double altimeter_bias_sigma_m = 0.0;
  double accel_bias_random_walk_mps2_rts = 0.0;
  double gyro_bias_random_walk_radps_rts = 0.0;
  double gnss_bias_random_walk_m_rts = 0.0;
  double altimeter_bias_random_walk_m_rts = 0.0;
  int lag_frames = 1;
  double max_gnss_latency_s = 0.0;
  double gnss_outage_degraded_s = 0.0;
  double gnss_position_chi2 = 0.0;
  double gnss_velocity_chi2 = 0.0;
  double altimeter_chi2 = 0.0;
  double zupt_chi2 = 0.0;
  double altimeter_min_range_m = 0.0;
  double altimeter_max_tilt_rad = 0.0;
  int zupt_window_frames = 1;
  double zupt_max_specific_force_error_mps2 = 0.0;
  double zupt_max_rate_radps = 0.0;
  double zupt_max_base_height_m = 0.0;
  double zupt_max_speed_mps = 0.0;
  double zupt_sigma_mps = 0.0;
  int gnss_reject_limit = 1;
  int altimeter_reject_limit = 1;
  int confirm_fixes = 1;
  int max_imu_hold_frames = 1;
  double reset_attitude_sigma_rad = 0.0;
  // config/vehicle.toml and nav.toml: measurement management (section 12)
  ManagementParams management;
};

/// Params from the three configuration files (docs/nav.md section 9.1). `nav` must have
/// passed load_nav_config. Returns an error if the site has no entry for its launch pad.
/// Init only (may allocate the error message).
[[nodiscard]] std::optional<std::string> make_params(const VehicleConfig& vehicle,
                                                     const SiteConfig& site,
                                                     const NavConfig& nav, Params& out);

/// The SensorFrame fields the filter reads, with the header's tick and met_us.
struct Frame {
  std::uint64_t tick = 0;
  std::uint64_t met_us = 0;
  Vector<3> imu_specific_force_mps2{};
  Vector<3> imu_angular_rate_radps{};
  bool imu_valid = false;
  Vector<3> gnss_position_m{};
  Vector<3> gnss_velocity_mps{};
  bool gnss_valid = false;
  std::uint32_t gnss_fix_count = 0;
  std::uint64_t gnss_time_met_us = 0;
  double altimeter_range_m = 0.0;
  bool altimeter_valid = false;
  std::uint32_t altimeter_count = 0;
  std::uint64_t altimeter_time_met_us = 0;
};

[[nodiscard]] Frame make_frame(const msgs::SensorFrame& packet,
                               const msgs::PacketMeta& meta) noexcept;

/// Nominal state (section 2). All zero before initialization.
struct State {
  Vector<3> p{};   ///< CoM position [m, world].
  Vector<3> v{};   ///< CoM velocity [m/s, world].
  Vector<4> q{};   ///< Attitude body -> world, (w, x, y, z).
  Vector<3> ba{};  ///< Accelerometer bias [m/s², body].
  Vector<3> bg{};  ///< Gyro bias [rad/s, body].
  Vector<3> bp{};  ///< GNSS position bias [m, world].
  double bh = 0.0;  ///< Altimeter range bias [m].

  /// The 20 numbers in the order of NavRecord.state.
  [[nodiscard]] Vector<kNominalStates> vector() const noexcept;
};

/// The output after one frame (docs/nav.md section 10.2): the output estimate of section 4.5
/// at the frame's met_us.
struct Record {
  std::uint64_t tick = 0;
  std::uint64_t met_us = 0;
  msgs::NavStatus status = msgs::NavStatus::kUninitialized;
  std::uint64_t fused_met_us = 0;  ///< t_f after this frame; 0 before initialization.
  State state;
  Covariance covariance;  ///< Full 19 x 19 (the file keeps the upper triangle).
  Counts counts{};
};

/// One gated update of a GNSS position or an altimeter range whose S factored (accepted or
/// not): the d² the gate compared (docs/nav.md section 6.1), for the NIS monitors of section
/// 12.8.
struct GatedUpdate {
  enum class Kind : std::uint8_t { kGnssPosition, kAltimeter };
  Kind kind = Kind::kGnssPosition;
  double d2 = 0.0;
};

// --- Building blocks the measurement management shares with the filter (section 12) --------

/// R(q), body -> world (section 1).
[[nodiscard]] Matrix<3, 3> rotation(const Vector<4>& q) noexcept;
/// Exp map of a rotation vector (section 3.2).
[[nodiscard]] Vector<4> rotation_quaternion(const Vector<3>& phi) noexcept;
/// One propagation step of state and covariance (section 3) over `dt` seconds.
void propagate_one(const Params& params, State& x, Covariance& p, const Vector<3>& f_meas,
                   const Vector<3>& w_meas, double dt) noexcept;
/// h(x) of the GNSS position (section 5.1) and the Cholesky factor of S = H U, U = P Hᵀ,
/// plus R (sections 6.1, 6.2 and 8.2). False if the factorization fails.
[[nodiscard]] bool gnss_position_factor(const Params& params, const State& x,
                                        const Covariance& p, Vector<3>& h,
                                        Matrix<3, 3>& lo) noexcept;
/// The same for the altimeter range (section 5.3).
[[nodiscard]] bool altimeter_factor(const Params& params, const State& x, const Covariance& p,
                                    double& h, double& lo) noexcept;

class NavFilter {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  /// Gated updates one step can make: one epoch is fused per step (section 4.2), with at
  /// most one GNSS position and one altimeter update.
  static constexpr std::size_t kMaxGatedUpdates = 4;
  /// `params` must satisfy docs/nav.md section 9.2 (load_nav_config checks the file). A lag
  /// outside [1, kMaxLagFrames] stops the program here (std::abort): the epoch buffer could not
  /// hold it, and a shorter lag would differ from the other implementations.
  explicit NavFilter(const Params& params) noexcept;

  /// Processes one SensorFrame (section 4.2) and returns its output record.
  const Record& step(const Frame& frame) noexcept;

  /// The record of the last processed (or ignored) frame.
  [[nodiscard]] const Record& record() const noexcept { return record_; }
  [[nodiscard]] msgs::NavStatus status() const noexcept { return status_; }
  [[nodiscard]] bool initialized() const noexcept { return initialized_; }
  [[nodiscard]] const Params& params() const noexcept { return params_; }
  /// Consecutive processed frames without a usable IMU sample (the hold count, section 4.2).
  [[nodiscard]] std::uint32_t imu_hold() const noexcept { return imu_hold_; }
  /// The last usable IMU sample (held through a dropout, section 3.1).
  [[nodiscard]] const Vector<3>& last_specific_force() const noexcept { return last_f_; }
  [[nodiscard]] const Vector<3>& last_angular_rate() const noexcept { return last_w_; }
  /// Kinematic acceleration of the newest output propagation step [m/s², world]; zero
  /// before initialization.
  [[nodiscard]] const Vector<3>& output_accel() const noexcept { return output_accel_; }
  /// Distance the fused CoM position moved at the last GNSS reset [m] (INFO NAV_RESET). The reset
  /// subtracts the estimated GNSS bias b_p (section 7.4), so the distance includes it.
  [[nodiscard]] double last_reset_shift_m() const noexcept { return last_reset_shift_m_; }

  // --- For the measurement management in front of the filter (section 12) ---

  /// Whether a frame with this met_us would be ignored (section 4.2, step 1).
  [[nodiscard]] bool ignores(std::uint64_t met_us) const noexcept {
    return have_prev_ && met_us <= prev_met_us_;
  }
  /// The stationary run as the last processed frame left it (section 5.4).
  [[nodiscard]] std::uint32_t still_run() const noexcept { return still_run_; }
  /// The gated GNSS position and altimeter updates of the last processed frame, in order.
  [[nodiscard]] std::span<const GatedUpdate> gated_updates() const noexcept {
    return std::span<const GatedUpdate>(gated_).first(gated_size_);
  }
  /// The filter's state at measurement time `tau` (section 12.11, step 1): the fused epoch
  /// propagated through the buffered frames at or before `tau`, then on to `tau` with `f`, `w`
  /// if `tau` is later than the time reached. False before initialization or if `tau` is
  /// before the fused epoch.
  [[nodiscard]] bool state_at(std::uint64_t tau, const Vector<3>& f, const Vector<3>& w,
                              State& x, Covariance& p) const noexcept;
  /// Adds `variance` to the fused-epoch covariance's diagonal element `index` (section 12.7);
  /// nothing before initialization.
  void widen(std::size_t index, double variance) noexcept;

 private:
  /// One buffered epoch (section 4.1).
  struct Epoch {
    std::uint64_t met_us = 0;
    Vector<3> imu_f{};
    Vector<3> imu_w{};
    bool held = false;
    bool zupt = false;
    bool has_gnss = false;
    bool has_altimeter = false;
    std::uint64_t gnss_time_us = 0;
    Vector<3> gnss_position{};
    Vector<3> gnss_velocity{};
    double altimeter_range = 0.0;
  };
  /// Epochs held between steps 4 and 6 of section 4.2: at most L + 1.
  static constexpr std::size_t kBufferCapacity = kMaxLagFrames + 1;

  void align(const Frame& frame, bool imu_ok) noexcept;
  void initialize(const Frame& frame) noexcept;
  [[nodiscard]] bool stationary(const Vector<3>& f, const Vector<3>& w) const noexcept;
  [[nodiscard]] Epoch& buffered(std::size_t i) noexcept;  ///< i-th oldest
  [[nodiscard]] const Epoch& buffered(std::size_t i) const noexcept;
  [[nodiscard]] Epoch* epoch_at(std::uint64_t met_us) noexcept;
  void attach(const Frame& frame) noexcept;
  void fuse_oldest() noexcept;
  void fuse_gnss(const Epoch& e) noexcept;
  void fuse_altimeter(const Epoch& e) noexcept;
  /// A reset needs a usable IMU at `e` and at every newer epoch (section 7.4).
  [[nodiscard]] bool can_reset(const Epoch& e) const noexcept;
  void gnss_reset(const Epoch& e) noexcept;
  /// "Becomes invalid" (section 7.4): wait for a GNSS reset.
  void invalidate() noexcept;
  void make_record(const Frame& frame) noexcept;
  void count(Counter c) noexcept;

  Params params_;
  std::size_t lag_;
  std::uint32_t alignment_frames_;
  std::uint32_t zupt_window_;
  std::uint32_t reject_limit_;
  std::uint32_t alt_reject_limit_;
  std::uint32_t confirm_fixes_;
  std::uint32_t max_hold_;
  std::int64_t degraded_after_us_;  ///< us(fusion.gnss_outage_degraded_s)
  double cos_max_tilt_;             ///< cos(altimeter.max_tilt_rad)

  msgs::NavStatus status_ = msgs::NavStatus::kUninitialized;
  Vector<3> align_sum_{};
  std::uint32_t align_n_ = 0;
  bool initialized_ = false;
  State x_;        ///< Fused state x_f.
  Covariance p_;   ///< Fused covariance P_f.
  std::uint64_t fused_met_us_ = 0;      ///< t_f
  std::uint64_t init_met_us_ = 0;       ///< t_init
  std::uint64_t last_pos_time_us_ = 0;  ///< t_pos
  Vector<3> last_f_{};
  Vector<3> last_w_{};
  std::array<Epoch, kBufferCapacity> buffer_{};
  std::size_t head_ = 0;  ///< Index of the oldest epoch.
  std::size_t size_ = 0;
  Counts counts_{};
  std::uint32_t prev_gnss_count_ = 0;
  std::uint32_t prev_alt_count_ = 0;
  bool have_prev_ = false;
  std::uint64_t prev_met_us_ = 0;
  std::uint32_t still_run_ = 0;  ///< Stationary run (section 5.4).
  std::uint32_t imu_hold_ = 0;   ///< Hold count (section 3.1).
  // Divergence detection and recovery (section 7.4): `confirm` is none unless confirming_.
  bool invalid_ = false;
  bool confirming_ = false;
  std::uint32_t confirm_ = 0;
  std::uint32_t reject_run_ = 0;      ///< Consecutive GNSS position rejections.
  std::uint32_t alt_reject_run_ = 0;  ///< Consecutive altimeter rejections while valid.

  Record record_;
  Vector<3> output_accel_{};
  double last_reset_shift_m_ = 0.0;
  std::array<GatedUpdate, kMaxGatedUpdates> gated_{};
  std::size_t gated_size_ = 0;
  void note_gate(GatedUpdate::Kind kind, std::optional<double> d2) noexcept;
};

}  // namespace hoverslam::nav
