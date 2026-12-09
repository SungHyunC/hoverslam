#pragma once

// Measurement management of the redundant sensors (docs/nav.md section 12) and the filter
// behind it.
//
// Since protocol 4 the SensorFrame carries three units (A, B, C) of the IMU, the GNSS
// receiver and the laser altimeter. Management checks each unit's sample (section 12.2),
// assembles the receivers' and altimeters' epochs by measurement time (12.10), compares the
// units (12.3 to 12.6, the tie-break of 12.11), isolates a failed one and fuses the rest into
// the single-unit frame the unchanged filter of sections 3 to 7 consumes, referred to unit A's
// mount, antenna and altimeter. It widens the filter's bias variance when a set of units
// changes (12.7) and evaluates the monitors after the filter step (12.8).
//
// ManagedFilter is the filter fsw flies and hs-fsw-nav-replay replays: with
// nav.toml management.enabled = false it is the stage-2 filter on unit A, bit for bit
// (make_frame); with true, the filter behind management. Each function follows the function
// of the same name in tools/nav/mm_ref.py, with the arithmetic of section 8.1 (binary64, no
// contraction, every sum from 0.0 in the order written). Fixed-size storage: no heap and no
// exceptions after construction, and every loop is bounded by the unit count, a window
// (at most kMaxManagementCount entries) or the filter's lag.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "hoverslam/config.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/nav/matrix.hpp"
#include "hoverslam/nav/nav_filter.hpp"

namespace hoverslam::nav {

/// Kinds as in SENSOR_ISOLATED's value (reason x 100 + kind x 10 + unit).
enum class SensorKind : std::uint8_t { kImu = 1, kGnss = 2, kAltimeter = 3 };

/// Monitor flag bits (section 12.8, SensorHealth.monitor_flags).
inline constexpr std::uint8_t kGnssBiasFlag = 1;
inline constexpr std::uint8_t kAltimeterBiasFlag = 2;
inline constexpr std::uint8_t kGnssNisFlag = 4;
inline constexpr std::uint8_t kAltimeterNisFlag = 8;

/// Section 12.2: a finite sample is implausible only beyond its range by more than this many
/// (noise sigma + bias sigma) of its sensor.
inline constexpr double kRangeMarginSigmas = 6.0;

/// Largest window and NIS window (config.hpp bounds the nav.toml counts by the same value).
inline constexpr std::size_t kMaxWindow = static_cast<std::size_t>(kMaxManagementCount);

/// One management event (an INFO event of fsw: SENSOR_ISOLATED, GNSS_CALIBRATED,
/// NAV_MONITOR_CHANGE) with its value.
struct ManagementEvent {
  msgs::InfoCode code = msgs::InfoCode::kNone;
  double value = 0.0;
};

/// Events one frame can raise: an isolation of each unit, the calibration, the monitors.
inline constexpr std::size_t kMaxFrameEvents = (3 * kManagedUnits) + 2;

/// What management reports after a frame (mm_ref.MgmtRecord): the SensorHealth fields, the
/// frame's events and the fused single-unit frame it gave the filter. Kinds are in the order
/// IMU, GNSS, altimeter.
struct ManagementRecord {
  using PerUnit = std::array<std::array<std::uint8_t, kManagedUnits>, 3>;
  std::array<msgs::SensorSetStatus, 3> set_status{};
  std::array<std::array<msgs::UnitHealth, kManagedUnits>, 3> health{};
  std::array<std::array<msgs::IsolationReason, kManagedUnits>, 3> isolation{};
  std::array<std::array<double, kManagedUnits>, 3> statistic{};
  std::array<std::array<std::uint32_t, kManagedUnits>, 3> excluded{};
  bool gnss_calibrated = false;
  UnitVectors gnss_calibration_m{};
  std::uint8_t monitor_flags = 0;
  std::array<ManagementEvent, kMaxFrameEvents> events{};
  std::size_t event_count = 0;
  Frame fused;  ///< The frame given to the filter.

  [[nodiscard]] std::span<const ManagementEvent> frame_events() const noexcept {
    return std::span<const ManagementEvent>(events).first(event_count);
  }
};

/// A window of up to kMaxWindow vectors, oldest first (mm_ref's lists with `del w[0]`).
template <std::size_t M>
class Window {
 public:
  void clear() noexcept {
    head_ = 0;
    size_ = 0;
  }
  /// Appends `v`, dropping the oldest entry beyond `limit` entries (limit <= kMaxWindow).
  void push(const Vector<M>& v, std::size_t limit) noexcept;
  [[nodiscard]] std::size_t size() const noexcept { return size_; }
  /// The i-th oldest entry.
  [[nodiscard]] const Vector<M>& at(std::size_t i) const noexcept {
    return element(entries_, (head_ + i) % kMaxWindow);
  }
  /// Component `i` of the mean: a sum from 0.0, oldest entry first, divided by the size.
  [[nodiscard]] double mean(std::size_t i) const noexcept;

 private:
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
  std::array<Vector<M>, kMaxWindow> entries_{};
  std::size_t head_ = 0;
  std::size_t size_ = 0;
};

/// Events raised in one frame.
class EventList {
 public:
  void clear() noexcept { size_ = 0; }
  void add(msgs::InfoCode code, double value) noexcept;
  [[nodiscard]] std::span<const ManagementEvent> events() const noexcept {
    return std::span<const ManagementEvent>(events_).first(size_);
  }

 private:
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
  std::array<ManagementEvent, kMaxFrameEvents> events_{};
  std::size_t size_ = 0;
};

/// The residuals of a tie-break epoch (section 12.11, step 2): per participating unit its
/// residual, and the Cholesky factor of S.
template <std::size_t R>
struct TieBreakInput {
  std::array<Vector<R>, kManagedUnits> residual{};
  Matrix<R, R> lo;
};

/// Validity counters, pair windows, isolation, tie-break and fusion of one sensor kind
/// (sections 12.2, 12.4 and 12.11; mm_ref.KindManager). M: compared components; R: the
/// tie-break's residual components, 0 for a kind without a tie-break (the IMUs).
template <std::size_t M, std::size_t R>
class KindManager {
 public:
  using Values = std::array<std::optional<Vector<M>>, kManagedUnits>;

  KindManager(SensorKind kind, const Vector<M>& thresholds, int window, int isolate_after,
              int implausible_after, double gate, double separation) noexcept;

  [[nodiscard]] bool live(std::size_t u) const noexcept { return !element(isolated_, u); }
  [[nodiscard]] std::size_t live_count() const noexcept;
  /// Live and taken part in one of the last `window` epochs.
  [[nodiscard]] bool usable(std::size_t u) const noexcept {
    return live(u) && element(absent_run_, u) < window_;
  }
  [[nodiscard]] msgs::SensorSetStatus set_status() const noexcept;
  [[nodiscard]] std::array<bool, kManagedUnits> live_set() const noexcept;

  /// Section 12.2 for a new sample of live unit u: whether it is plausible.
  bool judge(std::size_t u, bool plausible, EventList& events) noexcept;
  void isolate(std::size_t u, msgs::IsolationReason reason, EventList& events) noexcept;
  void set_health(std::size_t u, msgs::UnitHealth h) noexcept { element(health_, u) = h; }

  /// One epoch (section 12.4) of the live units taking part (`values`). `evaluate` (the
  /// tie-break's filter, called only when the tie-break runs) fills a TieBreakInput and
  /// returns false to decline. Returns the fused vector, or nothing.
  template <typename Evaluate>
  std::optional<Vector<M>> compare_and_fuse(const Values& values, EventList& events,
                                            Evaluate&& evaluate) noexcept;

  [[nodiscard]] const std::array<msgs::UnitHealth, kManagedUnits>& health() const noexcept {
    return health_;
  }
  [[nodiscard]] const std::array<msgs::IsolationReason, kManagedUnits>& reasons() const noexcept {
    return reason_;
  }
  [[nodiscard]] const std::array<double, kManagedUnits>& statistic() const noexcept {
    return statistic_;
  }
  [[nodiscard]] const std::array<std::uint32_t, kManagedUnits>& excluded() const noexcept {
    return excluded_;
  }

 private:
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
  struct PairResult {
    bool miss = false;
    double stat = 0.0;
  };
  [[nodiscard]] PairResult pair_test(std::size_t p) const noexcept;
  void clear_tie() noexcept;
  template <typename Evaluate>
  std::optional<std::size_t> tie_break(std::size_t a, std::size_t b, bool miss,
                                       Evaluate&& evaluate) noexcept;

  SensorKind kind_;
  Vector<M> thresholds_;
  std::size_t window_;
  std::uint32_t isolate_after_;
  std::uint32_t implausible_after_;
  double gate_;
  double separation_;
  std::array<bool, kManagedUnits> isolated_{};
  std::array<msgs::IsolationReason, kManagedUnits> reason_{};
  std::array<msgs::UnitHealth, kManagedUnits> health_{};
  std::array<double, kManagedUnits> statistic_{};
  std::array<std::uint32_t, kManagedUnits> excluded_{};
  std::array<std::uint32_t, kManagedUnits> implausible_run_{};
  std::array<std::uint32_t, kManagedUnits> odd_run_{};
  std::array<std::size_t, kManagedUnits> absent_run_{};
  std::array<Window<M>, 3> windows_{};  ///< Pairs (A, B), (A, C), (B, C).
  bool disagree_ = false;
  std::array<Window<(R > 0 ? R : 1)>, kManagedUnits> tie_windows_{};
  std::optional<std::size_t> tie_unit_;
  std::uint32_t tie_run_ = 0;
};

/// The pending samples of one kind and the time of its last epoch (section 12.10).
template <typename V>
class EpochAssembler {
 public:
  explicit EpochAssembler(std::int64_t timeout_us) noexcept : timeout_us_(timeout_us) {}

  template <std::size_t M, std::size_t R>
  void offer(KindManager<M, R>& kind, std::size_t u, std::uint64_t t, const V& value,
             bool plausible_value, std::uint64_t met_us, EventList& events) noexcept;
  /// The epoch due at this frame: its time and the participants' values.
  template <std::size_t M, std::size_t R>
  bool take(const KindManager<M, R>& kind, std::uint64_t met_us, std::uint64_t& tau,
            std::array<std::optional<V>, kManagedUnits>& values) noexcept;

 private:
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
  struct Pending {
    std::uint64_t t = 0;
    V value{};
  };
  std::int64_t timeout_us_;
  std::array<std::optional<Pending>, kManagedUnits> pending_{};
  std::array<std::optional<std::uint64_t>, kManagedUnits> last_time_{};
  std::optional<std::uint64_t> last_epoch_;
};

/// Section 12.2: the plausibility limits.
struct RangeLimits {
  double accel = 0.0;
  double gyro = 0.0;
  Vector<3> gnss_position{};
  double gnss_velocity = 0.0;
  double altimeter_low = 0.0;
  double altimeter_high = 0.0;
};
[[nodiscard]] RangeLimits range_limits(const ManagementParams& m) noexcept;

/// The navigation filter behind measurement management (mm_ref.ManagedNavFilter).
class ManagedFilter {
 public:
  /// `params.management.enabled` selects management; `params` as for NavFilter.
  explicit ManagedFilter(const Params& params) noexcept;

  /// Processes one SensorFrame (section 12.1, then section 4.2) and returns the filter's
  /// record.
  const Record& step(const msgs::SensorFrame& packet, const msgs::PacketMeta& meta) noexcept;

  [[nodiscard]] bool managed() const noexcept { return on_; }
  [[nodiscard]] const NavFilter& filter() const noexcept { return nav_; }
  [[nodiscard]] const Record& record() const noexcept { return nav_.record(); }
  /// The management record of the last frame; with management off, every health field is
  /// NOT_MANAGED and `fused` is unit A's view (make_frame).
  [[nodiscard]] const ManagementRecord& management() const noexcept { return record_; }
  /// The frame the filter was given last.
  [[nodiscard]] const Frame& fused() const noexcept { return record_.fused; }

 private:
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
  using ImuKind = KindManager<6, 0>;
  using GnssKind = KindManager<6, 3>;
  using AltKind = KindManager<1, 1>;
  struct Fix {
    Vector<3> p{};
    Vector<3> v{};
  };

  [[nodiscard]] Matrix<3, 3> attitude() const noexcept;
  std::optional<Vector<6>> imu(const msgs::SensorFrame& frame) noexcept;
  bool gnss(const msgs::SensorFrame& frame, std::uint64_t met_us, const Vector<3>& omega,
            std::uint64_t& tau, Vector<6>& fused) noexcept;
  void calibrate(GnssKind::Values& values) noexcept;
  bool altimeter(const msgs::SensorFrame& frame, std::uint64_t met_us, std::uint64_t& tau,
                 double& fused) noexcept;
  void inflate(SensorKind kind) noexcept;
  void monitors() noexcept;
  void make_record(const Frame& fused) noexcept;
  /// The filter at `tau` (section 12.11, step 1) with this frame's fused IMU sample.
  [[nodiscard]] bool state_at(std::uint64_t tau, State& x, Covariance& p) const noexcept;

  Params params_;
  bool on_;
  NavFilter nav_;
  RangeLimits limits_{};
  ImuKind imu_;
  GnssKind gnss_;
  AltKind alt_;
  EpochAssembler<Fix> gnss_epochs_;
  EpochAssembler<double> alt_epochs_;
  std::array<Matrix<3, 3>, kManagedUnits> rot_units_{};
  std::array<std::optional<std::uint32_t>, kManagedUnits> prev_imu_count_{};
  std::array<std::optional<std::uint32_t>, kManagedUnits> prev_gnss_count_{};
  std::array<std::optional<std::uint32_t>, kManagedUnits> prev_alt_count_{};
  Vector<3> omega_{};       ///< ω̂ₙ₋₁
  Vector<3> omega_prev_{};  ///< ω̂ₙ₋₂
  // The fused fix and altimeter sample (section 12.5, 12.6).
  bool fused_gnss_valid_ = false;
  std::uint32_t fused_gnss_count_ = 0;
  std::uint64_t fused_gnss_time_ = 0;
  Vector<6> fused_gnss_{};
  bool fused_alt_valid_ = false;
  std::uint32_t fused_alt_count_ = 0;
  std::uint64_t fused_alt_time_ = 0;
  double fused_alt_range_ = 0.0;
  // Calibration (section 12.5).
  bool calibrated_ = false;
  bool calibration_changed_ = false;
  UnitVectors cal_sum_{};
  std::uint32_t cal_n_ = 0;
  UnitVectors calibration_{};
  // Monitors (section 12.8).
  Window<1> gnss_nis_;
  Window<1> alt_nis_;
  std::uint8_t flags_ = 0;
  std::optional<Vector<6>> frame_imu_;  ///< This frame's fused IMU sample.
  EventList events_;
  ManagementRecord record_;
};

}  // namespace hoverslam::nav
