#include "hoverslam/nav/management.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>

#include "hoverslam/config.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/nav/matrix.hpp"
#include "hoverslam/nav/nav_filter.hpp"
#include "hoverslam/sensor_units.hpp"

// Section numbers refer to docs/nav.md. Each function mirrors the function of the same name in
// tools/nav/mm_ref.py; every expression keeps the grouping written there.

namespace hoverslam::nav {
namespace {

using V3 = Vector<3>;
using Mat3 = Matrix<3, 3>;
using msgs::IsolationReason;
using msgs::SensorSetStatus;
using msgs::UnitHealth;

/// The pairs (A, B), (A, C), (B, C), in this order (section 12).
constexpr std::array<std::pair<std::size_t, std::size_t>, 3> kPairs{{{0, 1}, {0, 2}, {1, 2}}};

/// The index in kPairs of the pair (a, b), a < b.
[[nodiscard]] constexpr std::size_t pair_index(std::size_t a, std::size_t b) noexcept {
  return a == 0 ? b - 1 : 2;
}

[[nodiscard]] V3 cross(const V3& a, const V3& b) noexcept {
  return {(a[1] * b[2]) - (a[2] * b[1]), (a[2] * b[0]) - (a[0] * b[2]),
          (a[0] * b[1]) - (a[1] * b[0])};
}

[[nodiscard]] double dot(const V3& a, const V3& b) noexcept {
  double s = 0.0;
  s += a[0] * b[0];
  s += a[1] * b[1];
  s += a[2] * b[2];
  return s;
}

/// Every component finite and |v_i| <= limits_i (NaN fails).
[[nodiscard]] bool within(const V3& v, const V3& limits) noexcept {
  for (std::size_t i = 0; i < 3; ++i) {
    if (!std::isfinite(element(v, i)) || !(std::abs(element(v, i)) <= element(limits, i))) {
      return false;
    }
  }
  return true;
}

/// The middle value max(min(a, b), min(max(a, b), c)); std::min and std::max return their
/// first argument on a tie, as Python's min and max do.
[[nodiscard]] double median3(double a, double b, double c) noexcept {
  return std::max(std::min(a, b), std::min(std::max(a, b), c));
}

/// Solves L w = b (section 8.2).
template <std::size_t R>
[[nodiscard]] Vector<R> forward(const Matrix<R, R>& lo, const Vector<R>& b) noexcept {
  Vector<R> w{};
  for (std::size_t i = 0; i < R; ++i) {
    double t = element(b, i);
    for (std::size_t k = 0; k < i; ++k) {
      t -= lo(i, k) * element(w, k);
    }
    element(w, i) = t / lo(i, i);
  }
  return w;
}

[[nodiscard]] std::size_t bounded_window(int n) noexcept {
  return std::clamp<std::size_t>(n < 1 ? 1U : static_cast<std::size_t>(n), 1U, kMaxWindow);
}

[[nodiscard]] std::uint32_t at_least_one(int n) noexcept {
  return n < 1 ? 1U : static_cast<std::uint32_t>(n);
}

template <std::size_t M>
[[nodiscard]] Vector<M> fill(double v) noexcept {
  Vector<M> out{};
  out.fill(v);
  return out;
}

}  // namespace

// --- Window, events ----------------------------------------------------------------------------

template <std::size_t M>
void Window<M>::push(const Vector<M>& v, std::size_t limit) noexcept {
  const std::size_t cap = std::min(limit, kMaxWindow);
  while (size_ >= cap && size_ > 0) {
    head_ = (head_ + 1) % kMaxWindow;
    --size_;
  }
  element(entries_, (head_ + size_) % kMaxWindow) = v;
  ++size_;
}

template <std::size_t M>
double Window<M>::mean(std::size_t i) const noexcept {
  double s = 0.0;
  for (std::size_t k = 0; k < size_; ++k) {
    s += element(at(k), i);
  }
  return s / static_cast<double>(size_);
}

void EventList::add(msgs::InfoCode code, double value) noexcept {
  if (size_ < events_.size()) {
    element(events_, size_) = ManagementEvent{.code = code, .value = value};
    ++size_;
  }
}

// --- One sensor kind (sections 12.2, 12.4, 12.11) -------------------------------------------

template <std::size_t M, std::size_t R>
KindManager<M, R>::KindManager(SensorKind kind, const Vector<M>& thresholds, int window,
                               int isolate_after, int implausible_after, double gate,
                               double separation) noexcept
    : kind_(kind),
      thresholds_(thresholds),
      window_(bounded_window(window)),
      isolate_after_(at_least_one(isolate_after)),
      implausible_after_(at_least_one(implausible_after)),
      gate_(gate),
      separation_(separation) {
  health_.fill(UnitHealth::kOk);
  reason_.fill(IsolationReason::kNone);
}

template <std::size_t M, std::size_t R>
std::size_t KindManager<M, R>::live_count() const noexcept {
  std::size_t n = 0;
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    n += live(u) ? 1U : 0U;
  }
  return n;
}

template <std::size_t M, std::size_t R>
std::array<bool, kManagedUnits> KindManager<M, R>::live_set() const noexcept {
  std::array<bool, kManagedUnits> s{};
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    element(s, u) = live(u);
  }
  return s;
}

template <std::size_t M, std::size_t R>
SensorSetStatus KindManager<M, R>::set_status() const noexcept {
  std::size_t n = 0;
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    n += usable(u) ? 1U : 0U;
  }
  if (n == 3) {
    return SensorSetStatus::kTriplex;
  }
  if (n == 2) {
    return disagree_ ? SensorSetStatus::kDuplexDisagree : SensorSetStatus::kDuplex;
  }
  return n == 1 ? SensorSetStatus::kSimplex : SensorSetStatus::kNone;
}

template <std::size_t M, std::size_t R>
void KindManager<M, R>::clear_tie() noexcept {
  for (auto& w : tie_windows_) {
    w.clear();
  }
  tie_unit_.reset();
  tie_run_ = 0;
}

template <std::size_t M, std::size_t R>
void KindManager<M, R>::isolate(std::size_t u, IsolationReason reason,
                                EventList& events) noexcept {
  element(isolated_, u) = true;
  element(reason_, u) = reason;
  element(health_, u) = UnitHealth::kIsolated;
  element(statistic_, u) = 0.0;
  element(odd_run_, u) = 0;
  for (std::size_t p = 0; p < kPairs.size(); ++p) {
    if (element(kPairs, p).first == u || element(kPairs, p).second == u) {
      element(windows_, p).clear();
    }
  }
  clear_tie();
  const auto value = (static_cast<std::uint32_t>(reason) * 100U) +
                     (static_cast<std::uint32_t>(kind_) * 10U) + static_cast<std::uint32_t>(u);
  events.add(msgs::InfoCode::kSensorIsolated, static_cast<double>(value));
}

template <std::size_t M, std::size_t R>
bool KindManager<M, R>::judge(std::size_t u, bool plausible, EventList& events) noexcept {
  if (!plausible) {
    ++element(implausible_run_, u);
    element(health_, u) = UnitHealth::kImplausible;
    if (element(implausible_run_, u) >= implausible_after_) {
      isolate(u, IsolationReason::kImplausible, events);
    }
    return false;
  }
  element(implausible_run_, u) = 0;
  element(health_, u) = UnitHealth::kOk;
  return true;
}

template <std::size_t M, std::size_t R>
KindManager<M, R>::PairResult KindManager<M, R>::pair_test(
    std::size_t p) const noexcept {
  const Window<M>& w = element(windows_, p);
  PairResult r;
  if (w.size() < window_) {
    return r;
  }
  for (std::size_t i = 0; i < M; ++i) {
    const double m = std::abs(w.mean(i));
    const double thr = element(thresholds_, i);
    const double ratio = m / thr;
    if (ratio > r.stat) {  // max(stat, m / thr): the first of equal values
      r.stat = ratio;
    }
    r.miss = r.miss || m > thr;
  }
  return r;
}

template <std::size_t M, std::size_t R>
template <typename Evaluate>
std::optional<std::size_t> KindManager<M, R>::tie_break(std::size_t a, std::size_t b, bool miss,
                                                        Evaluate&& evaluate) noexcept {
  static_assert(R > 0);
  TieBreakInput<R> in;
  if (!std::forward<Evaluate>(evaluate)(in)) {  // no filter state at the epoch: decline
    clear_tie();
    return std::nullopt;
  }
  for (const std::size_t u : {a, b}) {
    element(tie_windows_, u).push(element(in.residual, u), window_);
  }
  if (!miss || element(tie_windows_, a).size() < window_) {
    tie_unit_.reset();
    tie_run_ = 0;
    return std::nullopt;
  }
  std::array<double, kManagedUnits> d2{};
  for (const std::size_t u : {a, b}) {
    const Window<R>& w = element(tie_windows_, u);
    Vector<R> mean{};
    for (std::size_t i = 0; i < R; ++i) {
      element(mean, i) = w.mean(i);
    }
    const Vector<R> e = forward(in.lo, mean);
    double s = 0.0;
    for (std::size_t i = 0; i < R; ++i) {
      s += element(e, i) * element(e, i);
    }
    element(d2, u) = s;
  }
  const bool a_near = element(d2, a) <= element(d2, b);
  const std::size_t near = a_near ? a : b;
  const std::size_t far = a_near ? b : a;
  if (!(element(d2, far) > gate_) || !(element(d2, near) <= separation_ * gate_)) {
    tie_unit_.reset();
    tie_run_ = 0;
    return std::nullopt;
  }
  tie_run_ = tie_unit_ == far ? tie_run_ + 1 : 1U;
  tie_unit_ = far;
  if (tie_run_ >= isolate_after_) {
    return far;
  }
  return std::nullopt;
}

template <std::size_t M, std::size_t R>
template <typename Evaluate>
std::optional<Vector<M>> KindManager<M, R>::compare_and_fuse(const Values& values,
                                                             EventList& events,
                                                             Evaluate&& evaluate) noexcept {
  constexpr bool kTieBreak = R > 0;
  const std::array<bool, kManagedUnits> live_before = live_set();
  std::size_t live_n = 0;
  std::array<bool, kManagedUnits> part{};
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    element(part, u) = element(values, u).has_value();
  }
  // Step 1: participation.
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    if (!element(live_before, u)) {
      continue;
    }
    ++live_n;
    if (element(part, u)) {
      element(absent_run_, u) = 0;
    } else {
      if (element(health_, u) != UnitHealth::kImplausible) {
        element(health_, u) = UnitHealth::kNoSample;
      }
      ++element(excluded_, u);  // u32, wraps
      element(absent_run_, u) = std::min(element(absent_run_, u) + 1, window_);
    }
  }
  // Step 2: the pair windows.
  for (std::size_t p = 0; p < kPairs.size(); ++p) {
    const auto [a, b] = element(kPairs, p);
    const std::optional<Vector<M>>& va = element(values, a);
    const std::optional<Vector<M>>& vb = element(values, b);
    if (va.has_value() && vb.has_value()) {
      Vector<M> d{};
      for (std::size_t i = 0; i < M; ++i) {
        element(d, i) = element(*va, i) - element(*vb, i);
      }
      element(windows_, p).push(d, window_);
    }
  }
  // Step 3: the pair tests and the statistics.
  std::array<PairResult, 3> pr{};
  for (std::size_t p = 0; p < kPairs.size(); ++p) {
    const auto [a, b] = element(kPairs, p);
    if (element(part, a) && element(part, b)) {
      element(pr, p) = pair_test(p);
    }
  }
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    if (!element(live_before, u)) {
      continue;
    }
    double s = 0.0;
    bool first = true;
    for (std::size_t p = 0; p < kPairs.size(); ++p) {
      const auto [a, b] = element(kPairs, p);
      if (a == u || b == u) {
        if (first || element(pr, p).stat > s) {
          s = element(pr, p).stat;
        }
        first = false;
      }
    }
    element(statistic_, u) = s;
  }
  std::size_t part_n = 0;
  for (const bool in : part) {
    part_n += in ? 1U : 0U;
  }
  // Step 4: three live.
  if (live_n == 3) {
    if (part_n == 3) {
      for (std::size_t u = 0; u < kManagedUnits; ++u) {
        std::array<std::size_t, 2> mine{};
        std::size_t n = 0;
        std::size_t other = 0;
        for (std::size_t p = 0; p < kPairs.size(); ++p) {
          const auto [a, b] = element(kPairs, p);
          if (a == u || b == u) {
            element(mine, n) = p;
            ++n;
          } else {
            other = p;
          }
        }
        const bool odd = element(pr, mine[0]).miss && element(pr, mine[1]).miss &&
                         !element(pr, other).miss;
        element(odd_run_, u) = odd ? element(odd_run_, u) + 1 : 0U;
        if (odd) {
          element(health_, u) = UnitHealth::kSuspect;
        }
      }
      for (std::size_t u = 0; u < kManagedUnits; ++u) {
        if (element(odd_run_, u) >= isolate_after_) {
          isolate(u, IsolationReason::kCrossCompare, events);
        }
      }
    }
    // Fewer than three take part: every odd_run holds (section 12.4).
  } else {
    odd_run_.fill(0);
  }
  // Steps 5 and 6.
  const std::size_t live_now = live_count();
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    element(part, u) = element(part, u) && live(u);
  }
  std::array<std::size_t, kManagedUnits> parts{};
  part_n = 0;
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    if (element(part, u)) {
      element(parts, part_n) = u;
      ++part_n;
    }
  }
  disagree_ = false;
  if constexpr (kTieBreak) {
    if (live_now == 2 && part_n == 2) {
      const std::size_t a = parts[0];
      const std::size_t b = parts[1];
      const bool miss = element(pr, pair_index(a, b)).miss;
      const std::optional<std::size_t> loser =
          tie_break(a, b, miss, std::forward<Evaluate>(evaluate));
      if (loser.has_value()) {
        isolate(*loser, IsolationReason::kTieBreak, events);
        element(part, *loser) = false;
        part_n = 0;
        for (std::size_t u = 0; u < kManagedUnits; ++u) {
          if (element(part, u)) {
            element(parts, part_n) = u;
            ++part_n;
          }
        }
      } else if (miss) {
        disagree_ = true;
      }
    }
  } else {
    if (live_now == 2 && part_n == 2 && element(pr, pair_index(parts[0], parts[1])).miss) {
      disagree_ = true;  // two disagreeing IMUs: their mean (section 12.4)
    }
  }
  if (live_now != 2) {
    clear_tie();
  }
  // Two of three receivers or altimeters miscompare: nothing this epoch.
  const bool withhold = kTieBreak && live_now == 3 && part_n == 2 &&
                        element(pr, pair_index(parts[0], parts[1])).miss;
  if (part_n == 0 || withhold || (disagree_ && kTieBreak)) {
    return std::nullopt;
  }
  // The participants' values, in unit order.
  std::array<Vector<M>, kManagedUnits> in{};
  std::size_t n = 0;
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    const std::optional<Vector<M>>& v = element(values, u);
    if (element(part, u) && v.has_value()) {
      element(in, n) = *v;
      ++n;
    }
  }
  Vector<M> fused{};
  for (std::size_t i = 0; i < M; ++i) {
    if (n == 3) {
      element(fused, i) =
          median3(element(in[0], i), element(in[1], i), element(in[2], i));
    } else if (n == 2) {
      element(fused, i) = (element(in[0], i) + element(in[1], i)) / 2.0;
    } else {
      element(fused, i) = element(in[0], i);
    }
  }
  return fused;
}

// --- Epochs (section 12.10) ----------------------------------------------------------------

template <typename V>
template <std::size_t M, std::size_t R>
void EpochAssembler<V>::offer(KindManager<M, R>& kind, std::size_t u, std::uint64_t t,
                              const V& value, bool plausible_value, std::uint64_t met_us,
                              EventList& events) noexcept {
  std::optional<std::uint64_t>& last = element(last_time_, u);
  const bool in_sequence = t <= met_us && (!last.has_value() || *last < t);
  if (!kind.judge(u, plausible_value && in_sequence, events)) {
    return;
  }
  last = t;
  if (last_epoch_.has_value() && t <= *last_epoch_) {
    kind.set_health(u, UnitHealth::kNoSample);  // late: its epoch ran without it
    return;
  }
  element(pending_, u) = Pending{t, value};  // replaces an older pending sample, if any
}

template <typename V>
template <std::size_t M, std::size_t R>
bool EpochAssembler<V>::take(const KindManager<M, R>& kind, std::uint64_t met_us,
                             std::uint64_t& tau,
                             std::array<std::optional<V>, kManagedUnits>& values) noexcept {
  std::optional<std::uint64_t> oldest;
  bool waiting = false;
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    std::optional<Pending>& p = element(pending_, u);
    if (!kind.live(u)) {
      p.reset();
      continue;
    }
    if (p.has_value() && (!oldest.has_value() || p->t < *oldest)) {
      oldest = p->t;
    }
  }
  if (!oldest.has_value()) {
    return false;
  }
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    waiting = waiting || (kind.usable(u) && !element(pending_, u).has_value());
  }
  if (waiting &&
      static_cast<std::int64_t>(met_us) - static_cast<std::int64_t>(*oldest) < timeout_us_) {
    return false;
  }
  tau = *oldest;
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    std::optional<Pending>& p = element(pending_, u);
    element(values, u).reset();
    if (kind.live(u) && p.has_value() && p->t == tau) {
      element(values, u) = p->value;
      p.reset();
    }
  }
  last_epoch_ = tau;
  return true;
}

// --- The managed filter (section 12) ---------------------------------------------------------

RangeLimits range_limits(const ManagementParams& m) noexcept {
  const double k = kRangeMarginSigmas;
  // Per-sample sigma = density x sqrt(rate).
  const double root_rate = std::sqrt(1e6 / static_cast<double>(kNavFramePeriodUs));
  const double accel_sigma =
      (m.accel_noise_density_mps2_rthz * root_rate) + m.accel_bias_instability_mps2;
  const double gyro_sigma =
      (m.gyro_noise_density_radps_rthz * root_rate) + m.gyro_bias_instability_radps;
  const double alt_margin = k * (m.altimeter_sigma_m + m.altimeter_bias_sigma_m);
  RangeLimits r;
  r.accel = m.accel_range_mps2 + (k * accel_sigma);
  r.gyro = m.gyro_range_radps + (k * gyro_sigma);
  for (std::size_t i = 0; i < 3; ++i) {
    element(r.gnss_position, i) =
        m.gnss_position_range_m + (k * (element(m.gnss_position_sigma_m, i) +
                                        element(m.gnss_position_bias_sigma_m, i)));
  }
  r.gnss_velocity = m.gnss_velocity_range_mps + (k * m.gnss_velocity_sigma_mps);
  r.altimeter_low = -alt_margin;
  r.altimeter_high = m.altimeter_max_range_m + alt_margin;
  return r;
}

namespace {

[[nodiscard]] Vector<6> imu_thresholds(const ManagementParams& m) noexcept {
  return {m.accel_threshold_mps2, m.accel_threshold_mps2, m.accel_threshold_mps2,
          m.gyro_threshold_radps,  m.gyro_threshold_radps,  m.gyro_threshold_radps};
}

[[nodiscard]] Vector<6> gnss_thresholds(const ManagementParams& m) noexcept {
  return {m.gnss_position_threshold_m[0], m.gnss_position_threshold_m[1],
          m.gnss_position_threshold_m[2], m.gnss_velocity_threshold_mps,
          m.gnss_velocity_threshold_mps,  m.gnss_velocity_threshold_mps};
}

/// No tie-break (the IMUs): never called.
struct NoEvaluate {
  bool operator()(TieBreakInput<1>& /*in*/) const noexcept { return false; }
};

}  // namespace

ManagedFilter::ManagedFilter(const Params& params) noexcept
    : params_(params),
      on_(params.management.enabled),
      nav_(params),
      limits_(range_limits(params.management)),
      imu_(SensorKind::kImu, imu_thresholds(params.management), params.management.imu_window,
           params.management.imu_isolate, params.management.imu_implausible_isolate, 0.0, 0.0),
      gnss_(SensorKind::kGnss, gnss_thresholds(params.management), params.management.gnss_window,
            params.management.gnss_isolate, params.management.gnss_implausible_isolate,
            params.gnss_position_chi2, params.management.gnss_tie_break_separation),
      alt_(SensorKind::kAltimeter, fill<1>(params.management.altimeter_threshold_m),
           params.management.altimeter_window, params.management.altimeter_isolate,
           params.management.altimeter_implausible_isolate, params.altimeter_chi2,
           params.management.altimeter_tie_break_separation),
      gnss_epochs_(seconds_to_us(params.max_gnss_latency_s)),
      alt_epochs_(0) {  // the altimeters are sampled with the frame
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    element(rot_units_, u) =
        rotation(rotation_quaternion(element(params.management.imu_misalignment_rad, u)));
  }
  if (!on_) {
    for (auto& kind : record_.health) {
      kind.fill(UnitHealth::kNotManaged);
    }
    record_.set_status.fill(SensorSetStatus::kNotManaged);
  } else {
    make_record(Frame{});
  }
}

Mat3 ManagedFilter::attitude() const noexcept {
  if (nav_.initialized()) {
    return rotation(nav_.record().state.q);
  }
  const double y = params_.initial_yaw_rad;
  return rotation({std::cos(0.5 * y), 0.0, 0.0, std::sin(0.5 * y)});
}

bool ManagedFilter::state_at(std::uint64_t tau, State& x, Covariance& p) const noexcept {
  if (frame_imu_.has_value()) {
    const Vector<6>& s = *frame_imu_;
    return nav_.state_at(tau, {s[0], s[1], s[2]}, {s[3], s[4], s[5]}, x, p);
  }
  return nav_.state_at(tau, nav_.last_specific_force(), nav_.last_angular_rate(), x, p);
}

// -- section 12.3: IMUs --

std::optional<Vector<6>> ManagedFilter::imu(const msgs::SensorFrame& frame) noexcept {
  const ManagementParams& m = params_.management;
  const double period = static_cast<double>(kNavFramePeriodUs) * 1e-6;
  const V3 alpha{(omega_[0] - omega_prev_[0]) / period, (omega_[1] - omega_prev_[1]) / period,
                 (omega_[2] - omega_prev_[2]) / period};
  ImuKind::Values values{};
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    const V3 f = unit_vector(frame.imu_specific_force_mps2, u);
    const V3 w = unit_vector(frame.imu_angular_rate_radps, u);
    const std::uint32_t count = element(frame.imu_count, u);
    std::optional<std::uint32_t>& prev = element(prev_imu_count_, u);
    const bool fresh = element(frame.imu_valid, u) && (!prev.has_value() || count != *prev);
    prev = count;
    if (!imu_.live(u) || !fresh) {
      continue;
    }
    const bool plausible = within(f, fill<3>(limits_.accel)) && within(w, fill<3>(limits_.gyro));
    if (!imu_.judge(u, plausible, events_)) {
      continue;
    }
    const Mat3& r = element(rot_units_, u);
    const V3 fb = multiply(r, f);
    const V3 wb = multiply(r, w);
    const V3& mount_a = element(m.imu_mount_body_m, 0);
    const V3& mount_u = element(m.imu_mount_body_m, u);
    const V3 d{mount_a[0] - mount_u[0], mount_a[1] - mount_u[1], mount_a[2] - mount_u[2]};
    const V3 a1 = cross(alpha, d);
    const V3 a2 = cross(omega_, cross(omega_, d));
    element(values, u) = Vector<6>{(fb[0] + a1[0]) + a2[0], (fb[1] + a1[1]) + a2[1],
                                   (fb[2] + a1[2]) + a2[2], wb[0], wb[1], wb[2]};
  }
  const std::optional<Vector<6>> fused = imu_.compare_and_fuse(values, events_, NoEvaluate{});
  // The shift runs at every processed frame; ω̂ holds when nothing was fused.
  omega_prev_ = omega_;
  if (fused.has_value()) {
    omega_ = {(*fused)[3], (*fused)[4], (*fused)[5]};
  }
  return fused;
}

// -- section 12.5: receivers --

bool ManagedFilter::gnss(const msgs::SensorFrame& frame, std::uint64_t met_us, const V3& omega,
                         std::uint64_t& tau, Vector<6>& fused) noexcept {
  const ManagementParams& m = params_.management;
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    const std::uint32_t count = element(frame.gnss_fix_count, u);
    std::optional<std::uint32_t>& prev = element(prev_gnss_count_, u);
    const bool fresh = element(frame.gnss_valid, u) && (!prev.has_value() || count != *prev);
    prev = count;
    if (!gnss_.live(u) || !fresh) {
      continue;  // no new fix: nothing to judge
    }
    const std::uint64_t t = element(frame.gnss_time_met_us, u);
    const Fix fix{.p = unit_vector(frame.gnss_position_m, u),
                  .v = unit_vector(frame.gnss_velocity_mps, u)};
    const bool ok =
        within(fix.p, limits_.gnss_position) && within(fix.v, fill<3>(limits_.gnss_velocity));
    gnss_epochs_.offer(gnss_, u, t, fix, ok, met_us, events_);
  }
  std::array<std::optional<Fix>, kManagedUnits> fixes{};
  if (!gnss_epochs_.take(gnss_, met_us, tau, fixes)) {
    return false;
  }
  const Mat3 r = attitude();
  GnssKind::Values values{};
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    const std::optional<Fix>& fix = element(fixes, u);
    if (!fix.has_value()) {
      continue;
    }
    const Fix& fx = *fix;
    const V3& ant_a = element(m.gnss_antenna_body_m, 0);
    const V3& ant_u = element(m.gnss_antenna_body_m, u);
    const V3 d{ant_a[0] - ant_u[0], ant_a[1] - ant_u[1], ant_a[2] - ant_u[2]};
    const V3 rd = multiply(r, d);
    const V3 rv = multiply(r, cross(omega, d));
    const V3& c = element(calibration_, u);
    element(values, u) =
        Vector<6>{(fx.p[0] + rd[0]) - c[0], (fx.p[1] + rd[1]) - c[1], (fx.p[2] + rd[2]) - c[2],
                  fx.v[0] + rv[0],          fx.v[1] + rv[1],          fx.v[2] + rv[2]};
  }
  calibrate(values);
  const auto evaluate = [&](TieBreakInput<3>& in) {
    State x;
    Covariance p;
    if (!state_at(tau, x, p)) {
      return false;
    }
    V3 h{};
    if (!gnss_position_factor(params_, x, p, h, in.lo)) {
      return false;
    }
    for (std::size_t u = 0; u < kManagedUnits; ++u) {
      const std::optional<Vector<6>>& v = element(values, u);
      if (v.has_value()) {
        element(in.residual, u) = {(*v)[0] - h[0], (*v)[1] - h[1], (*v)[2] - h[2]};
      }
    }
    return true;
  };
  const std::optional<Vector<6>> out = gnss_.compare_and_fuse(values, events_, evaluate);
  if (!out.has_value()) {
    return false;
  }
  fused = *out;
  return true;
}

void ManagedFilter::calibrate(GnssKind::Values& values) noexcept {
  const ManagementParams& m = params_.management;
  if (calibrated_ || !nav_.initialized()) {
    return;
  }
  std::array<Vector<6>, kManagedUnits> all{};
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    const std::optional<Vector<6>>& v = element(values, u);
    if (!v.has_value()) {
      return;  // calibration needs all three receivers
    }
    element(all, u) = *v;
  }
  if (std::cmp_less(nav_.still_run(), params_.zupt_window_frames)) {
    return;
  }
  const Vector<6>& a = all[0];
  const Vector<6>& b = all[1];
  const Vector<6>& c = all[2];
  const V3 med{median3(a[0], b[0], c[0]), median3(a[1], b[1], c[1]), median3(a[2], b[2], c[2])};
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    for (std::size_t i = 0; i < 3; ++i) {
      element(element(cal_sum_, u), i) += element(element(all, u), i) - element(med, i);
    }
  }
  ++cal_n_;
  if (std::cmp_less(cal_n_, m.calibration_fixes)) {
    return;
  }
  const auto n = static_cast<double>(cal_n_);
  double largest = 0.0;
  bool first = true;
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    for (std::size_t i = 0; i < 3; ++i) {
      const double ci = element(element(cal_sum_, u), i) / n;
      element(element(calibration_, u), i) = ci;
      if (first || std::abs(ci) > largest) {
        largest = std::abs(ci);
      }
      first = false;
    }
  }
  calibrated_ = true;
  // GNSS_CALIBRATED first, then a SENSOR_ISOLATED per receiver beyond the limit, in unit
  // order (section 12.5).
  events_.add(msgs::InfoCode::kGnssCalibrated, largest);
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    bool beyond = false;
    for (std::size_t i = 0; i < 3; ++i) {
      beyond = beyond || std::abs(element(element(calibration_, u), i)) >
                             element(m.calibration_limit_m, i);
    }
    if (beyond) {
      gnss_.isolate(u, IsolationReason::kCalibration, events_);
      element(values, u).reset();  // it takes no part in this epoch either
    }
  }
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    std::optional<Vector<6>>& v = element(values, u);
    if (v.has_value()) {
      for (std::size_t i = 0; i < 3; ++i) {
        element(*v, i) -= element(element(calibration_, u), i);
      }
    }
  }
  calibration_changed_ = true;
}

// -- section 12.6: altimeters --

bool ManagedFilter::altimeter(const msgs::SensorFrame& frame, std::uint64_t met_us,
                              std::uint64_t& tau, double& fused) noexcept {
  const ManagementParams& m = params_.management;
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    const std::uint32_t count = element(frame.altimeter_count, u);
    std::optional<std::uint32_t>& prev = element(prev_alt_count_, u);
    const bool fresh = element(frame.altimeter_valid, u) && (!prev.has_value() || count != *prev);
    prev = count;
    if (!alt_.live(u) || !fresh) {
      continue;  // no new sample: nothing to judge
    }
    const std::uint64_t t = element(frame.altimeter_time_met_us, u);
    const double z = element(frame.altimeter_range_m, u);
    const bool ok =
        std::isfinite(z) && limits_.altimeter_low <= z && z <= limits_.altimeter_high;
    alt_epochs_.offer(alt_, u, t, z, ok, met_us, events_);
  }
  std::array<std::optional<double>, kManagedUnits> samples{};
  if (!alt_epochs_.take(alt_, met_us, tau, samples)) {
    return false;
  }
  const Mat3 r = attitude();
  const double c = r(2, 2);
  if (!(c >= std::cos(params_.altimeter_max_tilt_rad))) {
    return false;  // the filter ignores the altimeters at this tilt (section 5.3)
  }
  const V3 row{r(2, 0), r(2, 1), r(2, 2)};
  const double za = dot(row, element(m.altimeter_mount_body_m, 0));
  AltKind::Values values{};
  for (std::size_t u = 0; u < kManagedUnits; ++u) {
    const std::optional<double>& z = element(samples, u);
    if (z.has_value()) {
      const double zu = dot(row, element(m.altimeter_mount_body_m, u));
      element(values, u) = Vector<1>{*z + ((za - zu) / c)};
    }
  }
  const auto evaluate = [&](TieBreakInput<1>& in) {
    State x;
    Covariance p;
    if (!state_at(tau, x, p)) {
      return false;
    }
    double h = 0.0;
    double lo = 0.0;
    if (!altimeter_factor(params_, x, p, h, lo)) {
      return false;
    }
    in.lo(0, 0) = lo;
    for (std::size_t u = 0; u < kManagedUnits; ++u) {
      const std::optional<Vector<1>>& v = element(values, u);
      if (v.has_value()) {
        element(in.residual, u) = {(*v)[0] - h};
      }
    }
    return true;
  };
  const std::optional<Vector<1>> out = alt_.compare_and_fuse(values, events_, evaluate);
  if (!out.has_value()) {
    return false;
  }
  fused = (*out)[0];
  return true;
}

// -- section 12.7: bias states when the set changes --

void ManagedFilter::inflate(SensorKind kind) noexcept {
  const ManagementParams& m = params_.management;
  if (kind == SensorKind::kImu) {
    const double mis = m.imu_set_change_misalignment_rad * params_.g0_mps2;
    for (std::size_t i = 0; i < 3; ++i) {
      nav_.widen(kAccelBias + i,
                 (m.accel_bias_instability_mps2 * m.accel_bias_instability_mps2) + (mis * mis));
      nav_.widen(kGyroBias + i, m.gyro_bias_instability_radps * m.gyro_bias_instability_radps);
    }
  } else if (kind == SensorKind::kGnss) {
    for (std::size_t i = 0; i < 3; ++i) {
      const double s = element(m.gnss_set_change_sigma_m, i);
      nav_.widen(kGnssBias + i, s * s);
    }
  } else {
    const double s = m.altimeter_set_change_sigma_m;
    nav_.widen(kAltBias, s * s);
  }
}

// -- section 12.8: monitors --

void ManagedFilter::monitors() noexcept {
  const ManagementParams& m = params_.management;
  const std::size_t window = bounded_window(m.nis_window);
  for (const GatedUpdate& g : nav_.gated_updates()) {
    if (g.kind == GatedUpdate::Kind::kGnssPosition) {
      gnss_nis_.push({g.d2}, window);
    } else {
      alt_nis_.push({g.d2}, window);
    }
  }
  std::uint8_t flags = 0;
  if (nav_.initialized()) {
    const State& x = nav_.record().state;
    for (std::size_t i = 0; i < 3; ++i) {
      if (std::abs(element(x.bp, i)) >
          m.gnss_bias_limit_sigmas * element(params_.gnss_bias_sigma_m, i)) {
        flags |= kGnssBiasFlag;
      }
    }
    if (std::abs(x.bh) > m.altimeter_bias_limit_sigmas * params_.altimeter_bias_sigma_m) {
      flags |= kAltimeterBiasFlag;
    }
  }
  if (gnss_nis_.size() == window && gnss_nis_.mean(0) > m.gnss_nis_limit) {
    flags |= kGnssNisFlag;
  }
  if (alt_nis_.size() == window && alt_nis_.mean(0) > m.altimeter_nis_limit) {
    flags |= kAltimeterNisFlag;
  }
  if (flags != flags_) {
    events_.add(msgs::InfoCode::kNavMonitorChange, static_cast<double>(flags));
  }
  flags_ = flags;
}

// -- the step --

const Record& ManagedFilter::step(const msgs::SensorFrame& packet,
                                  const msgs::PacketMeta& meta) noexcept {
  if (!on_) {
    record_.fused = make_frame(packet, meta);
    return nav_.step(record_.fused);
  }
  if (nav_.ignores(meta.met_us)) {
    // Ignored (section 4.2): management changes nothing either, and its record repeats the
    // previous one, the fused frame included (section 12.1).
    record_.event_count = 0;
    record_.fused.tick = meta.tick;
    record_.fused.met_us = meta.met_us;
    return nav_.step(record_.fused);
  }
  events_.clear();
  const std::array<bool, kManagedUnits> imu_before = imu_.live_set();
  const std::array<bool, kManagedUnits> gnss_before = gnss_.live_set();
  const std::array<bool, kManagedUnits> alt_before = alt_.live_set();
  calibration_changed_ = false;
  frame_imu_ = imu(packet);
  const V3 omega =
      frame_imu_.has_value() ? V3{(*frame_imu_)[3], (*frame_imu_)[4], (*frame_imu_)[5]} : omega_;
  std::uint64_t tau = 0;
  Vector<6> fix{};
  if (gnss(packet, meta.met_us, omega, tau, fix)) {
    fused_gnss_valid_ = true;
    ++fused_gnss_count_;  // u32, wraps
    fused_gnss_time_ = tau;
    fused_gnss_ = fix;
  }
  double range = 0.0;
  if (altimeter(packet, meta.met_us, tau, range)) {
    fused_alt_valid_ = true;
    ++fused_alt_count_;
    fused_alt_time_ = tau;
    fused_alt_range_ = range;
  }
  // Section 12.7: a changed set widens the bias variance of its kind, once per frame, before
  // the filter step; so does the completed GNSS calibration.
  if (imu_.live_set() != imu_before) {
    inflate(SensorKind::kImu);
  }
  if (gnss_.live_set() != gnss_before || calibration_changed_) {
    inflate(SensorKind::kGnss);
  }
  if (alt_.live_set() != alt_before) {
    inflate(SensorKind::kAltimeter);
  }
  Frame fused;
  fused.tick = meta.tick;
  fused.met_us = meta.met_us;
  if (frame_imu_.has_value()) {
    const Vector<6>& s = *frame_imu_;
    fused.imu_specific_force_mps2 = {s[0], s[1], s[2]};
    fused.imu_angular_rate_radps = {s[3], s[4], s[5]};
    fused.imu_valid = true;
  }
  fused.gnss_position_m = {fused_gnss_[0], fused_gnss_[1], fused_gnss_[2]};
  fused.gnss_velocity_mps = {fused_gnss_[3], fused_gnss_[4], fused_gnss_[5]};
  fused.gnss_valid = fused_gnss_valid_;
  fused.gnss_fix_count = fused_gnss_count_;
  fused.gnss_time_met_us = fused_gnss_time_;
  fused.altimeter_range_m = fused_alt_range_;
  fused.altimeter_valid = fused_alt_valid_;
  fused.altimeter_count = fused_alt_count_;
  fused.altimeter_time_met_us = fused_alt_time_;
  const Record& rec = nav_.step(fused);
  monitors();
  make_record(fused);
  return rec;
}

void ManagedFilter::make_record(const Frame& fused) noexcept {
  ManagementRecord& r = record_;
  r.set_status = {imu_.set_status(), gnss_.set_status(), alt_.set_status()};
  r.health = {imu_.health(), gnss_.health(), alt_.health()};
  r.isolation = {imu_.reasons(), gnss_.reasons(), alt_.reasons()};
  r.statistic = {imu_.statistic(), gnss_.statistic(), alt_.statistic()};
  r.excluded = {imu_.excluded(), gnss_.excluded(), alt_.excluded()};
  r.gnss_calibrated = calibrated_;
  r.gnss_calibration_m = calibration_;
  r.monitor_flags = flags_;
  const auto ev = events_.events();
  r.event_count = ev.size();
  std::ranges::copy(ev, r.events.begin());
  r.fused = fused;
}

template class Window<1>;
template class Window<3>;
template class Window<6>;
template class KindManager<6, 0>;
template class KindManager<6, 3>;
template class KindManager<1, 1>;

}  // namespace hoverslam::nav
