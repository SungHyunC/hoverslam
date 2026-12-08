#pragma once

// GNC cycle execution-time statistics: last, max, mean, overruns and percentiles from a
// fixed 1 µs histogram, and what the slowest cycle was doing (MET, flight mode, planner work
// units), so an outlier can be told apart from host preemption. Fixed storage, no heap.

#include <array>
#include <cstddef>
#include <cstdint>

namespace hoverslam {

class CycleStats {
 public:
  static constexpr std::size_t kBins = 4096;  ///< 1 µs bins; the last bin collects the rest.

  explicit CycleStats(std::uint64_t budget_ns) noexcept : budget_ns_(budget_ns) {}

  /// Records one cycle: its time, MET, flight mode (msgs::FlightMode value) and the planner
  /// work units it did.
  void record(std::uint64_t ns, std::uint64_t met_us = 0, std::uint8_t mode = 0,
              int planner_units = 0) noexcept;

  [[nodiscard]] std::uint64_t count() const noexcept { return count_; }
  [[nodiscard]] std::uint64_t last_ns() const noexcept { return last_ns_; }
  [[nodiscard]] std::uint64_t max_ns() const noexcept { return max_ns_; }
  [[nodiscard]] std::uint32_t overruns() const noexcept { return overruns_; }
  /// The slowest cycle: its MET, flight mode and planner work units.
  [[nodiscard]] std::uint64_t max_met_us() const noexcept { return max_met_us_; }
  [[nodiscard]] std::uint8_t max_mode() const noexcept { return max_mode_; }
  [[nodiscard]] int max_planner_units() const noexcept { return max_units_; }
  [[nodiscard]] double mean_us() const noexcept;
  /// Upper edge (µs) of the histogram bin holding the `p` quantile, p in [0, 1].
  [[nodiscard]] std::uint32_t percentile_us(double p) const noexcept;

  /// Microseconds, rounded up so any nonzero time reports at least 1 µs.
  [[nodiscard]] static std::uint32_t to_us(std::uint64_t ns) noexcept;

 private:
  std::uint64_t budget_ns_;
  std::array<std::uint32_t, kBins> histogram_{};
  std::uint64_t count_ = 0;
  std::uint64_t sum_ns_ = 0;
  std::uint64_t last_ns_ = 0;
  std::uint64_t max_ns_ = 0;
  std::uint64_t max_met_us_ = 0;
  int max_units_ = 0;
  std::uint32_t overruns_ = 0;
  std::uint8_t max_mode_ = 0;
};

}  // namespace hoverslam
