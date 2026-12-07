#pragma once

// GNC cycle execution-time statistics: last, max, mean, overruns and percentiles from a
// fixed 1 µs histogram. Fixed storage, no heap.

#include <array>
#include <cstddef>
#include <cstdint>

namespace hoverslam {

class CycleStats {
 public:
  static constexpr std::size_t kBins = 4096;  ///< 1 µs bins; the last bin collects the rest.

  explicit CycleStats(std::uint64_t budget_ns) noexcept : budget_ns_(budget_ns) {}

  void record(std::uint64_t ns) noexcept;

  [[nodiscard]] std::uint64_t count() const noexcept { return count_; }
  [[nodiscard]] std::uint64_t last_ns() const noexcept { return last_ns_; }
  [[nodiscard]] std::uint64_t max_ns() const noexcept { return max_ns_; }
  [[nodiscard]] std::uint32_t overruns() const noexcept { return overruns_; }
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
  std::uint32_t overruns_ = 0;
};

}  // namespace hoverslam
