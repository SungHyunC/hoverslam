#include "hoverslam/cycle_stats.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>

#include "hoverslam/linalg.hpp"

namespace hoverslam {

std::uint32_t CycleStats::to_us(std::uint64_t ns) noexcept {
  const std::uint64_t us = (ns + 999U) / 1000U;
  return static_cast<std::uint32_t>(
      std::min<std::uint64_t>(us, std::numeric_limits<std::uint32_t>::max()));
}

void CycleStats::record(std::uint64_t ns, std::uint64_t met_us, std::uint8_t mode,
                        int planner_units) noexcept {
  last_ns_ = ns;
  if (count_ == 0 || ns > max_ns_) {
    max_ns_ = ns;
    max_met_us_ = met_us;
    max_mode_ = mode;
    max_units_ = planner_units;
  }
  sum_ns_ += ns;
  ++count_;
  if (ns > budget_ns_) {
    ++overruns_;
  }
  const std::size_t bin = std::min<std::size_t>(ns / 1000U, kBins - 1);
  ++element(histogram_, bin);
}

double CycleStats::mean_us() const noexcept {
  return count_ == 0 ? 0.0 : static_cast<double>(sum_ns_) / static_cast<double>(count_) / 1000.0;
}

std::uint32_t CycleStats::percentile_us(double p) const noexcept {
  if (count_ == 0) {
    return 0;
  }
  const auto target =
      static_cast<std::uint64_t>(std::clamp(p, 0.0, 1.0) * static_cast<double>(count_ - 1)) + 1U;
  std::uint64_t seen = 0;
  for (std::size_t bin = 0; bin < kBins; ++bin) {
    seen += element(histogram_, bin);
    if (seen >= target) {
      return static_cast<std::uint32_t>(bin + 1);
    }
  }
  return static_cast<std::uint32_t>(kBins);
}

}  // namespace hoverslam
