#include "hoverslam/abort_height.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>

namespace hoverslam {

double AbortHeightRule::update(std::optional<double> gnss_new, std::optional<double> altimeter,
                               double estimate, double payable_m) noexcept {
  const auto window = static_cast<std::size_t>(config_.height_disagree_fixes);
  if (gnss_new.has_value() && altimeter.has_value()) {
    diffs_.at(next_) = *gnss_new - *altimeter;
    next_ = (next_ + 1) % window;
    count_ = std::min(count_ + 1, window);
    if (count_ == window) {
      double sum = 0.0;
      for (std::size_t i = 0; i < window; ++i) {
        sum += diffs_.at(i);
      }
      mean_ = sum / static_cast<double>(window);
    }
  }
  // Committed once the flown height is below the commit height: from then on the source of the
  // flown height never changes (FDIR-14).
  committed_ = committed_ || estimate + offset_ < config_.commit_height_m;
  if (committed_) {
    return offset_;
  }
  // The propellant bound, re-evaluated every cycle above the commit height; it only shrinks,
  // and the offset shrinks with it (with or without an altimeter height).
  bound_ = std::min(bound_, std::max(payable_m, 0.0));
  engaged_ = engaged_ || (count_ == window && std::abs(mean_) > config_.height_disagree_gate_m);
  if (engaged_ && altimeter.has_value()) {
    const double lower = *altimeter + std::min(mean_, 0.0);
    offset_ = std::min(lower - estimate, 0.0);
  }
  offset_ = std::max(offset_, -bound_);
  return offset_;
}

}  // namespace hoverslam
