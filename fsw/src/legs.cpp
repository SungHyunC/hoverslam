#include "hoverslam/legs.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace hoverslam {

namespace {

[[nodiscard]] std::uint32_t leg_bit(int leg) noexcept {
  return 1U << static_cast<unsigned>(leg);
}

}  // namespace

LegSensors::LegSensors(const LegsConfig& config, int leg_count) noexcept
    : config_(config),
      leg_count_(std::clamp(leg_count, VehicleConfig::kMinLegs, VehicleConfig::kMaxLegs)) {}

void LegSensors::start_flight() noexcept {
  armed_ = 0U;
  excluded_ = 0U;
}

void LegSensors::update(const Raw& raw) noexcept {
  for (int i = 0; i < leg_count_; ++i) {
    const auto k = static_cast<std::size_t>(i);
    int& cycles = closed_cycles_.at(k);
    if (raw.at(k)) {
      cycles = std::min(cycles + 1, config_.debounce_cycles);
    } else {
      cycles = 0;
      armed_ |= leg_bit(i);
    }
    debounced_ = cycles >= config_.debounce_cycles ? (debounced_ | leg_bit(i))
                                                   : (debounced_ & ~leg_bit(i));
  }
  excluded_ &= debounced_;  // an excluded leg is readmitted once its switch reads open
}

void LegSensors::set_above_zone(bool above) noexcept {
  if (above) {
    excluded_ |= debounced_;
  }
}

int LegSensors::closed() const noexcept { return std::popcount(closed_mask()); }

void LegSensors::disqualify(std::uint32_t mask) noexcept {
  disqualified_ |= mask & ((1U << static_cast<unsigned>(leg_count_)) - 1U);
}

int LegSensors::qualified() const noexcept {
  return leg_count_ - std::popcount(disqualified_ | excluded_);
}

void TouchdownJudge::reset() noexcept {
  stopped_cycles_ = 0;
  estimate_only_s_ = 0.0;
  raised_ = false;
}

void TouchdownJudge::start_flight() noexcept {
  reset();
  disagree_ = false;
}

TouchdownBasis TouchdownJudge::update(bool descending, bool estimate_down, bool stalled,
                                      double height_m, double vz_mps, const LegSensors& legs,
                                      double dt) noexcept {
  raised_ = false;
  if (!descending) {
    stopped_cycles_ = 0;
    estimate_only_s_ = 0.0;
    return TouchdownBasis::kNone;
  }
  stopped_cycles_ = std::abs(vz_mps) < touchdown_.speed_mps
                        ? std::min(stopped_cycles_ + 1, touchdown_.confirm_cycles)
                        : 0;
  const bool in_use = legs.in_use();
  // Closed legs count only below stuck_closed_height_m: above it they are the leg sensor
  // FDIR's (STUCK_CLOSED), and a leg it is about to disqualify must not cut the engine.
  const bool in_zone = height_m < legs_.stuck_closed_height_m;
  const bool leg_contact = in_zone && legs.closed() >= kEstimateLegs;
  const bool legs_down = in_zone && legs.down();
  // The estimate says down and no leg is closed: after touchdown_disagree_s, TOUCHDOWN_DISAGREE.
  estimate_only_s_ = in_use && estimate_down && !leg_contact ? estimate_only_s_ + dt : 0.0;
  const auto raise = [this]() {
    raised_ = !disagree_;
    disagree_ = true;
  };
  // Compared with half a cycle of tolerance so that N cycles of dt make N dt exactly.
  if (estimate_only_s_ >= legs_.touchdown_disagree_s - (0.5 * dt)) {
    raise();
  }
  if (in_use && estimate_down && leg_contact) {
    return TouchdownBasis::kEstimateAndLegs;  // the estimate route
  }
  // The routes that do not trust the estimate: legs_required legs.
  if (in_use && legs_down) {
    if (stalled) {
      return TouchdownBasis::kStallAndLegs;
    }
    if (stopped_cycles_ >= touchdown_.confirm_cycles) {
      raise();  // the legs are down, the estimate still above its confirmation height
      return TouchdownBasis::kLegs;
    }
    return TouchdownBasis::kNone;
  }
  if (stalled && (!in_use || disagree_)) {
    return TouchdownBasis::kStall;
  }
  return TouchdownBasis::kNone;
}

}  // namespace hoverslam
