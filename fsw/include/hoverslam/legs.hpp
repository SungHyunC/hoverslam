#pragma once

// Leg touchdown switches and the touchdown judgement that uses them (docs/fdir.md section 3.8,
// FDIR-11; issue #18).
//
// The engine is never cut on the height estimate alone. LegSensors debounces the switches;
// TouchdownJudge combines them with the estimate-based confirmation (TouchdownDetector) and the
// stalled-descent confirmation (F3) into the one touchdown that cuts the engine.

#include <array>
#include <cstdint>

#include "hoverslam/config.hpp"
#include "hoverslam/state_access.hpp"

namespace hoverslam {

/// The leg switches of the vehicle.toml leg layout, debounced.
///
/// A switch counts as closed once it has read closed for `[legs] debounce_cycles` consecutive
/// cycles, and as open from its first open cycle. A leg counts towards touchdown when its
/// switch is debounced closed, the leg is not disqualified, and the switch has read open at
/// least once since the flight began (`start_flight()`): a switch closed throughout, from the
/// pad on, never counts. Nor does a switch debounced closed while the estimated base was at or
/// above `[legs] stuck_closed_height_m` (`set_above_zone()`), until it reads open again: such a
/// leg is also unavailable, as a disqualified one is. Disqualification is the fsw FDIR PR's
/// (STUCK_CLOSED, OPEN_ON_PAD, docs/fdir.md section 3.8): it calls `disqualify()`, and a
/// disqualified leg neither counts nor is available.
class LegSensors {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  using Raw = std::array<bool, VehicleConfig::kMaxLegs>;

  LegSensors(const LegsConfig& config, int leg_count) noexcept;

  /// A new flight (LAUNCH): every switch must read open again before it counts.
  void start_flight() noexcept;
  /// One cycle of raw switch states, in the order of the leg layout.
  void update(const Raw& raw) noexcept;
  /// Whether the estimated base is at or above `[legs] stuck_closed_height_m` this cycle: the
  /// legs debounced closed now are excluded until their switch reads open.
  void set_above_zone(bool above) noexcept;
  /// Disqualifies the legs of `mask` (leg k is bit k) for good: the leg sensor FDIR
  /// (LEG_SENSOR_FAULT) calls it, before the touchdown judgement of the same cycle, and a
  /// disqualified leg counts no more from that cycle on.
  void disqualify(std::uint32_t mask) noexcept;

  [[nodiscard]] std::uint32_t disqualified() const noexcept { return disqualified_; }
  /// Switches debounced closed (leg k is bit k), whether armed or qualified or not: what the
  /// leg sensor FDIR judges a stuck switch on.
  [[nodiscard]] std::uint32_t debounced() const noexcept { return debounced_; }
  /// Legs closed above the touchdown zone and not open since (set_above_zone()).
  [[nodiscard]] std::uint32_t excluded() const noexcept { return excluded_; }
  /// Legs that count as closed: debounced closed, qualified, not excluded, read open this
  /// flight.
  [[nodiscard]] std::uint32_t closed_mask() const noexcept {
    return debounced_ & armed_ & ~disqualified_ & ~excluded_;
  }
  [[nodiscard]] int closed() const noexcept;
  /// Legs neither disqualified nor excluded.
  [[nodiscard]] int qualified() const noexcept;
  /// Enough qualified legs remain for the legs to decide touchdown (`legs_required`).
  [[nodiscard]] bool in_use() const noexcept { return qualified() >= config_.legs_required; }
  /// At least `legs_required` legs closed (closed()).
  [[nodiscard]] bool down() const noexcept { return closed() >= config_.legs_required; }
 private:
  LegsConfig config_;
  int leg_count_ = 0;
  std::array<int, VehicleConfig::kMaxLegs> closed_cycles_{};
  std::uint32_t debounced_ = 0U;  ///< Switches closed for debounce_cycles.
  std::uint32_t armed_ = 0U;      ///< Legs whose switch has read open this flight.
  /// Never cleared, not even by start_flight(): a disqualified leg stays out until fsw restarts,
  /// so every later LAUNCH is refused SENSORS_NOT_READY 3 (docs/fdir.md section 3.8).
  std::uint32_t disqualified_ = 0U;
  std::uint32_t excluded_ = 0U;  ///< Closed above the touchdown zone, not open since.
};

/// What the touchdown was confirmed on.
enum class TouchdownBasis : std::uint8_t {
  kNone,
  kEstimateAndLegs,  ///< The stage-2 confirmation and a leg contact (kEstimateLegs).
  kStallAndLegs,     ///< The stalled-descent confirmation (F3) and the legs.
  kLegs,             ///< The legs, with the descent stopped and the estimate still high.
  kStall,            ///< The stalled descent alone: the legs unavailable or disagreeing.
};

/// The touchdown that cuts the engine (docs/fdir.md section 3.8).
///
/// Every engine cut needs two independent pieces of evidence. While the legs are in use
/// (LegSensors::in_use()), with the estimated base height below `[legs] stuck_closed_height_m`
/// (above it closed legs are the leg sensor FDIR's, STUCK_CLOSED), touchdown is one of:
/// * the estimate route: the stage-2 confirmation (TouchdownDetector: base height below
///   `touchdown.height_m` and |vz| below `touchdown.speed_mps` for `touchdown.confirm_cycles`)
///   and kEstimateLegs (1) closed leg;
/// * the routes that do not trust the estimate, with `legs_required` (2) closed legs:
///   - the stalled-descent confirmation (GroundStallDetector, F3);
///   - |vz| below `touchdown.speed_mps` for `touchdown.confirm_cycles` with the estimate above
///     its confirmation height. This raises TOUCHDOWN_DISAGREE.
///
/// When the estimate says down and no leg is closed for `touchdown_disagree_s`, TOUCHDOWN_DISAGREE
/// is raised and the descent goes on at the terminal sink rate, below an estimated zero if need
/// be, until a leg closes. The stalled-descent confirmation then stands in for the legs: a
/// descent stopped while the reference runs away below it, with the thrust below the weight, is
/// the ground (GroundStallDetector), not a leg switch. It stands in likewise when fewer than
/// `legs_required` qualified legs remain.
class TouchdownJudge {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  /// Closed legs the estimate route needs with the stage-2 confirmation: one, because a leg the
  /// estimate does not confirm never cuts, and a second switch need not close while the engine
  /// still carries the weight (docs/fdir.md section 3.8). A fixed rule, not a key.
  static constexpr int kEstimateLegs = 1;

  TouchdownJudge(const TouchdownConfig& touchdown, const LegsConfig& legs) noexcept
      : touchdown_(touchdown), legs_(legs) {}

  /// A new descent or mode: the timers restart. The disagreement stays latched until
  /// `start_flight()`.
  void reset() noexcept;
  /// A new flight: the disagreement is forgotten too.
  void start_flight() noexcept;

  /// One cycle. `descending` covers DESCENT, ABORT and TERMINAL_DESCENT (not after a hard
  /// impact); `estimate_down` is TouchdownDetector's answer, `stalled` GroundStallDetector's.
  /// Returns what the touchdown is confirmed on, kNone while it is not.
  TouchdownBasis update(bool descending, bool estimate_down, bool stalled, double height_m,
                        double vz_mps, const LegSensors& legs, double dt) noexcept;

  /// The estimate and the legs disagree (TOUCHDOWN_DISAGREE): the estimate said down for
  /// `touchdown_disagree_s` without a leg, or the legs confirmed above the estimate's
  /// confirmation height. Latched for the flight.
  [[nodiscard]] bool disagree() const noexcept { return disagree_; }
  /// The disagreement became true on the last update().
  [[nodiscard]] bool disagree_raised() const noexcept { return raised_; }

 private:
  TouchdownConfig touchdown_;
  LegsConfig legs_;
  int stopped_cycles_ = 0;     ///< Consecutive cycles with |vz| below touchdown.speed_mps.
  double estimate_only_s_ = 0.0;  ///< How long the estimate has said down without a leg.
  bool disagree_ = false;
  bool raised_ = false;
};

}  // namespace hoverslam
