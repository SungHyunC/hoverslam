#pragma once

// Triplex replica mode (docs/fdir.md section 5). `hs-fsw --replica k` runs the same flight
// software as one of the voter's three channels:
//
//   state digest  FNV-1a 64 over a field-by-field serialisation of every registered state
//                 object (5.3), voted with the command; the registry below lists them
//   stamps        ground commands and the real-time PLAN_TAKE / PLAN_LATE decisions, applied
//                 at the start of their apply-tick cycle and acked (5.3, 5.6)
//   controls      the voter's isolation notices: CHANNEL_ISOLATED at the stamped tick (5.5)
//   self-halt     a non-finite command or digest-covered double: exit 8, nothing sent (5.5)
//   test port     ReplicaInjectFault: crash, hang or a bit flip in a state region (6.3)
//
// No heap allocation and no exceptions.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

#include "hoverslam/flight_computer.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/transport.hpp"

namespace hoverslam {

/// FNV-1a 64 over little-endian bytes (docs/fdir.md section 5.3).
class StateDigest {
 public:
  static constexpr std::uint64_t kOffsetBasis = 0xCBF29CE484222325ULL;
  static constexpr std::uint64_t kPrime = 0x100000001B3ULL;

  void byte(std::uint8_t b) noexcept {
    hash_ = (hash_ ^ b) * kPrime;
    ++size_;
  }
  /// An unsigned integer, little-endian.
  template <typename T>
  void le(T value) noexcept {
    for (std::size_t i = 0; i < sizeof(T); ++i) {
      byte(static_cast<std::uint8_t>(value >> (8U * i)));
    }
  }
  [[nodiscard]] std::uint64_t value() const noexcept { return hash_; }
  /// Bytes hashed.
  [[nodiscard]] std::size_t size() const noexcept { return size_; }

 private:
  std::uint64_t hash_ = kOffsetBasis;
  std::size_t size_ = 0;
};

/// Replica state outside the flight computer that the digest covers.
struct ReplicaState {
  std::uint32_t last_stamp_seq = 0;    ///< Highest CommandStamp applied.
  std::uint32_t last_control_seq = 0;  ///< Highest ReplicaControl applied.
  std::uint8_t isolated_mask = 0;      ///< Channels isolated so far.
  /// The executive's CCSDS sequence counts: hello ack, command, shutdown ack, state, health,
  /// event, plan.
  std::array<std::uint16_t, 7> seq_counts{};
};

/// The registered state objects, in registration order (docs/fdir.md section 5.3).
inline constexpr std::array<std::string_view, 13> kStateObjects = {
    "mode, timers and liftoff",
    "command handler",
    "fault monitor",
    "event queue and sequence counters",
    "measurement management",
    "leg sensors",
    "navigation filter",
    "backup estimator",
    "actuator-model dead reckoning",
    "controllers",
    "guidance",
    "touchdown detector and impact monitor",
    "propellant estimate",
};

/// Adds registered object `index` to `digest`.
void digest_object(std::size_t index, const FlightComputer& fc, const ReplicaState& replica,
                   StateDigest& digest) noexcept;
/// The digest of every registered object.
[[nodiscard]] std::uint64_t state_digest(const FlightComputer& fc,
                                         const ReplicaState& replica) noexcept;
/// Scalars of registered object `index` inside the flight computer (tests: the bit flips).
[[nodiscard]] std::size_t object_words(std::size_t index, FlightComputer& fc) noexcept;
/// Test only (the golden digest): sets every scalar of object `index` to a value fixed by its
/// byte offset in `fc`, and every message to its default.
void fill_object(std::size_t index, FlightComputer& fc) noexcept;
/// Flips bit `bit` (modulo its width) of scalar `word` of object `index`; false if out of range.
bool flip_object(std::size_t index, FlightComputer& fc, std::size_t word, unsigned bit) noexcept;
/// Every double and float the digest covers is finite (the self-halt check).
[[nodiscard]] bool state_finite(const FlightComputer& fc) noexcept;
/// Doubles of an injection region (ReplicaInjectFault, docs/fdir.md section 6.3, X3).
[[nodiscard]] std::size_t region_words(FlightComputer& fc, msgs::InjectRegion region) noexcept;
/// The word of the named field `field` in `region` (the X3 cases' targets: "x.p.x",
/// "p.0.0", "axis_x.p", "vertical.integral", "land_at.pad.x"); none for an unknown name.
[[nodiscard]] std::optional<std::size_t> region_word(FlightComputer& fc,
                                                     msgs::InjectRegion region,
                                                     std::string_view field) noexcept;
/// Flips bit `bit` of double `word` of `region`; false if out of range.
bool flip_region(FlightComputer& fc, msgs::InjectRegion region, std::uint32_t word,
                 std::uint8_t bit) noexcept;

/// The replica's side of the voter protocol.
class ReplicaLink {
 public:
  /// What the test port asks of this cycle.
  enum class Action : std::uint8_t { kNone, kCrash, kHang };
  static constexpr std::size_t kMaxHeld = 16;
  static constexpr std::size_t kMaxInjects = 4;
  static constexpr std::size_t kMaxCommandBytes = 64;  ///< CommandStamp.command_bytes.

  explicit ReplicaLink(std::uint8_t channel) noexcept : channel_(channel) {}

  [[nodiscard]] std::uint8_t channel() const noexcept { return channel_; }

  /// Handles a CommandStamp or ReplicaControl (lockstep link) or a ReplicaInjectFault (test
  /// link), acking stamps and controls to the voter. False if the datagram is none of them.
  bool handle(Link link, std::span<const std::uint8_t> datagram, Transport& transport,
              std::uint64_t tick, std::uint64_t met_us) noexcept;

  /// Start of the cycle of `tick`, before the step: applies the stamps and controls due, sets
  /// the handoff rule (as fast as possible: wait; real time: the stamped decision, late
  /// without one) and the injections due.
  [[nodiscard]] Action begin_cycle(std::uint64_t tick, FlightComputer& fc, bool realtime) noexcept;
  /// Ground commands stamped for this cycle, as uplink datagrams (valid until the next
  /// begin_cycle).
  [[nodiscard]] std::size_t due_commands() const noexcept { return due_count_; }
  [[nodiscard]] std::span<const std::uint8_t> due_command(std::size_t i) const noexcept;

  /// After the step: the self-halt check, then the ReplicaStatus for this cycle (status()).
  /// False: halt (exit code 8) and send nothing.
  [[nodiscard]] bool end_cycle(const msgs::ActuatorCommand& command, const FlightComputer& fc,
                               const msgs::PacketMeta& meta, std::uint32_t divider,
                               std::uint32_t exec_time_us, std::uint32_t planner_wait_us,
                               std::uint32_t overruns,
                               const std::array<std::uint16_t, 7>& seq_counts) noexcept;
  /// The encoded ReplicaStatus of the last cycle (re-sent with a duplicate frame).
  [[nodiscard]] std::span<const std::uint8_t> status() const noexcept { return status_; }
  [[nodiscard]] const ReplicaState& state() const noexcept { return state_; }
  /// The last digest sent.
  [[nodiscard]] std::uint64_t last_digest() const noexcept { return last_digest_; }

 private:
  struct Stamp {
    bool used = false;
    msgs::CommandStamp msg;
  };
  struct Control {
    bool used = false;
    msgs::ReplicaControl msg;
  };
  struct Inject {
    bool used = false;
    msgs::ReplicaInjectFault msg;
  };

  void on_stamp(std::span<const std::uint8_t> datagram, Transport& transport, std::uint64_t tick,
                std::uint64_t met_us) noexcept;
  void on_control(std::span<const std::uint8_t> datagram, Transport& transport,
                  std::uint64_t tick, std::uint64_t met_us) noexcept;
  void on_inject(std::span<const std::uint8_t> datagram) noexcept;
  [[nodiscard]] static msgs::PacketMeta meta(std::uint16_t& counter, std::uint64_t tick,
                                             std::uint64_t met_us) noexcept;

  std::uint8_t channel_;
  ReplicaState state_;
  std::array<Stamp, kMaxHeld> stamps_{};
  std::array<Control, kMaxHeld> controls_{};
  std::array<Inject, kMaxInjects> injects_{};
  std::uint32_t last_inject_seq_ = 0;
  std::array<std::array<std::uint8_t, kMaxCommandBytes>, kMaxHeld> due_{};
  std::array<std::size_t, kMaxHeld> due_length_{};
  std::size_t due_count_ = 0;
  msgs::ReplicaStatus::Buffer status_{};
  std::uint64_t last_digest_ = 0;
  std::uint16_t seq_status_ = 0;
  std::uint16_t seq_stamp_ack_ = 0;
  std::uint16_t seq_control_ack_ = 0;
};

}  // namespace hoverslam
