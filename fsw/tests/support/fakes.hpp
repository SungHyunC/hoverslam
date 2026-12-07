#pragma once

// In-memory Transport and Clock for executive tests. Fixed storage only, so they can run
// inside the allocation-counting test.

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/transport.hpp"

namespace hoverslam::testing {

class FakeClock final : public Clock {
 public:
  [[nodiscard]] time_point now() const noexcept override { return now_; }
  void advance(std::chrono::microseconds d) noexcept { now_ += d; }

 private:
  time_point now_{};
};

enum class Dest : std::uint8_t { kSim, kGround };

struct Packet {
  Dest dest = Dest::kSim;
  std::size_t size = 0;
  std::array<std::uint8_t, msgs::kMaxDatagramSize> bytes{};
  [[nodiscard]] std::span<const std::uint8_t> view() const noexcept {
    return std::span<const std::uint8_t>(bytes).first(size);
  }
  [[nodiscard]] std::uint16_t apid() const noexcept { return msgs::peek_apid(view()).value_or(0); }
};

class FakeTransport final : public Transport {
 public:
  static constexpr std::size_t kInbox = 16;
  static constexpr std::size_t kOutbox = 256;

  explicit FakeTransport(FakeClock& clock) noexcept : clock_(&clock) {}

  /// Queues a datagram to be returned by receive().
  void inject(Link link, std::span<const std::uint8_t> bytes) noexcept {
    In& slot = element(inbox_, (in_head_ + in_count_) % kInbox);
    slot.link = link;
    slot.size = std::min(bytes.size(), slot.bytes.size());
    std::copy_n(bytes.begin(), slot.size, slot.bytes.begin());
    ++in_count_;
  }
  template <typename Msg>
  void inject_msg(Link link, const Msg& msg, const msgs::PacketMeta& meta) noexcept {
    const typename Msg::Buffer buf = msgs::encode(msg, meta);
    inject(link, buf);
  }

  [[nodiscard]] std::optional<Datagram> receive(std::span<std::uint8_t> buffer,
                                                std::chrono::microseconds timeout) override {
    if (in_count_ == 0) {
      clock_->advance(timeout);  // Nothing arrives: the wait times out.
      return std::nullopt;
    }
    const In& slot = element(inbox_, in_head_);
    in_head_ = (in_head_ + 1) % kInbox;
    --in_count_;
    std::copy_n(slot.bytes.begin(), std::min(slot.size, buffer.size()), buffer.begin());
    return Datagram{slot.link, slot.size};
  }

  void send_to_sim(std::span<const std::uint8_t> packet) noexcept override {
    record(Dest::kSim, packet);
  }
  void send_to_ground(std::span<const std::uint8_t> packet) noexcept override {
    record(Dest::kGround, packet);
  }

  [[nodiscard]] std::size_t sent() const noexcept { return sent_; }
  /// The i-th packet sent since the last clear (a ring: only the last kOutbox are kept).
  [[nodiscard]] const Packet& packet(std::size_t i) const noexcept {
    return element(outbox_, i % kOutbox);
  }
  [[nodiscard]] std::size_t count(std::uint16_t apid) const noexcept {
    std::size_t n = 0;
    for (std::size_t i = sent_ - std::min(sent_, kOutbox); i < sent_; ++i) {
      n += packet(i).apid() == apid ? 1U : 0U;
    }
    return n;
  }
  /// Decodes the last sent packet of type Msg, if any.
  template <typename Msg>
  [[nodiscard]] std::optional<Msg> last(msgs::PacketMeta* meta = nullptr) const noexcept {
    for (std::size_t i = sent_; i > sent_ - std::min(sent_, kOutbox); --i) {
      const Packet& p = packet(i - 1);
      if (p.apid() == Msg::kApid) {
        Msg m{};
        msgs::PacketMeta pm{};
        if (msgs::decode(p.view(), m, pm) == msgs::DecodeError::kOk) {
          if (meta != nullptr) {
            *meta = pm;
          }
          return m;
        }
      }
    }
    return std::nullopt;
  }
  void clear() noexcept { sent_ = 0; }

 private:
  struct In {
    Link link = Link::kLockstep;
    std::size_t size = 0;
    std::array<std::uint8_t, msgs::kMaxDatagramSize> bytes{};
  };
  void record(Dest dest, std::span<const std::uint8_t> bytes) noexcept {
    Packet& p = element(outbox_, sent_ % kOutbox);
    p.dest = dest;
    p.size = std::min(bytes.size(), p.bytes.size());
    std::copy_n(bytes.begin(), p.size, p.bytes.begin());
    ++sent_;
  }

  FakeClock* clock_;
  std::array<In, kInbox> inbox_{};
  std::size_t in_head_ = 0;
  std::size_t in_count_ = 0;
  std::array<Packet, kOutbox> outbox_{};
  std::size_t sent_ = 0;
};

inline msgs::SimHello good_hello() {
  msgs::SimHello h{};
  h.protocol_version = msgs::kProtocolVersion;
  h.schema_hash = msgs::kSchemaHash;
  h.physics_rate_hz = 1000;
  h.fsw_rate_divider = 10;
  h.pacing = msgs::PacingMode::kAsFastAsPossible;
  h.seed = 1;
  h.start_tick = 0;
  return h;
}

}  // namespace hoverslam::testing
