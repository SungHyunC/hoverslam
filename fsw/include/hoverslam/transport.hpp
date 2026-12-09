#pragma once

// I/O seams of the executive: datagram transport and wall clock. The SIL build uses
// UdpTransport and SteadyClock; tests substitute in-memory fakes.

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace hoverslam {

/// Which socket a datagram arrived on.
enum class Link : std::uint8_t {
  kLockstep = 0,  ///< Port base+0: SimHello, SensorFrame, SimShutdown from the sim.
  kUplink = 1,    ///< Port base+101: Command from the ground station.
  kTest = 2,      ///< Replica test port P_k+3: ReplicaInjectFault (docs/fdir.md section 5.1).
};

struct Datagram {
  Link link = Link::kLockstep;
  std::size_t size = 0;
};

class Transport {
 public:
  Transport() = default;
  virtual ~Transport() = default;
  Transport(const Transport&) = delete;
  Transport& operator=(const Transport&) = delete;
  Transport(Transport&&) = delete;
  Transport& operator=(Transport&&) = delete;

  /// Waits up to `timeout` for one datagram on any link and copies it into `buffer`.
  /// Returns nullopt on timeout. Datagrams larger than `buffer` are truncated (and then
  /// fail decoding on size).
  [[nodiscard]] virtual std::optional<Datagram> receive(std::span<std::uint8_t> buffer,
                                                        std::chrono::microseconds timeout) = 0;
  /// Fire-and-forget sends; failures are counted by the implementation, never thrown.
  virtual void send_to_sim(std::span<const std::uint8_t> packet) noexcept = 0;
  virtual void send_to_ground(std::span<const std::uint8_t> packet) noexcept = 0;
};

class Clock {
 public:
  using time_point = std::chrono::steady_clock::time_point;
  using duration = std::chrono::steady_clock::duration;
  Clock() = default;
  virtual ~Clock() = default;
  Clock(const Clock&) = delete;
  Clock& operator=(const Clock&) = delete;
  Clock(Clock&&) = delete;
  Clock& operator=(Clock&&) = delete;

  [[nodiscard]] virtual time_point now() const noexcept = 0;
};

class SteadyClock final : public Clock {
 public:
  [[nodiscard]] time_point now() const noexcept override {
    return std::chrono::steady_clock::now();
  }
};

}  // namespace hoverslam
