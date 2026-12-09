#pragma once

// UDP/IPv4 loopback transport per docs/icd.md, section 2:
//   bind base+0   (lockstep from the sim)    send to base+1   (sim)
//   bind base+101 (uplink from the ground)   send to base+100 (ground)
// A triplex replica k (docs/fdir.md section 5.1), with P_k = base + 120 + 10 k:
//   bind P_k+0 (frames, stamps, controls)    send to P_k+1 (the voter's answer port)
//   bind P_k+3 (test port, --test-port only) send to P_k+2 (the voter's downlink port)

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>

#include "hoverslam/transport.hpp"

namespace hoverslam {

class UdpTransport final : public Transport {
 public:
  ~UdpTransport() override;
  UdpTransport(const UdpTransport&) = delete;
  UdpTransport& operator=(const UdpTransport&) = delete;
  UdpTransport(UdpTransport&&) = delete;
  UdpTransport& operator=(UdpTransport&&) = delete;

  /// Opens and binds both sockets on 127.0.0.1. Returns nullptr and sets `error` on failure.
  [[nodiscard]] static std::unique_ptr<UdpTransport> open(std::uint16_t port_base,
                                                          std::string& error);
  /// Replica `channel`'s ports; the test port only with `test_port`.
  [[nodiscard]] static std::unique_ptr<UdpTransport> open_replica(std::uint16_t port_base,
                                                                  std::uint8_t channel,
                                                                  bool test_port,
                                                                  std::string& error);

  [[nodiscard]] std::optional<Datagram> receive(std::span<std::uint8_t> buffer,
                                                std::chrono::microseconds timeout) override;
  void send_to_sim(std::span<const std::uint8_t> packet) noexcept override;
  void send_to_ground(std::span<const std::uint8_t> packet) noexcept override;

  [[nodiscard]] std::uint64_t send_errors() const noexcept { return send_errors_; }

  /// Takes ownership of the bound sockets (`second_fd` may be -1); use open().
  UdpTransport(int lockstep_fd, int second_fd, Link second_link, std::uint16_t sim_port,
               std::uint16_t ground_port) noexcept;

 private:
  void send(int fd, std::uint16_t port, std::span<const std::uint8_t> packet) noexcept;

  int lockstep_fd_;
  int uplink_fd_;  ///< The uplink, or a replica's test port; -1 if none.
  Link second_link_;
  std::uint16_t sim_port_;
  std::uint16_t ground_port_;
  std::uint64_t send_errors_ = 0;
};

}  // namespace hoverslam
