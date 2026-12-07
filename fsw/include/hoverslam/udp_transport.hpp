#pragma once

// UDP/IPv4 loopback transport per docs/icd.md, section 2:
//   bind base+0   (lockstep from the sim)    send to base+1   (sim)
//   bind base+101 (uplink from the ground)   send to base+100 (ground)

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

  [[nodiscard]] std::optional<Datagram> receive(std::span<std::uint8_t> buffer,
                                                std::chrono::microseconds timeout) override;
  void send_to_sim(std::span<const std::uint8_t> packet) noexcept override;
  void send_to_ground(std::span<const std::uint8_t> packet) noexcept override;

  [[nodiscard]] std::uint64_t send_errors() const noexcept { return send_errors_; }

  /// Takes ownership of two bound sockets; use open().
  UdpTransport(int lockstep_fd, int uplink_fd, std::uint16_t port_base) noexcept;

 private:
  void send(int fd, std::uint16_t port, std::span<const std::uint8_t> packet) noexcept;

  int lockstep_fd_;
  int uplink_fd_;
  std::uint16_t port_base_;
  std::uint64_t send_errors_ = 0;
};

}  // namespace hoverslam
