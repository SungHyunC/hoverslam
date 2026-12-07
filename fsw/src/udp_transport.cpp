#include "hoverslam/udp_transport.hpp"

#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <system_error>
#include <utility>

#include "hoverslam/transport.hpp"
#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace hoverslam {
namespace {

/// Port offsets from --port-base (docs/icd.md, section 2).
constexpr std::uint16_t kLockstepRxOffset = 0;
constexpr std::uint16_t kSimRxOffset = 1;
constexpr std::uint16_t kGroundRxOffset = 100;
constexpr std::uint16_t kUplinkRxOffset = 101;

sockaddr_in loopback(std::uint16_t port) noexcept {
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_port = htons(port);
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  return addr;
}

/// Opens a UDP socket bound to 127.0.0.1:`port`. Returns -1 and sets `error` on failure.
int open_bound(std::uint16_t port, std::string& error) {
  const int fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
  if (fd < 0) {
    error = std::string("socket: ") + std::error_code(errno, std::generic_category()).message();
    return -1;
  }
  const sockaddr_in addr = loopback(port);
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): POSIX sockets API.
  if (::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
    error = "bind 127.0.0.1:" + std::to_string(port) + ": " +
            std::error_code(errno, std::generic_category()).message();
    ::close(fd);
    return -1;
  }
  return fd;
}

}  // namespace

UdpTransport::UdpTransport(int lockstep_fd, int uplink_fd, std::uint16_t port_base) noexcept
    : lockstep_fd_(lockstep_fd), uplink_fd_(uplink_fd), port_base_(port_base) {}

UdpTransport::~UdpTransport() {
  ::close(lockstep_fd_);
  ::close(uplink_fd_);
}

std::unique_ptr<UdpTransport> UdpTransport::open(std::uint16_t port_base, std::string& error) {
  if (port_base > 65535 - kUplinkRxOffset) {
    error = "port base too large";
    return nullptr;
  }
  const int lockstep = open_bound(static_cast<std::uint16_t>(port_base + kLockstepRxOffset), error);
  if (lockstep < 0) {
    return nullptr;
  }
  const int uplink = open_bound(static_cast<std::uint16_t>(port_base + kUplinkRxOffset), error);
  if (uplink < 0) {
    ::close(lockstep);
    return nullptr;
  }
  return std::make_unique<UdpTransport>(lockstep, uplink, port_base);
}

std::optional<Datagram> UdpTransport::receive(std::span<std::uint8_t> buffer,
                                              std::chrono::microseconds timeout) {
  std::array<pollfd, 2> fds{};
  std::get<0>(fds) = pollfd{.fd = lockstep_fd_, .events = POLLIN, .revents = 0};
  std::get<1>(fds) = pollfd{.fd = uplink_fd_, .events = POLLIN, .revents = 0};
  const auto ms = std::chrono::ceil<std::chrono::milliseconds>(timeout).count();
  const int ready = ::poll(fds.data(), fds.size(), static_cast<int>(ms));
  if (ready <= 0) {
    return std::nullopt;  // Timeout or EINTR: the caller re-evaluates its deadlines.
  }
  // The lockstep socket first: it gates the simulation.
  for (const pollfd& p : fds) {
    if ((static_cast<unsigned>(p.revents) & static_cast<unsigned>(POLLIN)) == 0U) {
      continue;
    }
    const ssize_t n = ::recv(p.fd, buffer.data(), buffer.size(), MSG_DONTWAIT | MSG_TRUNC);
    if (n < 0) {
      continue;
    }
    Datagram d;
    d.link = p.fd == lockstep_fd_ ? Link::kLockstep : Link::kUplink;
    // MSG_TRUNC reports the real length; an oversize datagram then fails the size check.
    d.size = static_cast<std::size_t>(n);
    return d;
  }
  return std::nullopt;
}

void UdpTransport::send(int fd, std::uint16_t port, std::span<const std::uint8_t> packet) noexcept {
  const sockaddr_in addr = loopback(port);
  const ssize_t n = ::sendto(fd, packet.data(), packet.size(), MSG_DONTWAIT,
                             // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast)
                             reinterpret_cast<const sockaddr*>(&addr), sizeof(addr));
  if (std::cmp_not_equal(n, packet.size())) {
    ++send_errors_;  // ECONNREFUSED when nobody listens is expected for telemetry.
  }
}

void UdpTransport::send_to_sim(std::span<const std::uint8_t> packet) noexcept {
  send(lockstep_fd_, static_cast<std::uint16_t>(port_base_ + kSimRxOffset), packet);
}

void UdpTransport::send_to_ground(std::span<const std::uint8_t> packet) noexcept {
  send(uplink_fd_, static_cast<std::uint16_t>(port_base_ + kGroundRxOffset), packet);
}

}  // namespace hoverslam
