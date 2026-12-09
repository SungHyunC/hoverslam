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
/// A replica's block (docs/fdir.md section 5.1): P_k = base + 120 + 10 k.
constexpr std::uint16_t kReplicaOffset = 120;
constexpr std::uint16_t kReplicaStride = 10;
constexpr std::uint16_t kReplicaRx = 0;
constexpr std::uint16_t kReplicaAnswers = 1;
constexpr std::uint16_t kReplicaDownlink = 2;
constexpr std::uint16_t kReplicaTest = 3;
constexpr std::uint16_t kReplicaChannels = 3;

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

UdpTransport::UdpTransport(int lockstep_fd, int second_fd, Link second_link,
                           std::uint16_t sim_port, std::uint16_t ground_port) noexcept
    : lockstep_fd_(lockstep_fd),
      uplink_fd_(second_fd),
      second_link_(second_link),
      sim_port_(sim_port),
      ground_port_(ground_port) {}

UdpTransport::~UdpTransport() {
  ::close(lockstep_fd_);
  if (uplink_fd_ >= 0) {
    ::close(uplink_fd_);
  }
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
  return std::make_unique<UdpTransport>(lockstep, uplink, Link::kUplink,
                                        static_cast<std::uint16_t>(port_base + kSimRxOffset),
                                        static_cast<std::uint16_t>(port_base + kGroundRxOffset));
}

std::unique_ptr<UdpTransport> UdpTransport::open_replica(std::uint16_t port_base,
                                                         std::uint8_t channel, bool test_port,
                                                         std::string& error) {
  if (channel >= kReplicaChannels ||
      port_base > 65535 - (kReplicaOffset + (kReplicaStride * kReplicaChannels))) {
    error = "replica channel or port base out of range";
    return nullptr;
  }
  const auto block =
      static_cast<std::uint16_t>(port_base + kReplicaOffset + (kReplicaStride * channel));
  const int rx = open_bound(static_cast<std::uint16_t>(block + kReplicaRx), error);
  if (rx < 0) {
    return nullptr;
  }
  int test = -1;
  if (test_port) {
    test = open_bound(static_cast<std::uint16_t>(block + kReplicaTest), error);
    if (test < 0) {
      ::close(rx);
      return nullptr;
    }
  }
  return std::make_unique<UdpTransport>(rx, test, Link::kTest,
                                        static_cast<std::uint16_t>(block + kReplicaAnswers),
                                        static_cast<std::uint16_t>(block + kReplicaDownlink));
}

std::optional<Datagram> UdpTransport::receive(std::span<std::uint8_t> buffer,
                                              std::chrono::microseconds timeout) {
  std::array<pollfd, 2> fds{};
  std::get<0>(fds) = pollfd{.fd = lockstep_fd_, .events = POLLIN, .revents = 0};
  std::get<1>(fds) = pollfd{.fd = uplink_fd_, .events = POLLIN, .revents = 0};
  const auto ms = std::chrono::ceil<std::chrono::milliseconds>(timeout).count();
  const nfds_t nfds = uplink_fd_ >= 0 ? fds.size() : 1U;
  const int ready = ::poll(fds.data(), nfds, static_cast<int>(ms));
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
    d.link = p.fd == lockstep_fd_ ? Link::kLockstep : second_link_;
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
  send(lockstep_fd_, sim_port_, packet);
}

void UdpTransport::send_to_ground(std::span<const std::uint8_t> packet) noexcept {
  send(uplink_fd_ >= 0 ? uplink_fd_ : lockstep_fd_, ground_port_, packet);
}

}  // namespace hoverslam
