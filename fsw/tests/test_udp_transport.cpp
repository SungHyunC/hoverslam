// Real loopback sockets: port layout of docs/icd.md section 2.

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>

#include <gtest/gtest.h>

#include "hoverslam/transport.hpp"
#include "hoverslam/udp_transport.hpp"
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

namespace hoverslam {
namespace {

using std::chrono::milliseconds;

/// A port base unlikely to collide between parallel test processes.
std::uint16_t test_port_base() {
  return static_cast<std::uint16_t>(20000 + ((::getpid() % 200) * 200));
}

sockaddr_in loopback(std::uint16_t port) {
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  return a;
}

/// A peer socket bound to `port` (plays the sim or the ground station).
struct Peer {
  int fd = -1;
  explicit Peer(std::uint16_t port) {
    fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    const sockaddr_in a = loopback(port);
    EXPECT_EQ(::bind(fd, reinterpret_cast<const sockaddr*>(&a), sizeof(a)), 0);
  }
  ~Peer() { ::close(fd); }
  Peer(const Peer&) = delete;
  Peer& operator=(const Peer&) = delete;
  void send(std::uint16_t port, const std::array<std::uint8_t, 4>& data) const {
    const sockaddr_in a = loopback(port);
    ASSERT_EQ(
        ::sendto(fd, data.data(), data.size(), 0, reinterpret_cast<const sockaddr*>(&a), sizeof(a)),
        4);
  }
  ssize_t recv(std::array<std::uint8_t, 64>& buf) const {
    timeval tv{1, 0};
    ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    return ::recv(fd, buf.data(), buf.size(), 0);
  }
};

TEST(UdpTransport, RoutesBothLinks) {
  const std::uint16_t base = test_port_base();
  std::string error;
  const std::unique_ptr<UdpTransport> t = UdpTransport::open(base, error);
  ASSERT_NE(t, nullptr) << error;
  const Peer sim(base + 1);
  const Peer ground(base + 100);

  std::array<std::uint8_t, 1024> buf{};
  EXPECT_FALSE(t->receive(buf, milliseconds(1)).has_value());  // quiet: times out

  sim.send(base, {1, 2, 3, 4});
  auto d = t->receive(buf, milliseconds(1000));
  ASSERT_TRUE(d.has_value());
  EXPECT_EQ(d->link, Link::kLockstep);
  EXPECT_EQ(d->size, 4U);
  EXPECT_EQ(buf[3], 4);

  ground.send(base + 101, {9, 8, 7, 6});
  d = t->receive(buf, milliseconds(1000));
  ASSERT_TRUE(d.has_value());
  EXPECT_EQ(d->link, Link::kUplink);
  EXPECT_EQ(buf[0], 9);

  const std::array<std::uint8_t, 3> out{5, 5, 5};
  t->send_to_sim(out);
  t->send_to_ground(out);
  std::array<std::uint8_t, 64> rx{};
  EXPECT_EQ(sim.recv(rx), 3);
  EXPECT_EQ(ground.recv(rx), 3);
  EXPECT_EQ(t->send_errors(), 0U);
}

TEST(UdpTransport, PortInUseIsAnError) {
  const std::uint16_t base = static_cast<std::uint16_t>(test_port_base() + 7);
  std::string error;
  const std::unique_ptr<UdpTransport> first = UdpTransport::open(base, error);
  ASSERT_NE(first, nullptr) << error;
  const std::unique_ptr<UdpTransport> second = UdpTransport::open(base, error);
  EXPECT_EQ(second, nullptr);
  EXPECT_NE(error.find("bind"), std::string::npos) << error;
  EXPECT_EQ(UdpTransport::open(65500, error), nullptr);
}

}  // namespace
}  // namespace hoverslam
