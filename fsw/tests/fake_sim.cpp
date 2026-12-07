// hs-fsw-fake-sim: a stand-in for hs-sim for fsw-only end-to-end runs. It flies the test
// plant (tests/support/plant.hpp) against a real hs-fsw process over loopback UDP using the
// lockstep protocol of docs/icd.md section 6: handshake, SensorFrame/ActuatorCommand with
// retransmission, SimShutdown. Prints the flight result and fsw's reported statistics.
//
//   hs-fsw --sequence config/sequences/hover_demo.toml --port-base 47100 &
//   hs-fsw-fake-sim --port-base 47100 [--vehicle config/vehicle.toml] [--noise] [--seed N]
//
// Exit 0 when the vehicle landed softly and fsw acknowledged the shutdown.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "hoverslam/config.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "support/plant.hpp"
#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace {

using hoverslam::VehicleConfig;
using namespace hoverslam;  // NOLINT(google-build-using-namespace): test tool
using Clock = std::chrono::steady_clock;

class Link {
 public:
  explicit Link(std::uint16_t base) : base_(base) {
    fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    const sockaddr_in a = addr(static_cast<std::uint16_t>(base + 1));
    if (::bind(fd_, reinterpret_cast<const sockaddr*>(&a), sizeof(a)) != 0) {
      std::perror("fake-sim: bind");
      std::exit(1);
    }
  }
  ~Link() { ::close(fd_); }
  Link(const Link&) = delete;
  Link& operator=(const Link&) = delete;

  void send(std::span<const std::uint8_t> bytes) const {
    const sockaddr_in a = addr(base_);
    (void)::sendto(fd_, bytes.data(), bytes.size(), 0, reinterpret_cast<const sockaddr*>(&a),
                   sizeof(a));
  }
  /// Receives one datagram within `timeout`; returns its size or nullopt.
  std::optional<std::size_t> recv(std::span<std::uint8_t> buf,
                                  std::chrono::microseconds timeout) const {
    pollfd p{fd_, POLLIN, 0};
    const int ms = static_cast<int>(std::max<std::int64_t>(0, (timeout.count() + 999) / 1000));
    if (::poll(&p, 1, ms) <= 0) {
      return std::nullopt;
    }
    const ssize_t n = ::recv(fd_, buf.data(), buf.size(), 0);
    return n < 0 ? std::nullopt : std::optional<std::size_t>(static_cast<std::size_t>(n));
  }

 private:
  static sockaddr_in addr(std::uint16_t port) {
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(port);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    return a;
  }
  int fd_;
  std::uint16_t base_;
};

double percentile(std::vector<double> v, double p) {
  if (v.empty()) {
    return 0.0;
  }
  std::sort(v.begin(), v.end());
  return v[static_cast<std::size_t>(p * static_cast<double>(v.size() - 1))];
}

}  // namespace

int main(int argc, char** argv) {
  std::uint16_t base = 47100;
  std::string vehicle_path = "config/vehicle.toml";
  testing::PlantOptions options;
  double max_s = 120.0;
  double target_m = 20.0;
  const std::vector<std::string_view> args(argv + 1, argv + argc);
  for (std::size_t i = 0; i < args.size(); ++i) {
    const bool more = i + 1 < args.size();
    if (args[i] == "--port-base" && more) {
      base = static_cast<std::uint16_t>(std::stoi(std::string(args[++i])));
    } else if (args[i] == "--vehicle" && more) {
      vehicle_path = std::string(args[++i]);
    } else if (args[i] == "--noise") {
      options.noise = true;
    } else if (args[i] == "--seed" && more) {
      options.seed = std::stoull(std::string(args[++i]));
    } else if (args[i] == "--duration" && more) {
      max_s = std::stod(std::string(args[++i]));
    } else if (args[i] == "--target" && more) {
      target_m = std::stod(std::string(args[++i]));
    } else {
      std::fprintf(stderr,
                   "usage: hs-fsw-fake-sim [--port-base N] [--vehicle PATH] [--noise] "
                   "[--seed N] [--duration S] [--target M]\n");
      return 2;
    }
  }
  VehicleConfig vehicle;
  if (const auto error = load_vehicle_config(vehicle_path, vehicle); error.has_value()) {
    std::fprintf(stderr, "fake-sim: %s\n", error->c_str());
    return 2;
  }

  const Link link(base);
  std::array<std::uint8_t, msgs::kMaxDatagramSize> rx{};

  // --- Handshake: SimHello every 100 ms until FswHelloAck(OK). ---
  msgs::SimHello hello{};
  hello.protocol_version = msgs::kProtocolVersion;
  hello.schema_hash = msgs::kSchemaHash;
  hello.physics_rate_hz = testing::Plant::kPhysicsRateHz;
  hello.fsw_rate_divider = testing::Plant::kDivider;
  hello.pacing = msgs::PacingMode::kAsFastAsPossible;
  hello.seed = options.seed;
  std::uint16_t hello_seq = 0;
  bool ok = false;
  for (int attempt = 0; attempt < 100 && !ok; ++attempt) {
    msgs::PacketMeta meta{};
    meta.seq_count = hello_seq++;
    link.send(msgs::encode(hello, meta));
    const auto deadline = Clock::now() + std::chrono::milliseconds(100);
    while (Clock::now() < deadline && !ok) {
      const auto n = link.recv(
          rx, std::chrono::duration_cast<std::chrono::microseconds>(deadline - Clock::now()));
      msgs::FswHelloAck ack{};
      msgs::PacketMeta m{};
      if (n.has_value() && msgs::decode(std::span<const std::uint8_t>(rx).first(*n), ack, m) ==
                               msgs::DecodeError::kOk) {
        if (ack.status != msgs::HandshakeStatus::kOk) {
          std::fprintf(stderr, "fake-sim: handshake refused (%s)\n",
                       std::string(msgs::to_string(ack.status)).c_str());
          return 5;
        }
        ok = true;
      }
    }
  }
  if (!ok) {
    std::fprintf(stderr, "fake-sim: no FswHelloAck\n");
    return 3;
  }

  // --- Lockstep. ---
  testing::Plant plant(vehicle, options);
  std::uint16_t frame_seq = 0;
  std::vector<double> rtt_us;
  rtt_us.reserve(static_cast<std::size_t>(max_s * 100.0) + 1);
  double hover_sq = 0.0;
  double hover_max = 0.0;
  int hover_n = 0;
  msgs::FlightMode mode = msgs::FlightMode::kBoot;
  double landed_at = -1.0;
  std::uint64_t retransmits = 0;
  const auto run_start = Clock::now();
  while (plant.time_s() < max_s) {
    const msgs::PacketMeta meta{frame_seq++, plant.tick(), plant.tick() * 1000U};
    const auto frame = msgs::encode(plant.sense(), meta);
    std::optional<msgs::ActuatorCommand> cmd;
    const auto t0 = Clock::now();
    for (int attempt = 0; attempt <= 5 && !cmd.has_value(); ++attempt) {
      if (attempt > 0) {
        ++retransmits;
      }
      link.send(frame);  // retransmissions reuse the bytes and the sequence count
      const auto deadline = Clock::now() + std::chrono::milliseconds(20);
      while (Clock::now() < deadline) {
        const auto n = link.recv(
            rx, std::chrono::duration_cast<std::chrono::microseconds>(deadline - Clock::now()));
        msgs::ActuatorCommand c{};
        msgs::PacketMeta m{};
        if (n.has_value() &&
            msgs::decode(std::span<const std::uint8_t>(rx).first(*n), c, m) ==
                msgs::DecodeError::kOk &&
            m.tick == meta.tick) {
          cmd = c;
          break;
        }
      }
    }
    if (!cmd.has_value()) {
      std::fprintf(stderr, "fake-sim: fsw timeout at tick %llu\n",
                   static_cast<unsigned long long>(meta.tick));
      return 4;
    }
    rtt_us.push_back(std::chrono::duration<double, std::micro>(Clock::now() - t0).count());
    mode = cmd->mode;
    if (mode == msgs::FlightMode::kHover) {
      const double e = plant.base_height() - target_m;
      hover_sq += e * e;
      hover_max = std::max(hover_max, std::abs(e));
      ++hover_n;
    }
    if (mode == msgs::FlightMode::kLanded && landed_at < 0.0) {
      landed_at = plant.time_s();
    }
    if (landed_at >= 0.0 && plant.time_s() > landed_at + 2.0) {
      break;  // landed and settled for 2 s, as hs-sim ends a run
    }
    plant.advance(*cmd);
  }
  const double wall_s = std::chrono::duration<double>(Clock::now() - run_start).count();

  // --- Shutdown: SimShutdown every 100 ms (max 10) until FswShutdownAck. ---
  msgs::SimShutdown shutdown{};
  shutdown.reason = msgs::ShutdownReason::kComplete;
  shutdown.final_tick = plant.tick();
  std::optional<msgs::FswShutdownAck> ack;
  for (int attempt = 0; attempt < 10 && !ack.has_value(); ++attempt) {
    const msgs::PacketMeta meta{static_cast<std::uint16_t>(attempt), plant.tick(),
                                plant.tick() * 1000U};
    link.send(msgs::encode(shutdown, meta));
    const auto deadline = Clock::now() + std::chrono::milliseconds(100);
    while (Clock::now() < deadline && !ack.has_value()) {
      const auto n = link.recv(
          rx, std::chrono::duration_cast<std::chrono::microseconds>(deadline - Clock::now()));
      msgs::FswShutdownAck a{};
      msgs::PacketMeta m{};
      if (n.has_value() && msgs::decode(std::span<const std::uint8_t>(rx).first(*n), a, m) ==
                               msgs::DecodeError::kOk) {
        ack = a;
      }
    }
  }

  const bool soft = plant.touched_down() &&
                    plant.touchdown_speed() < vehicle.max_touchdown_speed_mps &&
                    plant.touchdown_lateral() < vehicle.max_touchdown_lateral_mps;
  std::printf("fake-sim: %zu frames in %.2f s wall (%.0fx real time), %llu retransmits\n",
              rtt_us.size(), wall_s, plant.time_s() / wall_s,
              static_cast<unsigned long long>(retransmits));
  std::printf("fake-sim: lockstep round trip p50 %.1f us, p99 %.1f us, max %.1f us\n",
              percentile(rtt_us, 0.5), percentile(rtt_us, 0.99), percentile(rtt_us, 1.0));
  std::printf("fake-sim: hover %.1f s at %.1f m: altitude error rms %.3f m, max %.3f m\n",
              hover_n * 0.01, target_m, hover_n > 0 ? std::sqrt(hover_sq / hover_n) : 0.0,
              hover_max);
  std::printf(
      "fake-sim: touchdown %.3f m/s vertical, %.3f m/s lateral, %.2f m from pad, "
      "final mode %s\n",
      plant.touchdown_speed(), plant.touchdown_lateral(),
      std::hypot(plant.position().x, plant.position().y),
      std::string(msgs::to_string(mode)).c_str());
  if (ack.has_value()) {
    std::printf("fake-sim: fsw reports %llu cycles, exec max %u us, %u overruns\n",
                static_cast<unsigned long long>(ack->cycles_completed), ack->exec_time_max_us,
                ack->overruns);
  } else {
    std::fprintf(stderr, "fake-sim: no FswShutdownAck\n");
  }
  return soft && ack.has_value() ? 0 : 6;
}
