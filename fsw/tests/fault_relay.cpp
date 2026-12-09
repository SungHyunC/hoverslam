// hs-fsw-fault-relay: sensor-fault injection for SIL runs. It sits between hs-sim and hs-fsw on
// the lockstep link (docs/icd.md sections 2 and 6) and forwards every packet unchanged except
// the SensorFrames inside a fault window, where it
//
//   * adds a receiver position offset to every GNSS fix measured in the window, and/or
//   * adds a range offset to every altimeter sample taken in it, or
//   * drops every GNSS fix measured in it (--gnss-outage: the frames carry no valid fix).
//
// The window opens a given time after fsw first enters HOVER (the mode of its ActuatorCommands),
// or another mode with --after-mode (DIVERT, TERMINAL_DESCENT, DESCENT, ABORT, ...), and lasts
// a given time, or for the rest of the run. With --below-range-m it opens no earlier than
// the first altimeter sample after that time whose range reads below the given value (a fault
// near the ground on the way down; the altimeters are on the base, so the range is about the
// base height). With --ramp-s the offsets grow linearly from
// zero over that time after the window opens (a drifting receiver), then stay at their full
// value. The relay also receives fsw's telemetry (the
// ground port of fsw's port base; no ground station runs in SIL) and writes the events and the
// last TelemetryState to a JSON file when the run ends. With --record it also writes every
// SensorFrame it passed to fsw, once per tick, as sensor-log records (docs/nav.md section
// 10.1, without the 64-byte header: hs-sim's log of the same run has it), because hs-sim
// records the frames before the relay changes them. With --telemetry-forward it also passes
// every telemetry datagram on, unchanged, to that loopback port, so a campaign runner
// (tools/sil/montecarlo.py) still sees fsw's whole event and state stream.
// fsw/tests/sil_faults.py and tools/sil/montecarlo.py drive it.
//
//   hs-fsw --port-base B ... &
//   hs-fsw-fault-relay --sim-port-base A --fsw-port-base B --gnss-offset 15,0,8
//       [--altimeter-offset 8] [--ramp-s 20] [--gnss-outage] [--after-hover-s 2]
//       [--after-mode DIVERT] [--below-range-m 0.8]
//       [--duration-s 3] [--out relay.json] [--telemetry-forward PORT] &
//   hs-sim --port-base A ...

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/sensor_units.hpp"
#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace {

using namespace hoverslam;  // NOLINT(google-build-using-namespace): test tool
using Clock = std::chrono::steady_clock;

constexpr std::uint16_t kLockstepRx = 0;  // bound by fsw: SensorFrame from the sim
constexpr std::uint16_t kSimRx = 1;       // bound by the sim: ActuatorCommand from fsw
constexpr std::uint16_t kGroundRx = 100;  // bound by the ground: telemetry from fsw

sockaddr_in loopback(std::uint16_t port) {
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  return a;
}

int bound_socket(std::uint16_t port) {
  const int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  const sockaddr_in a = loopback(port);
  if (fd < 0 || ::bind(fd, reinterpret_cast<const sockaddr*>(&a), sizeof(a)) != 0) {
    std::fprintf(stderr, "fault-relay: bind 127.0.0.1:%u failed\n", static_cast<unsigned>(port));
    std::exit(1);
  }
  return fd;
}

void send_to(int fd, std::uint16_t port, std::span<const std::uint8_t> bytes) {
  const sockaddr_in a = loopback(port);
  (void)::sendto(fd, bytes.data(), bytes.size(), 0, reinterpret_cast<const sockaddr*>(&a),
                 sizeof(a));
}

struct Options {
  std::uint16_t sim_base = 47100;
  std::uint16_t fsw_base = 48100;
  std::array<double, 3> gnss_offset{};
  double altimeter_offset = 0.0;
  double ramp_s = 0.0;       ///< The offsets reach their full value this long after the start.
  bool gnss_outage = false;  ///< Drop the GNSS fixes measured in the window.
  double after_hover_s = 2.0;  ///< The window opens this long after the trigger mode's entry.
  msgs::FlightMode after_mode = msgs::FlightMode::kHover;  ///< The trigger (--after-mode).
  double below_range_m = std::numeric_limits<double>::quiet_NaN();  ///< NaN: no range onset.
  double duration_s = std::numeric_limits<double>::infinity();
  std::string out;
  std::string record;
  std::uint16_t telemetry_forward = 0;  ///< 0: telemetry is not passed on.
  double start_timeout_s = 60.0;
  double idle_timeout_s = 20.0;
};

bool parse_vec3(std::string_view text, std::array<double, 3>& out) {
  std::string s(text);
  for (char& c : s) {
    if (c == ',') {
      c = ' ';
    }
  }
  return std::sscanf(s.c_str(), "%lf %lf %lf", &out[0], &out[1], &out[2]) == 3;
}

struct EventRecord {
  double met_s;
  msgs::TelemetryEvent event;
};

class Relay {
 public:
  explicit Relay(const Options& o)
      : o_(o),
        from_sim_(bound_socket(static_cast<std::uint16_t>(o.sim_base + kLockstepRx))),
        from_fsw_(bound_socket(static_cast<std::uint16_t>(o.fsw_base + kSimRx))),
        telemetry_(bound_socket(static_cast<std::uint16_t>(o.fsw_base + kGroundRx))) {
    if (!o.record.empty()) {
      record_ = std::fopen(o.record.c_str(), "wb");
      if (record_ == nullptr) {
        std::fprintf(stderr, "fault-relay: cannot write %s\n", o.record.c_str());
        std::exit(1);
      }
    }
  }
  ~Relay() {
    ::close(from_sim_);
    ::close(from_fsw_);
    ::close(telemetry_);
    if (record_ != nullptr) {
      std::fclose(record_);
    }
  }
  Relay(const Relay&) = delete;
  Relay& operator=(const Relay&) = delete;

  /// Relays until fsw acknowledges the shutdown or the link goes quiet. Returns the exit code.
  int run() {
    std::array<pollfd, 3> fds{{{from_sim_, POLLIN, 0}, {from_fsw_, POLLIN, 0}, {telemetry_, POLLIN, 0}}};
    std::array<std::uint8_t, msgs::kMaxDatagramSize> buf{};
    Clock::time_point last_rx = Clock::now();
    std::optional<Clock::time_point> done_at;
    bool started = false;
    while (true) {
      const Clock::time_point now = Clock::now();
      if (done_at.has_value() && now - *done_at > std::chrono::milliseconds(500)) {
        return 0;  // the last telemetry is in
      }
      const double quiet_s = std::chrono::duration<double>(now - last_rx).count();
      if (quiet_s > (started ? o_.idle_timeout_s : o_.start_timeout_s)) {
        std::fprintf(stderr, "fault-relay: no traffic for %.0f s, stopping\n", quiet_s);
        return started ? 0 : 1;
      }
      for (pollfd& p : fds) {
        p.revents = 0;
      }
      if (::poll(fds.data(), fds.size(), 50) <= 0) {
        continue;
      }
      for (std::size_t i = 0; i < fds.size(); ++i) {
        if ((fds[i].revents & POLLIN) == 0) {
          continue;
        }
        const ssize_t n = ::recv(fds[i].fd, buf.data(), buf.size(), 0);
        if (n <= 0) {
          continue;
        }
        last_rx = Clock::now();
        started = true;
        const std::span<std::uint8_t> packet(buf.data(), static_cast<std::size_t>(n));
        if (i == 0) {
          from_sim(packet);
        } else if (i == 1) {
          if (from_fsw(packet)) {
            done_at = Clock::now();
          }
        } else {
          telemetry(packet);
        }
      }
    }
  }

  void write_result() const {
    FILE* f = o_.out.empty() ? stdout : std::fopen(o_.out.c_str(), "w");
    if (f == nullptr) {
      std::fprintf(stderr, "fault-relay: cannot write %s\n", o_.out.c_str());
      return;
    }
    const auto num = [](double v) { return std::isfinite(v) ? std::to_string(v) : std::string("null"); };
    std::fprintf(f, "{\n  \"gnss_offset_m\": [%g, %g, %g],\n  \"altimeter_offset_m\": %g,\n",
                 o_.gnss_offset[0], o_.gnss_offset[1], o_.gnss_offset[2], o_.altimeter_offset);
    std::fprintf(f, "  \"ramp_s\": %g,\n  \"gnss_outage\": %s,\n", o_.ramp_s,
                 o_.gnss_outage ? "true" : "false");
    std::fprintf(f, "  \"after_hover_s\": %g,\n  \"duration_s\": %s,\n", o_.after_hover_s,
                 num(o_.duration_s).c_str());
    std::fprintf(f, "  \"below_range_m\": %s,\n", num(o_.below_range_m).c_str());
    std::fprintf(f, "  \"after_mode\": \"%s\",\n  \"after_mode_entry_met_s\": %s,\n",
                 std::string(msgs::to_string(o_.after_mode)).c_str(),
                 trigger_us_ ? num(static_cast<double>(*trigger_us_) * 1e-6).c_str() : "null");
    std::fprintf(f, "  \"hover_entry_met_s\": %s,\n  \"fault_start_met_s\": %s,\n",
                 hover_us_ ? num(static_cast<double>(*hover_us_) * 1e-6).c_str() : "null",
                 started() ? num(start_s()).c_str() : "null");
    std::fprintf(f, "  \"fault_end_met_s\": %s,\n",
                 started() ? num(start_s() + o_.duration_s).c_str() : "null");
    std::fprintf(f, "  \"frames\": %llu,\n  \"fixes_modified\": %llu,\n  \"fixes_dropped\": %llu,\n",
                 static_cast<unsigned long long>(frames_), static_cast<unsigned long long>(fixes_modified_),
                 static_cast<unsigned long long>(fixes_dropped_));
    std::fprintf(f, "  \"altimeter_modified\": %llu,\n",
                 static_cast<unsigned long long>(altimeter_modified_));
    if (last_state_.has_value()) {
      const msgs::TelemetryState& s = *last_state_;
      std::fprintf(f,
                   "  \"final\": {\"mode\": \"%s\", \"nav_status\": \"%s\", \"nav_resets\": %u, "
                   "\"fault_mask\": %u},\n",
                   std::string(msgs::to_string(s.mode)).c_str(),
                   std::string(msgs::to_string(s.nav_status)).c_str(), s.nav_resets,
                   static_cast<unsigned>(s.active_faults));
    }
    std::fprintf(f, "  \"events\": [");
    for (std::size_t i = 0; i < events_.size(); ++i) {
      const msgs::TelemetryEvent& e = events_[i].event;
      std::fprintf(f,
                   "%s\n    {\"met_s\": %.3f, \"kind\": \"%s\", \"fault\": \"%s\", \"code\": \"%s\", "
                   "\"mode_to\": \"%s\", \"value\": %s}",
                   i == 0 ? "" : ",", events_[i].met_s, std::string(msgs::to_string(e.kind)).c_str(),
                   std::string(msgs::to_string(e.fault)).c_str(),
                   std::string(msgs::to_string(e.code)).c_str(),
                   std::string(msgs::to_string(e.mode_to)).c_str(),
                   num(static_cast<double>(e.value)).c_str());
    }
    std::fprintf(f, "\n  ]\n}\n");
    if (f != stdout) {
      std::fclose(f);
    }
  }

 private:
  /// The window's start is known: the trigger mode seen, and the range onset if one is asked for.
  [[nodiscard]] bool started() const {
    return trigger_us_.has_value() && (std::isnan(o_.below_range_m) || below_us_.has_value());
  }
  [[nodiscard]] double start_s() const {
    const double after_hover = (static_cast<double>(*trigger_us_) * 1e-6) + o_.after_hover_s;
    return below_us_.has_value() ? std::max(after_hover, static_cast<double>(*below_us_) * 1e-6)
                                 : after_hover;
  }
  /// True if a measurement taken at `met_us` falls in the fault window.
  [[nodiscard]] bool in_window(std::uint64_t met_us) const {
    if (!started()) {
      return false;
    }
    const double t = static_cast<double>(met_us) * 1e-6;
    return t >= start_s() && t - start_s() < o_.duration_s;
  }
  /// The fraction of the offsets added to a measurement taken at `met_us` in the window.
  [[nodiscard]] double ramp(std::uint64_t met_us) const {
    if (o_.ramp_s <= 0.0) {
      return 1.0;
    }
    return std::min(1.0, ((static_cast<double>(met_us) * 1e-6) - start_s()) / o_.ramp_s);
  }

  void from_sim(std::span<std::uint8_t> packet) {
    const std::optional<std::uint16_t> apid = msgs::peek_apid(packet);
    msgs::SensorFrame packet_frame{};
    msgs::PacketMeta meta{};
    if (apid == msgs::SensorFrame::kApid &&
        msgs::decode(packet, packet_frame, meta) == msgs::DecodeError::kOk) {
      // The faults are common-mode: applied to unit A and copied to units B and C, which the
      // stage-3 sim stub fills with unit A's sample (docs/fdir.md section 6.6).
      SensorSample frame = unit_view(packet_frame);
      // Count each tick once: a SensorFrame retransmitted on a slow host is the same frame.
      const bool new_tick = !counted_any_ || meta.tick > last_counted_tick_;
      counted_any_ = true;
      last_counted_tick_ = std::max(last_counted_tick_, meta.tick);
      if (new_tick) {
        ++frames_;
      }
      last_met_us_ = meta.met_us;
      if (!std::isnan(o_.below_range_m) && trigger_us_.has_value() && !below_us_.has_value() &&
          frame.altimeter_valid && frame.altimeter_range_m < o_.below_range_m &&
          static_cast<double>(frame.altimeter_time_met_us) * 1e-6 >=
              (static_cast<double>(*trigger_us_) * 1e-6) + o_.after_hover_s) {
        below_us_ = frame.altimeter_time_met_us;
      }
      bool changed = false;
      if (o_.gnss_outage && frame.gnss_valid && in_window(frame.gnss_time_met_us)) {
        // No fix: what a frame carries before the first one (interface/messages.toml), with
        // the count of the last fix passed, so the next real fix is the next new one.
        if (frame.gnss_fix_count != last_dropped_fix_) {
          last_dropped_fix_ = frame.gnss_fix_count;
          ++fixes_dropped_;
        }
        frame.gnss_valid = false;
        frame.gnss_position_m = {};
        frame.gnss_velocity_mps = {};
        frame.gnss_time_met_us = 0;
        frame.gnss_fix_count = last_passed_fix_;
        changed = true;
      } else if (frame.gnss_valid && in_window(frame.gnss_time_met_us) &&
                 (o_.gnss_offset[0] != 0.0 || o_.gnss_offset[1] != 0.0 ||
                  o_.gnss_offset[2] != 0.0)) {
        const double r = ramp(frame.gnss_time_met_us);
        for (std::size_t k = 0; k < 3; ++k) {
          frame.gnss_position_m.at(k) += r * o_.gnss_offset.at(k);
        }
        if (frame.gnss_fix_count != last_modified_fix_) {
          last_modified_fix_ = frame.gnss_fix_count;
          ++fixes_modified_;
        }
        changed = true;
      }
      last_passed_fix_ = frame.gnss_fix_count;
      if (frame.altimeter_valid && in_window(frame.altimeter_time_met_us) &&
          o_.altimeter_offset != 0.0) {
        frame.altimeter_range_m += ramp(frame.altimeter_time_met_us) * o_.altimeter_offset;
        if (new_tick) {
          ++altimeter_modified_;
        }
        changed = true;
      }
      if (changed) {
        msgs::SensorFrame::Buffer out{};
        msgs::encode_into(replicate_units(frame), meta, out);
        record(meta.tick, out);
        send_to(from_sim_, static_cast<std::uint16_t>(o_.fsw_base + kLockstepRx), out);
        return;
      }
      record(meta.tick, packet);
    }
    send_to(from_sim_, static_cast<std::uint16_t>(o_.fsw_base + kLockstepRx), packet);
  }

  /// Appends a sensor-log record (u16 length, big-endian, then the packet) for a new tick.
  void record(std::uint64_t tick, std::span<const std::uint8_t> packet) {
    if (record_ == nullptr || (recorded_any_ && tick <= last_recorded_tick_)) {
      return;  // a retransmission
    }
    recorded_any_ = true;
    last_recorded_tick_ = tick;
    const std::array<std::uint8_t, 2> length{static_cast<std::uint8_t>(packet.size() >> 8U),
                                             static_cast<std::uint8_t>(packet.size() & 0xFFU)};
    std::fwrite(length.data(), 1, length.size(), record_);
    std::fwrite(packet.data(), 1, packet.size(), record_);
  }

  /// Forwards to the sim; returns true for the FswShutdownAck that ends the run.
  bool from_fsw(std::span<std::uint8_t> packet) {
    send_to(from_fsw_, static_cast<std::uint16_t>(o_.sim_base + kSimRx), packet);
    const std::optional<std::uint16_t> apid = msgs::peek_apid(packet);
    if (apid == msgs::ActuatorCommand::kApid) {
      msgs::ActuatorCommand cmd{};
      msgs::PacketMeta meta{};
      if (msgs::decode(packet, cmd, meta) == msgs::DecodeError::kOk) {
        if (cmd.mode == msgs::FlightMode::kHover && !hover_us_.has_value()) {
          hover_us_ = last_met_us_;
        }
        if (cmd.mode == o_.after_mode && !trigger_us_.has_value()) {
          trigger_us_ = last_met_us_;
        }
      }
      return false;
    }
    return apid == msgs::FswShutdownAck::kApid;
  }

  void telemetry(std::span<std::uint8_t> packet) {
    if (o_.telemetry_forward != 0) {
      send_to(telemetry_, o_.telemetry_forward, packet);
    }
    const std::optional<std::uint16_t> apid = msgs::peek_apid(packet);
    msgs::PacketMeta meta{};
    if (apid == msgs::TelemetryEvent::kApid) {
      msgs::TelemetryEvent e{};
      if (msgs::decode(packet, e, meta) == msgs::DecodeError::kOk) {
        // Stamped with the last frame seen, not the event's own cycle: telemetry races the
        // next SensorFrame, so relay.json's met_s may be one fsw cycle (10 ms) late. Use
        // the event's own tick (hs_sil's event log) for timing.
        events_.push_back({static_cast<double>(last_met_us_) * 1e-6, e});
      }
    } else if (apid == msgs::TelemetryState::kApid) {
      msgs::TelemetryState s{};
      if (msgs::decode(packet, s, meta) == msgs::DecodeError::kOk) {
        last_state_ = s;
      }
    }
  }

  Options o_;
  int from_sim_;
  int from_fsw_;
  int telemetry_;
  std::optional<std::uint64_t> hover_us_;    ///< fsw's first HOVER (reported)
  std::optional<std::uint64_t> trigger_us_;  ///< fsw's first --after-mode: opens the window
  std::uint64_t last_met_us_ = 0;
  std::uint64_t frames_ = 0;
  std::uint64_t fixes_modified_ = 0;
  std::uint64_t altimeter_modified_ = 0;
  std::optional<std::uint64_t> below_us_;  ///< MET of the sample that opened a range onset.
  std::uint64_t fixes_dropped_ = 0;
  std::uint32_t last_modified_fix_ = std::numeric_limits<std::uint32_t>::max();
  std::uint32_t last_dropped_fix_ = std::numeric_limits<std::uint32_t>::max();
  std::uint32_t last_passed_fix_ = 0;  ///< gnss_fix_count of the last frame sent to fsw.
  std::vector<EventRecord> events_;
  std::optional<msgs::TelemetryState> last_state_;
  FILE* record_ = nullptr;
  bool counted_any_ = false;
  std::uint64_t last_counted_tick_ = 0;
  bool recorded_any_ = false;
  std::uint64_t last_recorded_tick_ = 0;
};

}  // namespace

int main(int argc, char** argv) {
  Options o;
  const std::vector<std::string_view> args(argv + 1, argv + argc);
  bool ok = true;
  for (std::size_t i = 0; i < args.size() && ok; ++i) {
    const bool more = i + 1 < args.size();
    const std::string_view a = args[i];
    if (a == "--sim-port-base" && more) {
      o.sim_base = static_cast<std::uint16_t>(std::stoi(std::string(args[++i])));
    } else if (a == "--fsw-port-base" && more) {
      o.fsw_base = static_cast<std::uint16_t>(std::stoi(std::string(args[++i])));
    } else if (a == "--gnss-offset" && more) {
      ok = parse_vec3(args[++i], o.gnss_offset);
    } else if (a == "--altimeter-offset" && more) {
      o.altimeter_offset = std::stod(std::string(args[++i]));
    } else if (a == "--ramp-s" && more) {
      o.ramp_s = std::stod(std::string(args[++i]));
    } else if (a == "--gnss-outage") {
      o.gnss_outage = true;
    } else if (a == "--below-range-m" && more) {
      o.below_range_m = std::stod(std::string(args[++i]));
    } else if ((a == "--after-hover-s" || a == "--after-s") && more) {
      o.after_hover_s = std::stod(std::string(args[++i]));
    } else if (a == "--after-mode" && more) {
      const std::string_view name = args[++i];
      ok = false;
      for (int m = 0; m <= 255; ++m) {
        const auto mode = static_cast<msgs::FlightMode>(m);
        if (msgs::to_string(mode) == name && name != "UNKNOWN") {
          o.after_mode = mode;
          ok = true;
          break;
        }
      }
    } else if (a == "--duration-s" && more) {
      o.duration_s = std::stod(std::string(args[++i]));  // "inf": for the rest of the run
    } else if (a == "--out" && more) {
      o.out = std::string(args[++i]);
    } else if (a == "--record" && more) {
      o.record = std::string(args[++i]);
    } else if (a == "--telemetry-forward" && more) {
      o.telemetry_forward = static_cast<std::uint16_t>(std::stoi(std::string(args[++i])));
    } else {
      ok = false;
    }
  }
  if (!ok || o.sim_base == o.fsw_base) {
    std::fprintf(stderr,
                 "usage: hs-fsw-fault-relay --sim-port-base A --fsw-port-base B "
                 "[--gnss-offset X,Y,Z] [--altimeter-offset M] [--ramp-s S] [--gnss-outage] "
                 "[--after-hover-s S] [--after-mode MODE] [--below-range-m M] [--duration-s S|inf] [--out PATH] "
                 "[--record PATH] "
                 "[--telemetry-forward PORT]\n");
    return 2;
  }
  Relay relay(o);
  const int rc = relay.run();
  relay.write_result();
  return rc;
}
