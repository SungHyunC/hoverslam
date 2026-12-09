#include "hoverslam/nav/replay_files.hpp"

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/msgs/wire.hpp"
#include "hoverslam/nav/nav_filter.hpp"

namespace hoverslam::nav {
namespace {

constexpr std::uint64_t kFnvOffset = 0xCBF29CE484222325ULL;
constexpr std::uint64_t kFnvPrime = 0x100000001B3ULL;
constexpr std::array<std::uint8_t, 8> kSensorLogMagic{'H', 'S', 'S', 'N', 'S', 0, '\r', '\n'};
constexpr std::array<std::uint8_t, 8> kNavOutputMagic{'H', 'S', 'N', 'A', 'V', 0, '\r', '\n'};

[[nodiscard]] std::uint64_t be(std::span<const std::uint8_t> b, std::size_t at,
                               std::size_t size) noexcept {
  std::uint64_t v = 0;
  for (std::size_t i = 0; i < size; ++i) {
    v = (v << 8U) | b[at + i];
  }
  return v;
}

/// Big-endian writer into a fixed buffer.
template <std::size_t N>
class Put {
 public:
  explicit Put(std::array<std::uint8_t, N>& out) noexcept : out_(&out) {}

  /// Big-endian. Bytes past the end of the array are counted but not written.
  void bytes(std::uint64_t v, std::size_t size) noexcept {
    for (std::size_t i = 0; i < size; ++i) {
      if (at_ < N) {
        const std::size_t shift = 8U * (size - 1U - i);
        element(*out_, at_) = static_cast<std::uint8_t>((v >> shift) & 0xFFU);
      }
      ++at_;
    }
  }
  void u8(std::uint8_t v) noexcept { bytes(v, 1); }
  void u16(std::uint16_t v) noexcept { bytes(v, 2); }
  void u32(std::uint32_t v) noexcept { bytes(v, 4); }
  void u64(std::uint64_t v) noexcept { bytes(v, 8); }
  void f64(double v) noexcept { bytes(std::bit_cast<std::uint64_t>(v), 8); }
  [[nodiscard]] std::size_t written() const noexcept { return at_; }

 private:
  std::array<std::uint8_t, N>* out_;
  std::size_t at_ = 0;
};

}  // namespace

std::uint64_t fnv1a64(std::span<const std::uint8_t> bytes) noexcept {
  std::uint64_t h = kFnvOffset;
  for (const std::uint8_t b : bytes) {
    h ^= b;
    h *= kFnvPrime;
  }
  return h;
}

std::uint64_t config_hash(std::span<const std::uint8_t> bytes) noexcept {
  std::uint64_t h = kFnvOffset;
  for (std::size_t i = 0; i < bytes.size(); ++i) {
    if (bytes[i] == '\r' && i + 1 < bytes.size() && bytes[i + 1] == '\n') {
      continue;  // CR LF hashes as LF
    }
    h ^= bytes[i];
    h *= kFnvPrime;
  }
  return h;
}

std::optional<std::string> parse_sensor_log(std::span<const std::uint8_t> bytes,
                                            SensorLog& out) {
  out = SensorLog{};
  if (bytes.size() < kReplayHeaderSize) {
    return "sensor log: file shorter than its header";
  }
  for (std::size_t i = 0; i < kSensorLogMagic.size(); ++i) {
    if (bytes[i] != element(kSensorLogMagic, i)) {
      return "sensor log: not a sensor log (magic)";
    }
  }
  const auto version = static_cast<std::uint16_t>(be(bytes, 8, 2));
  if (version != kSensorLogVersion) {
    return "sensor log: version " + std::to_string(version) + ", this build reads " +
           std::to_string(kSensorLogVersion);
  }
  if (be(bytes, 12, 4) != 0) {
    return "sensor log: reserved bytes 12..16 are not zero";
  }
  SensorLogHeader& h = out.header;
  h.protocol_version = static_cast<std::uint16_t>(be(bytes, 10, 2));
  h.schema_hash = be(bytes, 16, 8);
  h.vehicle_hash = be(bytes, 24, 8);
  h.site_hash = be(bytes, 32, 8);
  h.seed = be(bytes, 40, 8);
  h.physics_rate_hz = static_cast<std::uint32_t>(be(bytes, 48, 4));
  h.fsw_rate_divider = static_cast<std::uint32_t>(be(bytes, 52, 4));
  h.scenario_hash = be(bytes, 56, 8);

  std::size_t at = kReplayHeaderSize;
  while (at < bytes.size()) {
    if (bytes.size() - at < 2) {
      out.truncated = true;  // a cut-off length field
      break;
    }
    const std::size_t length = be(bytes, at, 2);
    if (length == 0 || length > msgs::kMaxDatagramSize) {
      return "sensor log: record at byte " + std::to_string(at) + " has length " +
             std::to_string(length);
    }
    if (bytes.size() - at - 2 < length) {
      out.truncated = true;  // the recorder was stopped mid-record
      break;
    }
    msgs::SensorFrame frame{};
    msgs::PacketMeta meta{};
    if (msgs::decode(bytes.subspan(at + 2, length), frame, meta) != msgs::DecodeError::kOk) {
      return "sensor log: record at byte " + std::to_string(at) +
             " is not a valid SensorFrame packet";
    }
    out.packets.push_back(frame);
    out.metas.push_back(meta);
    out.frames.push_back(make_frame(frame, meta));
    at += 2 + length;
  }
  return std::nullopt;
}

std::array<std::uint8_t, kReplayHeaderSize> encode_header(const NavOutputHeader& header) noexcept {
  std::array<std::uint8_t, kReplayHeaderSize> h{};
  Put put(h);
  for (const std::uint8_t b : kNavOutputMagic) {
    put.u8(b);
  }
  put.u16(kNavOutputVersion);
  put.u16(header.implementation);
  put.u32(0);  // reserved
  put.u64(header.sensor_log_hash);
  put.u64(header.vehicle_hash);
  put.u64(header.site_hash);
  put.u64(header.nav_hash);
  put.u64(header.schema_hash);
  put.u64(0);  // reserved
  return h;
}

std::array<double, kCovarianceEntries> upper_triangle(const Covariance& p) noexcept {
  std::array<double, kCovarianceEntries> u{};
  std::size_t n = 0;
  for (std::size_t i = 0; i < kErrorStates; ++i) {
    for (std::size_t j = i; j < kErrorStates; ++j) {
      element(u, n) = p(i, j);
      ++n;
    }
  }
  return u;
}

std::array<std::uint8_t, kNavRecordSize> encode_record(const Record& r) noexcept {
  std::array<std::uint8_t, kNavRecordSize> b{};
  Put put(b);
  put.u64(r.tick);
  put.u64(r.met_us);
  put.u8(static_cast<std::uint8_t>(r.status));
  put.u64(r.fused_met_us);
  for (const double v : r.state.vector()) {
    put.f64(v);
  }
  for (const double v : upper_triangle(r.covariance)) {
    put.f64(v);
  }
  for (const std::uint32_t c : r.counts) {
    put.u32(c);
  }
  if (put.written() != kNavRecordSize) {
    // The fields above and kNavRecordSize disagree: a bug in this file, never a valid record.
    static_cast<void>(
        std::fputs("encode_record: the record fields do not fill kNavRecordSize bytes\n", stderr));
    std::abort();
  }
  return b;
}

}  // namespace hoverslam::nav
