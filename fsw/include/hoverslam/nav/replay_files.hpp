#pragma once

// The replay files of docs/nav.md section 10: the sensor replay log (.hssens) that
// `hs-sim --record-sensors` writes and the nav output file (.hsnav) that the replay tools
// write, plus the hashes in their headers (docs/icd.md section 11.3). The byte layouts match
// crates/hs-sensorlog.
//
// For hs-fsw-nav-replay and the tests only: these functions allocate and are never called in the
// flight loop.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "hoverslam/nav/nav_filter.hpp"

namespace hoverslam::nav {

inline constexpr std::size_t kReplayHeaderSize = 64;
/// Section 10.2: tick, met_us, nav_status and fused_met_us (25 bytes), then the state, the upper
/// triangle of the covariance and the counters.
inline constexpr std::size_t kNavRecordSize =
    25 + (8 * kNominalStates) + (8 * kCovarianceEntries) + (4 * kCounters);
static_assert(kNavRecordSize == 1749, "docs/nav.md section 10.2: the record of format version 2");
/// 2 since the SensorFrame carries three units of each sensor kind (protocol 4).
inline constexpr std::uint16_t kSensorLogVersion = 2;
/// 2 since the filter has 19 error states (1 was the 15-state filter). This tool only writes nav
/// output; its readers (hs-sensorlog, tools/nav/navfiles.py) refuse other versions.
inline constexpr std::uint16_t kNavOutputVersion = 2;
/// Nav output `implementation` codes (section 10.2).
inline constexpr std::uint16_t kImplementationFswCpp = 1;

/// FNV-1a 64 over raw bytes.
[[nodiscard]] std::uint64_t fnv1a64(std::span<const std::uint8_t> bytes) noexcept;
/// Configuration hash (docs/icd.md section 11.3): FNV-1a 64 with every CR LF read as LF.
[[nodiscard]] std::uint64_t config_hash(std::span<const std::uint8_t> bytes) noexcept;

/// Header of a sensor replay log (section 10.1).
struct SensorLogHeader {
  std::uint16_t protocol_version = 0;
  std::uint64_t schema_hash = 0;
  std::uint64_t vehicle_hash = 0;
  std::uint64_t site_hash = 0;
  std::uint64_t seed = 0;
  std::uint32_t physics_rate_hz = 0;
  std::uint32_t fsw_rate_divider = 0;
  std::uint64_t scenario_hash = 0;
};

/// A decoded sensor replay log: the header and, per record in file order, the decoded
/// SensorFrame packet and its header (every unit, for measurement management) and unit A's
/// single-unit Frame (make_frame).
struct SensorLog {
  SensorLogHeader header;
  std::vector<msgs::SensorFrame> packets;
  std::vector<msgs::PacketMeta> metas;
  std::vector<Frame> frames;
  bool truncated = false;  ///< The last record was cut off (the recorder was stopped).
};

/// Parses a sensor replay log: header checks (magic, version, reserved bytes), records of
/// 1 to 1024 bytes each decoded with the generated SensorFrame codec, and a truncated last
/// record taken as the end of the file. Returns an error message on failure.
[[nodiscard]] std::optional<std::string> parse_sensor_log(std::span<const std::uint8_t> bytes,
                                                          SensorLog& out);

/// Header of a nav output file (section 10.2).
struct NavOutputHeader {
  std::uint16_t implementation = kImplementationFswCpp;
  std::uint64_t sensor_log_hash = 0;
  std::uint64_t vehicle_hash = 0;
  std::uint64_t site_hash = 0;
  std::uint64_t nav_hash = 0;
  std::uint64_t schema_hash = 0;
};

[[nodiscard]] std::array<std::uint8_t, kReplayHeaderSize> encode_header(
    const NavOutputHeader& header) noexcept;

/// The 1749 bytes of one nav output record (section 10.2).
[[nodiscard]] std::array<std::uint8_t, kNavRecordSize> encode_record(const Record& r) noexcept;

/// The upper triangle of a covariance with the diagonal, by rows (P00 .. P0,18, P11 ..).
[[nodiscard]] std::array<double, kCovarianceEntries> upper_triangle(const Covariance& p) noexcept;

}  // namespace hoverslam::nav
