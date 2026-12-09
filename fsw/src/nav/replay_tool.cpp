#include "hoverslam/nav/replay_tool.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <ios>
#include <iterator>
#include <memory>
#include <optional>
#include <ostream>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include "hoverslam/config.hpp"
#include "hoverslam/exit_code.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/nav/management.hpp"
#include "hoverslam/nav/nav_filter.hpp"
#include "hoverslam/nav/replay_files.hpp"

namespace hoverslam::nav {
namespace {

constexpr std::string_view kUsage =
    "usage: hs-fsw-nav-replay [options] <sensors.hssens> <output.hsnav>\n"
    "\n"
    "Runs the hs-fsw navigation filter (docs/nav.md) over a sensor replay log written by\n"
    "`hs-sim --record-sensors` and writes a nav output file (docs/nav.md section 10.2,\n"
    "implementation 1).\n"
    "\n"
    "The output and the stats appear together, only when the replay is complete (the\n"
    "output is written to <output.hsnav>.partial and renamed).\n"
    "Exit code 0: written; 1: the log could not be read (a record docs/nav.md section\n"
    "10.1 refuses) or the output not written; 2: usage or configuration error.\n"
    "\n"
    "options:\n"
    "  --vehicle <path>   vehicle parameters (default: config/vehicle.toml)\n"
    "  --site <path>      landing pads (default: config/site.toml)\n"
    "  --nav <path>       nav filter tuning (default: config/nav.toml)\n"
    "  --stats <path>     also write the replay's timing and final state as JSON\n"
    "  -h, --help         print this help\n";

[[nodiscard]] std::optional<std::vector<std::uint8_t>> read_file(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    return std::nullopt;
  }
  std::vector<std::uint8_t> bytes;
  for (auto it = std::istreambuf_iterator<char>(in); it != std::istreambuf_iterator<char>();
       ++it) {
    bytes.push_back(static_cast<std::uint8_t>(*it));
  }
  if (in.bad()) {
    return std::nullopt;
  }
  return bytes;
}

[[nodiscard]] bool write_file(const std::string& path, std::span<const std::uint8_t> bytes) {
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  if (!out) {
    return false;
  }
  std::string chars;
  chars.reserve(bytes.size());
  for (const std::uint8_t b : bytes) {
    chars.push_back(static_cast<char>(b));
  }
  out.write(chars.data(), static_cast<std::streamsize>(chars.size()));
  out.close();
  return !out.fail();
}

[[nodiscard]] std::vector<std::uint8_t> to_bytes(const std::string& text) {
  return {text.begin(), text.end()};
}

[[nodiscard]] std::string hex(std::uint64_t v) {
  std::ostringstream s;
  s << "0x" << std::hex << std::uppercase << v;
  return s.str();
}

/// A JSON string literal.
[[nodiscard]] std::string json_string(std::string_view text) {
  std::ostringstream s;
  s << '"';
  for (const char c : text) {
    if (c == '"' || c == '\\') {
      s << '\\' << c;
    } else if (static_cast<unsigned char>(c) < 0x20U) {
      s << "\\u" << std::hex << std::setw(4) << std::setfill('0')
        << static_cast<unsigned>(static_cast<unsigned char>(c)) << std::dec;
    } else {
      s << c;
    }
  }
  s << '"';
  return s.str();
}

/// Timing and final state of a replay (--stats; the keys of hs-nav-replay's).
struct ReplayStats {
  std::size_t frames = 0;
  std::size_t ignored = 0;  ///< Frames not after the previous one (docs/nav.md 4.2, step 1).
  double elapsed_s = 0.0;   ///< Decoding, filtering, encoding and writing.
  std::vector<double> step_us;
  std::vector<std::string> warnings;

  /// Nearest-rank quantile of the step times, 0 without steps.
  [[nodiscard]] double step_quantile(double p) const {
    if (step_us.empty()) {
      return 0.0;
    }
    std::vector<double> v = step_us;
    std::ranges::sort(v);
    const auto n = static_cast<double>(v.size());
    const auto rank = static_cast<std::size_t>(std::clamp(std::ceil(p * n), 1.0, n));
    return v.at(rank - 1);
  }
  [[nodiscard]] double step_mean() const {
    double sum = 0.0;
    for (const double t : step_us) {
      sum += t;
    }
    return step_us.empty() ? 0.0 : sum / static_cast<double>(step_us.size());
  }
  [[nodiscard]] double throughput() const {
    return static_cast<double>(frames) / std::max(elapsed_s, 1e-12);
  }

  [[nodiscard]] std::string json(const Record& last) const {
    std::ostringstream s;
    s.precision(17);
    s << "{\n  \"frames\": " << frames << ",\n  \"ignored_frames\": " << ignored
      << ",\n  \"elapsed_s\": " << elapsed_s << ",\n  \"throughput_frames_per_s\": "
      << throughput() << ",\n  \"step_us\": {\"mean\": " << step_mean()
      << ", \"p50\": " << step_quantile(0.5) << ", \"p99\": " << step_quantile(0.99)
      << ", \"max\": " << step_quantile(1.0) << "},\n  \"final_status\": "
      << json_string(msgs::to_string(last.status)) << ",\n  \"final_counts\": [";
    for (std::size_t i = 0; i < last.counts.size(); ++i) {
      s << (i == 0 ? "" : ", ") << last.counts.at(i);
    }
    s << "],\n  \"warnings\": [";
    for (std::size_t i = 0; i < warnings.size(); ++i) {
      s << (i == 0 ? "" : ", ") << json_string(warnings.at(i));
    }
    s << "]\n}\n";
    return s.str();
  }
};

}  // namespace

ExitCode run_replay(std::span<const std::string_view> args, std::ostream& out,
                    std::ostream& err) {
  // docs/nav.md section 10.3: each file defaults to config/<name>.toml.
  std::string vehicle_path = "config/vehicle.toml";
  std::string site_path = "config/site.toml";
  std::string nav_path = "config/nav.toml";
  std::string stats_path;
  std::vector<std::string> positional;
  for (auto it = args.begin(); it != args.end(); ++it) {
    const std::string_view arg = *it;
    if (arg == "-h" || arg == "--help") {
      out << kUsage;
      return ExitCode::kOk;
    }
    const bool option =
        arg == "--vehicle" || arg == "--site" || arg == "--nav" || arg == "--stats";
    if (option) {
      if (std::next(it) == args.end()) {
        err << "hs-fsw-nav-replay: option '" << arg << "' needs a value\n" << kUsage;
        return ExitCode::kUsage;
      }
      const std::string value(*++it);
      if (arg == "--vehicle") {
        vehicle_path = value;
      } else if (arg == "--site") {
        site_path = value;
      } else if (arg == "--nav") {
        nav_path = value;
      } else {
        stats_path = value;
      }
    } else if (arg.starts_with("-") && arg.size() > 1) {
      err << "hs-fsw-nav-replay: unknown option '" << arg << "'\n" << kUsage;
      return ExitCode::kUsage;
    } else {
      positional.emplace_back(arg);
    }
  }
  if (positional.size() != 2) {
    err << "hs-fsw-nav-replay: need a sensor log and an output path\n" << kUsage;
    return ExitCode::kUsage;
  }
  const std::string& log_path = positional.front();
  const std::string& output_path = positional.back();

  VehicleConfig vehicle;
  SiteConfig site;
  NavConfig nav;
  if (auto error = load_vehicle_config(vehicle_path, vehicle); error.has_value()) {
    err << "hs-fsw-nav-replay: " << *error << '\n';
    return ExitCode::kUsage;
  }
  if (auto error = load_site_config(site_path, site); error.has_value()) {
    err << "hs-fsw-nav-replay: " << *error << '\n';
    return ExitCode::kUsage;
  }
  if (auto error = load_nav_config(nav_path, nav); error.has_value()) {
    err << "hs-fsw-nav-replay: " << *error << '\n';
    return ExitCode::kUsage;
  }
  Params params;
  if (auto error = make_params(vehicle, site, nav, params); error.has_value()) {
    err << "hs-fsw-nav-replay: " << *error << '\n';
    return ExitCode::kUsage;
  }
  const auto vehicle_bytes = read_file(vehicle_path);
  const auto site_bytes = read_file(site_path);
  const auto nav_bytes = read_file(nav_path);
  if (!vehicle_bytes || !site_bytes || !nav_bytes) {
    err << "hs-fsw-nav-replay: cannot read a configuration file\n";
    return ExitCode::kUsage;
  }

  using Clock = std::chrono::steady_clock;
  const Clock::time_point start = Clock::now();
  const auto log_bytes = read_file(log_path);
  if (!log_bytes) {
    err << "hs-fsw-nav-replay: cannot read '" << log_path << "'\n";
    return ExitCode::kError;
  }
  SensorLog log;
  if (auto error = parse_sensor_log(*log_bytes, log); error.has_value()) {
    err << "hs-fsw-nav-replay: " << log_path << ": " << *error << '\n';
    return ExitCode::kError;
  }

  NavOutputHeader header;
  header.implementation = kImplementationFswCpp;
  header.sensor_log_hash = fnv1a64(*log_bytes);
  header.vehicle_hash = config_hash(*vehicle_bytes);
  header.site_hash = config_hash(*site_bytes);
  header.nav_hash = config_hash(*nav_bytes);
  header.schema_hash = msgs::kSchemaHash;
  // Section 10.1: warn if the log was recorded with other configuration files.
  ReplayStats stats;
  if (log.header.vehicle_hash != header.vehicle_hash) {
    stats.warnings.push_back("the log was recorded with vehicle.toml " +
                             hex(log.header.vehicle_hash) + ", " + vehicle_path + " is " +
                             hex(header.vehicle_hash));
  }
  if (log.header.site_hash != header.site_hash) {
    stats.warnings.push_back("the log was recorded with site.toml " + hex(log.header.site_hash) +
                             ", " + site_path + " is " + hex(header.site_hash));
  }
  if (log.header.schema_hash != msgs::kSchemaHash) {
    stats.warnings.push_back("the log's schema hash is " + hex(log.header.schema_hash) +
                             ", this build's is " + hex(msgs::kSchemaHash));
  }
  if (log.truncated) {
    stats.warnings.emplace_back("the last record is truncated (recorder stopped)");
  }
  for (const std::string& w : stats.warnings) {
    err << "hs-fsw-nav-replay: warning: " << w << '\n';
  }

  const auto encoded_header = encode_header(header);
  std::vector<std::uint8_t> output(encoded_header.begin(), encoded_header.end());
  output.reserve(kReplayHeaderSize + (log.frames.size() * kNavRecordSize));
  stats.step_us.reserve(log.frames.size());
  // The filter behind measurement management (docs/nav.md section 12; with management off,
  // NavFilter on unit A, bit for bit) keeps fixed-size state of some 0.5 MB: off the stack.
  const auto filter = std::make_unique<ManagedFilter>(params);
  std::optional<std::uint64_t> last_met;
  std::optional<std::uint64_t> first_nominal_us;
  for (std::size_t k = 0; k < log.packets.size(); ++k) {
    const msgs::PacketMeta& meta = log.metas[k];
    if (last_met.has_value() && meta.met_us <= *last_met) {
      ++stats.ignored;
    } else {
      last_met = meta.met_us;
    }
    const Clock::time_point t0 = Clock::now();
    const Record& record = filter->step(log.packets[k], meta);
    stats.step_us.push_back(std::chrono::duration<double, std::micro>(Clock::now() - t0).count());
    if (!first_nominal_us.has_value() && record.status == msgs::NavStatus::kNominal) {
      first_nominal_us = record.met_us;
    }
    // Management's events, as tools/nav/replay_ref.py words them.
    for (const ManagementEvent& e : filter->management().frame_events()) {
      std::ostringstream line;  // the default float format: printf's %g, Python's :g
      line << "management at met " << meta.met_us << " us: " << msgs::to_string(e.code) << ' '
           << e.value;
      stats.warnings.push_back(line.str());
      err << "hs-fsw-nav-replay: warning: " << stats.warnings.back() << '\n';
    }
    const auto bytes = encode_record(record);
    output.insert(output.end(), bytes.begin(), bytes.end());
  }
  stats.frames = log.frames.size();
  stats.elapsed_s = std::chrono::duration<double>(Clock::now() - start).count();
  const Record& last = filter->record();

  // Section 10.3: the output and the stats appear together, only when the replay is
  // complete. The output goes to <output>.partial, then the stats, then the rename; a
  // failure removes whatever was written.
  const std::string partial = output_path + ".partial";
  std::error_code ec;
  bool stats_written = false;
  const auto fail = [&](const std::string& message) {
    std::filesystem::remove(partial, ec);
    if (stats_written) {
      std::filesystem::remove(stats_path, ec);
    }
    err << "hs-fsw-nav-replay: " << message << '\n';
    return ExitCode::kError;
  };
  if (!write_file(partial, output)) {
    return fail("cannot write '" + partial + "'");
  }
  if (!stats_path.empty()) {
    if (!write_file(stats_path, to_bytes(stats.json(last)))) {
      return fail("cannot write '" + stats_path + "'");
    }
    stats_written = true;
  }
  std::filesystem::rename(partial, output_path, ec);
  if (ec) {
    return fail("cannot rename '" + partial + "' to '" + output_path + "': " + ec.message());
  }
  out << "hs-fsw-nav-replay: " << stats.frames << " frames (" << stats.ignored << " ignored) -> "
      << output_path << '\n'
      << "  filter step mean " << stats.step_mean() << " us, p99 " << stats.step_quantile(0.99)
      << " us, max " << stats.step_quantile(1.0) << " us\n"
      << "  final status " << msgs::to_string(last.status);
  if (first_nominal_us.has_value()) {
    out << ", first NOMINAL at met " << *first_nominal_us << " us";
  }
  out << "\n  counts";
  for (const std::uint32_t c : last.counts) {
    out << ' ' << c;
  }
  out << '\n';
  return ExitCode::kOk;
}

}  // namespace hoverslam::nav
