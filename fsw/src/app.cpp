#include "hoverslam/app.hpp"

#include <charconv>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <iterator>
#include <memory>
#include <optional>
#include <ostream>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

#include <csignal>
#include <unistd.h>
#ifdef __linux__
#include <sys/prctl.h>
#endif

#include "hoverslam/command_sequence.hpp"
#include "hoverslam/config.hpp"
#include "hoverslam/cycle_stats.hpp"
#include "hoverslam/estimator.hpp"
#include "hoverslam/executive.hpp"
#include "hoverslam/exit_code.hpp"
#include "hoverslam/flight_computer.hpp"
#include "hoverslam/guidance/divert.hpp"
#include "hoverslam/guidance/land_at.hpp"
#include "hoverslam/guidance/plan_worker.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/nav/nav_filter.hpp"
#include "hoverslam/nav_estimator.hpp"
#include "hoverslam/replica.hpp"
#include "hoverslam/transport.hpp"
#include "hoverslam/udp_transport.hpp"

namespace hoverslam {
namespace {

constexpr std::string_view kUsage =
    "usage: hs-fsw [options]\n"
    "\n"
    "hoverslam flight software: 100 Hz GNC loop in lockstep with hs-sim (docs/icd.md).\n"
    "\n"
    "options:\n"
    "  --vehicle <path>            vehicle parameters (default: config/vehicle.toml)\n"
    "  --site <path>               landing pads (default: site.toml next to --vehicle)\n"
    "  --nav <path>                nav filter tuning (default: nav.toml next to --vehicle)\n"
    "  --config <path>             fsw tuning (default: fsw/config/fsw.toml)\n"
    "  --sequence <path>           deterministic command sequence file (docs/icd.md 8.3)\n"
    "  --port-base <port>          base UDP port (default: 47100)\n"
    "  --handshake-timeout <s>     wait for SimHello this long (default: from --config)\n"
    "  --replica <k>               triplex replica k (0, 1, 2) of hs-voter (docs/fdir.md 5)\n"
    "  --test-port                 replica only: accept ReplicaInjectFault on P_k + 3 (tests)\n"
    "  --voter-pid <pid>           replica only: hs-voter's PID; exit if it is not the parent\n"
    "  --dry-run                   load the configuration, print a summary and exit\n"
    "  --region-word <region:field>  print the word of a named field of an injection region\n"
    "                              (ReplicaInjectFault, docs/fdir.md 6.3) and exit\n"
    "  --version                   print version and interface hashes\n"
    "  -h, --help                  print this help\n";

constexpr std::uint16_t kDefaultPortBase = 47100;

struct Options {
  std::string vehicle_path = "config/vehicle.toml";
  std::string config_path = "fsw/config/fsw.toml";
  std::string site_path;  ///< Empty: site.toml in the directory of vehicle_path.
  std::string nav_path;   ///< Empty: nav.toml in the directory of vehicle_path.
  std::string sequence_path;
  std::uint16_t port_base = kDefaultPortBase;
  std::optional<double> handshake_timeout_s;
  std::optional<std::uint8_t> replica;
  std::optional<pid_t> voter_pid;
  bool test_port = false;
  bool dry_run = false;
  std::string region_word;  ///< --region-word: "<region>:<field>".
};

std::optional<msgs::InjectRegion> parse_region(std::string_view name) {
  if (name == "nav_state") {
    return msgs::InjectRegion::kNavState;
  }
  if (name == "nav_covariance") {
    return msgs::InjectRegion::kNavCovariance;
  }
  if (name == "backup_estimator") {
    return msgs::InjectRegion::kBackupEstimator;
  }
  if (name == "controller") {
    return msgs::InjectRegion::kController;
  }
  if (name == "guidance") {
    return msgs::InjectRegion::kGuidance;
  }
  return std::nullopt;
}

void print_version(std::ostream& out) {
  out << "hs-fsw 0.2.0 protocol " << msgs::kProtocolVersion << " schema 0x" << std::hex
      << msgs::kSchemaHash << std::dec << '\n';
}

template <typename T>
bool parse_number(std::string_view text, T& out) {
  const char* const first = text.data();
  const char* const last = first + text.size();
  const auto [ptr, ec] = std::from_chars(first, last, out);
  return ec == std::errc{} && ptr == last;
}

/// A replica dies with its voter (docs/fdir.md 5.1): the kernel sends it SIGKILL when the
/// thread that started it exits. A voter that died between fork and this call is caught by
/// the parent check: the replica has then been re-parented, and exits at once.
std::optional<std::string> die_with_voter(std::optional<pid_t> voter_pid) {
#ifdef __linux__
  // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg): the prctl(2) API.
  if (prctl(PR_SET_PDEATHSIG, SIGKILL) != 0) {
    return "cannot set the parent-death signal";
  }
#endif
  if (voter_pid.has_value() && getppid() != *voter_pid) {
    return "hs-voter (PID " + std::to_string(*voter_pid) + ") is no longer the parent";
  }
  return std::nullopt;
}

void print_summary(const Executive& exec, const FlightComputer& fc, ExitCode code,
                   std::ostream& out) {
  const CycleStats& s = exec.stats();
  const ExecutiveCounters& c = exec.counters();
  out << "hs-fsw: exit " << static_cast<int>(code) << ", final mode " << msgs::to_string(fc.mode())
      << '\n'
      << "  cycles " << s.count() << ", exec time mean " << std::fixed << std::setprecision(1)
      << s.mean_us() << " us, p50 <= " << s.percentile_us(0.5)
      << " us, p99 <= " << s.percentile_us(0.99) << " us, p99.9 <= " << s.percentile_us(0.999)
      << " us, max " << CycleStats::to_us(s.max_ns()) << " us, overruns " << s.overruns() << '\n'
      << "  slowest cycle: MET " << std::setprecision(2)
      << (static_cast<double>(s.max_met_us()) * 1e-6) << " s, mode "
      << msgs::to_string(static_cast<msgs::FlightMode>(s.max_mode())) << ", planner units "
      << s.max_planner_units() << '\n'
      << "  telemetry " << c.telemetry_sent << ", events " << c.events_sent << ", commands "
      << c.commands << ", unknown opcodes " << c.unknown_opcodes << ", plans " << c.plans_sent
      << ", decode errors " << c.decode_errors << ", duplicate frames " << c.duplicate_frames
      << ", stale " << c.stale_frames << ", gaps " << c.lockstep_gaps << ", events dropped "
      << fc.events().dropped() << '\n';
  // Navigation (docs/fsw/README.md, Estimation): the filter's own step time and the backup
  // estimator's gate rejections.
  const NavEstimator& estimator = fc.estimator();
  const CycleStats& f = estimator.filter_time();
  const CycleStats& fg = estimator.filter_gnss_time();
  const GateStats& g = estimator.backup_gates();
  out << "  nav filter step mean " << f.mean_us() << " us, p99 <= " << f.percentile_us(0.99)
      << " us, max " << CycleStats::to_us(f.max_ns()) << " us, final status "
      << msgs::to_string(estimator.status()) << ", resets "
      << element(estimator.record().counts, static_cast<std::size_t>(nav::Counter::kNavResets))
      << '\n'
      << "  nav filter step with a GNSS update (" << fg.count() << " of " << f.count()
      << "): mean " << fg.mean_us() << " us, p99 <= " << fg.percentile_us(0.99) << " us, max "
      << CycleStats::to_us(fg.max_ns()) << " us\n"
      << "  backup gates rejected GNSS " << g.gnss_rejected << " of " << g.gnss_tested
      << " (max d2 " << g.gnss_max_d2 << "), altimeter " << g.altimeter_rejected << " of "
      << g.altimeter_tested << " (max d2 " << g.altimeter_max_d2 << ")\n";
  // The planner thread (docs/fsw/guidance.md, "Planner thread and handoff"): wall times are
  // statistics; the handoff cycles are fixed.
  const guidance::PlanWorker& w = fc.land_at().divert().worker();
  const guidance::PlanWorkerStats ps = w.stats();
  constexpr double kNsPerMs = 1e6;
  out << "  planner thread: " << ps.solved << " plans, " << ps.abandoned << " abandoned, "
      << fc.land_at().divert().overruns() << " overruns (pacing "
      << msgs::to_string(exec.pacing()) << "), solve max " << std::setprecision(2)
      << (static_cast<double>(ps.max_solve_ns) / kNsPerMs) << " ms (first plan "
      << (static_cast<double>(ps.max_search_ns) / kNsPerMs) << " ms, re-plan "
      << (static_cast<double>(ps.max_window_ns) / kNsPerMs) << " ms), units max "
      << ps.max_units << ", handoff waits " << ps.waits << " max "
      << (static_cast<double>(ps.max_wait_ns) / kNsPerMs) << " ms, stack "
      << w.stack_high_water_bytes() << " of " << w.stack_bytes() << " bytes, niceness +"
      << w.nice_applied();
  if (w.nice_errno() != 0) {
    out << " (setpriority failed: errno " << w.nice_errno() << ')';
  }
  out << '\n';
}

}  // namespace

ExitCode run(std::span<const std::string_view> args, std::ostream& out, std::ostream& err) {
  Options opt;
  for (auto it = args.begin(); it != args.end(); ++it) {
    const std::string_view arg = *it;
    const bool has_value = std::next(it) != args.end();
    if (arg == "-h" || arg == "--help") {
      out << kUsage;
      return ExitCode::kOk;
    }
    if (arg == "--version") {
      print_version(out);
      return ExitCode::kOk;
    }
    if (arg == "--dry-run") {
      opt.dry_run = true;
      continue;
    }
    if (arg == "--test-port") {
      opt.test_port = true;
      continue;
    }
    if (!has_value) {
      err << "hs-fsw: unknown or incomplete option '" << arg << "'\n" << kUsage;
      return ExitCode::kUsage;
    }
    const std::string_view value = *++it;
    if (arg == "--vehicle") {
      opt.vehicle_path = std::string(value);
    } else if (arg == "--config") {
      opt.config_path = std::string(value);
    } else if (arg == "--site") {
      opt.site_path = std::string(value);
    } else if (arg == "--nav") {
      opt.nav_path = std::string(value);
    } else if (arg == "--sequence") {
      opt.sequence_path = std::string(value);
    } else if (arg == "--port-base") {
      if (!parse_number(value, opt.port_base)) {
        err << "hs-fsw: invalid --port-base '" << value << "'\n";
        return ExitCode::kUsage;
      }
    } else if (arg == "--replica") {
      std::uint8_t k = 0;
      if (!parse_number(value, k) || k > 2) {
        err << "hs-fsw: invalid --replica '" << value << "' (0, 1 or 2)\n";
        return ExitCode::kUsage;
      }
      opt.replica = k;
    } else if (arg == "--voter-pid") {
      pid_t pid = 0;
      if (!parse_number(value, pid) || pid <= 0) {
        err << "hs-fsw: invalid --voter-pid '" << value << "'\n";
        return ExitCode::kUsage;
      }
      opt.voter_pid = pid;
    } else if (arg == "--region-word") {
      opt.region_word = std::string(value);
    } else if (arg == "--handshake-timeout") {
      double seconds = 0.0;
      if (!parse_number(value, seconds) || seconds < 0.0) {
        err << "hs-fsw: invalid --handshake-timeout '" << value << "'\n";
        return ExitCode::kUsage;
      }
      opt.handshake_timeout_s = seconds;
    } else {
      err << "hs-fsw: unknown option '" << arg << "'\n" << kUsage;
      return ExitCode::kUsage;
    }
  }

  print_version(out);

  // --- Init: everything that may allocate or throw happens here, before the loop. ---
  VehicleConfig vehicle;
  if (auto error = load_vehicle_config(opt.vehicle_path, vehicle); error.has_value()) {
    err << "hs-fsw: " << *error << '\n';
    return ExitCode::kUsage;
  }
  const std::string site_path =
      opt.site_path.empty()
          ? (std::filesystem::path(opt.vehicle_path).parent_path() / "site.toml").string()
          : opt.site_path;
  SiteConfig site;
  if (auto error = load_site_config(site_path, site); error.has_value()) {
    err << "hs-fsw: " << *error << '\n';
    return ExitCode::kUsage;
  }
  // The navigation filter's tuning (docs/nav.md section 9), checked at startup.
  const std::string nav_path =
      opt.nav_path.empty()
          ? (std::filesystem::path(opt.vehicle_path).parent_path() / "nav.toml").string()
          : opt.nav_path;
  NavConfig nav;
  if (auto error = load_nav_config(nav_path, nav); error.has_value()) {
    err << "hs-fsw: " << *error << '\n';
    return ExitCode::kUsage;
  }
  nav::Params nav_params;
  if (auto error = nav::make_params(vehicle, site, nav, nav_params); error.has_value()) {
    err << "hs-fsw: " << *error << '\n';
    return ExitCode::kUsage;
  }
  FswConfig config;
  if (auto error = load_fsw_config(opt.config_path, config); error.has_value()) {
    err << "hs-fsw: " << *error << '\n';
    return ExitCode::kUsage;
  }
  if (auto error = check_fsw_against_vehicle(config, vehicle); error.has_value()) {
    err << "hs-fsw: " << opt.config_path << ": " << *error << '\n';
    return ExitCode::kUsage;
  }
  if (opt.handshake_timeout_s.has_value()) {
    config.executive.handshake_timeout_s = *opt.handshake_timeout_s;
  }
  if (opt.test_port && !opt.replica.has_value()) {
    err << "hs-fsw: --test-port needs --replica\n";
    return ExitCode::kUsage;
  }
  if (opt.voter_pid.has_value() && !opt.replica.has_value()) {
    err << "hs-fsw: --voter-pid needs --replica\n";
    return ExitCode::kUsage;
  }
  if (opt.replica.has_value()) {
    config.executive.lockstep_timeout_s = config.replica.lockstep_timeout_s;
  }
  std::vector<SequenceEntry> sequence;
  if (!opt.sequence_path.empty()) {
    if (auto error = load_command_sequence(opt.sequence_path, sequence); error.has_value()) {
      err << "hs-fsw: " << *error << '\n';
      return ExitCode::kUsage;
    }
  }

  out << "vehicle " << vehicle.name << ": dry " << vehicle.dry_mass_kg << " kg, propellant "
      << vehicle.propellant_kg << " kg, max thrust " << vehicle.max_thrust_n << " N\n"
      << "site " << site.name << ": " << site.pads.size() << " pads, launch pad "
      << static_cast<int>(site.launch_pad_id) << '\n'
      << "nav: lag " << nav.fusion.lag_frames << " frames, GNSS latency up to "
      << nav.fusion.max_gnss_latency_s << " s\n"
      << "sequence: " << sequence.size() << " commands, port base " << opt.port_base << '\n';
  if (opt.dry_run) {
    return ExitCode::kOk;
  }
  if (!opt.region_word.empty()) {
    // The X3 cases' targets (tools/sil/sil_triplex.py): a named field's word, from the
    // registered layout of this build.
    const std::string_view spec = opt.region_word;
    const std::size_t colon = spec.find(':');
    const auto region = parse_region(spec.substr(0, colon));
    const auto fc = std::make_unique<FlightComputer>(vehicle, config, nav_params, sequence, site);
    const auto word = colon == std::string_view::npos || !region.has_value()
                          ? std::nullopt
                          : region_word(*fc, *region, spec.substr(colon + 1));
    if (!word.has_value()) {
      err << "hs-fsw: unknown --region-word '" << spec << "'\n";
      return ExitCode::kUsage;
    }
    out << "region-word " << *word << '\n';
    return ExitCode::kOk;
  }
  if (opt.replica.has_value()) {
    if (auto error = die_with_voter(opt.voter_pid); error.has_value()) {
      err << "hs-fsw: " << *error << '\n';
      return ExitCode::kError;
    }
  }

  std::string error;
  const std::unique_ptr<UdpTransport> transport =
      opt.replica.has_value()
          ? UdpTransport::open_replica(opt.port_base, *opt.replica, opt.test_port, error)
          : UdpTransport::open(opt.port_base, error);
  if (!transport) {
    err << "hs-fsw: " << error << '\n';
    return ExitCode::kError;
  }
  // Large fixed-size state (the filter's epoch buffer among it) lives on the heap, allocated
  // once at init.
  const auto fc = std::make_unique<FlightComputer>(vehicle, config, nav_params, sequence, site);
  // The divert planner's thread and its stack, created here, before the loop
  // (docs/fsw/guidance.md, "Planner thread and handoff").
  if (!fc->start_planner_thread()) {
    err << "hs-fsw: cannot start the planner thread\n";
    return ExitCode::kError;
  }
  if (const int e = fc->land_at().divert().worker().nice_errno(); e != 0) {
    // The handoff does not depend on it, but the thread then competes with the loop at
    // the loop's own priority.
    err << "hs-fsw: planner thread niceness not applied (errno " << e << ")\n";
  }
  const SteadyClock clock;
  std::optional<ReplicaLink> replica;
  if (opt.replica.has_value()) {
    replica.emplace(*opt.replica);
    out << "replica " << static_cast<char>('A' + *opt.replica) << " (--replica "
        << static_cast<int>(*opt.replica) << ")" << (opt.test_port ? ", test port" : "") << '\n';
  }
  const auto exec = std::make_unique<Executive>(*fc, *transport, clock, config.executive,
                                                replica.has_value() ? &*replica : nullptr);
  out << "waiting for SimHello on 127.0.0.1:" << opt.port_base << '\n' << std::flush;

  const ExitCode code = exec->run();  // The real-time part: no allocation from here on.

  fc->stop_planner_thread();
  print_summary(*exec, *fc, code, out);
  return code;
}

}  // namespace hoverslam
