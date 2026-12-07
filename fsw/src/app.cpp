#include "hoverslam/app.hpp"

#include <exception>
#include <ostream>
#include <string>
#include <string_view>

#include <toml++/toml.hpp>

#include "hoverslam/msgs/messages.hpp"

namespace hoverslam {
namespace {

constexpr std::string_view kUsage =
    "usage: hs-fsw [options]\n"
    "\n"
    "hoverslam flight software (placeholder: the GNC loop is not implemented yet).\n"
    "\n"
    "options:\n"
    "  --vehicle <path>    vehicle parameters (default: config/vehicle.toml)\n"
    "  --sequence <path>   deterministic command sequence file (docs/icd.md)\n"
    "  --port-base <port>  base UDP port (default: 47100)\n"
    "  --dry-run           load the configuration, print a summary and exit\n"
    "  --version           print version and interface hashes\n"
    "  -h, --help          print this help\n";

void print_version(std::ostream& out) {
  out << "hs-fsw 0.1.0 protocol " << msgs::kProtocolVersion << " schema 0x" << std::hex
      << msgs::kSchemaHash << std::dec << '\n';
}

/// Parses the vehicle file and prints a few key values. Placeholder for the
/// real configuration loader.
ExitCode dry_run(const std::string& vehicle_path, std::ostream& out, std::ostream& err) {
  try {
    const toml::table vehicle = toml::parse_file(vehicle_path);
    const auto dry_kg = vehicle["mass"]["dry_kg"].value<double>();
    const auto prop_kg = vehicle["mass"]["propellant_kg"].value<double>();
    const auto thrust_n = vehicle["engine"]["max_thrust_n"].value<double>();
    if (!dry_kg.has_value() || !prop_kg.has_value() || !thrust_n.has_value()) {
      err << "hs-fsw: " << vehicle_path << ": missing mass or engine keys\n";
      return ExitCode::kUsage;
    }
    out << "vehicle " << vehicle["vehicle"]["name"].value_or(std::string_view{"?"})
        << ": dry " << *dry_kg << " kg, propellant " << *prop_kg << " kg, max thrust "
        << *thrust_n << " N\n";
    return ExitCode::kOk;
  } catch (const std::exception& e) {
    err << "hs-fsw: cannot load " << vehicle_path << ": " << e.what() << '\n';
    return ExitCode::kUsage;
  }
}

}  // namespace

ExitCode run(std::span<const std::string_view> args, std::ostream& out, std::ostream& err) {
  std::string vehicle_path = "config/vehicle.toml";
  bool dry = false;
  for (std::size_t i = 0; i < args.size(); ++i) {
    const std::string_view arg = args[i];
    const bool has_value = i + 1 < args.size();
    if (arg == "-h" || arg == "--help") {
      out << kUsage;
      return ExitCode::kOk;
    }
    if (arg == "--version") {
      print_version(out);
      return ExitCode::kOk;
    }
    if (arg == "--dry-run") {
      dry = true;
    } else if ((arg == "--vehicle" || arg == "--sequence" || arg == "--port-base") && has_value) {
      ++i;
      if (arg == "--vehicle") {
        vehicle_path = std::string(args[i]);
      }
    } else {
      err << "hs-fsw: unknown or incomplete option '" << arg << "'\n" << kUsage;
      return ExitCode::kUsage;
    }
  }

  print_version(out);
  if (dry) {
    return dry_run(vehicle_path, out, err);
  }
  out << "flight software not implemented yet; exiting\n";
  return ExitCode::kOk;
}

}  // namespace hoverslam
