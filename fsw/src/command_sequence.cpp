#include "hoverslam/command_sequence.hpp"

#include <array>
#include <cstdint>
#include <exception>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <toml++/toml.hpp>

#include "hoverslam/command_handler.hpp"
#include "hoverslam/msgs/messages.hpp"

namespace hoverslam {
namespace {

struct OpcodeName {
  std::string_view name;
  msgs::CommandOpcode opcode;
};

constexpr std::array kOpcodes{
    OpcodeName{.name = "NOOP", .opcode = msgs::CommandOpcode::kNoop},
    OpcodeName{.name = "ARM", .opcode = msgs::CommandOpcode::kArm},
    OpcodeName{.name = "DISARM", .opcode = msgs::CommandOpcode::kDisarm},
    OpcodeName{.name = "LAUNCH", .opcode = msgs::CommandOpcode::kLaunch},
    OpcodeName{.name = "ABORT", .opcode = msgs::CommandOpcode::kAbort},
    OpcodeName{.name = "LAND_AT", .opcode = msgs::CommandOpcode::kLandAt},
};

std::optional<msgs::CommandOpcode> parse_opcode(std::string_view name) {
  for (const OpcodeName& entry : kOpcodes) {
    if (entry.name == name) {
      return entry.opcode;
    }
  }
  return std::nullopt;
}

/// Reads one [[command]] table. Returns an error message on failure.
std::optional<std::string> read_entry(const toml::table& table, SequenceEntry& out) {
  for (const auto& [key, value] : table) {
    const std::string_view k = key.str();
    if (k != "met_us" && k != "cmd_seq" && k != "opcode" && k != "target_altitude_m" &&
        k != "hover_duration_s" && k != "pad_id" && k != "wait_nav_nominal") {
      return "unknown key '" + std::string(k) + "'";
    }
  }
  const std::optional<std::int64_t> met = table.at_path("met_us").value_exact<std::int64_t>();
  if (!met.has_value() || *met < 0) {
    return std::string("'met_us' must be a non-negative integer");
  }
  const std::optional<std::int64_t> seq = table.at_path("cmd_seq").value_exact<std::int64_t>();
  if (!seq.has_value() || *seq < 0 || std::cmp_greater(*seq, UINT32_MAX)) {
    return std::string("'cmd_seq' must be an integer in [0, 2^32)");
  }
  const std::optional<std::string> name = table.at_path("opcode").value_exact<std::string>();
  const std::optional<msgs::CommandOpcode> opcode =
      name.has_value() ? parse_opcode(*name) : std::nullopt;
  if (!opcode.has_value()) {
    return std::string("'opcode' must be one of NOOP, ARM, DISARM, LAUNCH, ABORT, LAND_AT");
  }
  msgs::Command cmd{};
  cmd.cmd_seq = static_cast<std::uint32_t>(*seq);
  cmd.opcode = *opcode;
  if (const toml::node* alt = table.get("target_altitude_m"); alt != nullptr) {
    const std::optional<double> v = alt->value<double>();
    if (!v.has_value()) {
      return std::string("'target_altitude_m' must be a number");
    }
    cmd.target_altitude_m = static_cast<float>(*v);
  }
  if (const toml::node* dur = table.get("hover_duration_s"); dur != nullptr) {
    const std::optional<double> v = dur->value<double>();
    if (!v.has_value()) {
      return std::string("'hover_duration_s' must be a number");
    }
    cmd.hover_duration_s = static_cast<float>(*v);
  }
  if (const toml::node* pad = table.get("pad_id"); pad != nullptr) {
    const std::optional<std::int64_t> v = pad->value_exact<std::int64_t>();
    if (!v.has_value() || *v < 0 || *v > UINT8_MAX) {
      return std::string("'pad_id' must be an integer in [0, 255]");
    }
    cmd.pad_id = static_cast<std::uint8_t>(*v);
  }
  bool wait_nav_nominal = false;
  if (const toml::node* wait = table.get("wait_nav_nominal"); wait != nullptr) {
    const std::optional<bool> v = wait->value_exact<bool>();
    if (!v.has_value()) {
      return std::string("'wait_nav_nominal' must be true or false");
    }
    wait_nav_nominal = *v;
  }
  if (cmd.opcode == msgs::CommandOpcode::kLaunch &&
      (table.get("target_altitude_m") == nullptr || table.get("hover_duration_s") == nullptr)) {
    return std::string("LAUNCH needs target_altitude_m and hover_duration_s");
  }
  if (validate_arguments(cmd) != msgs::NackReason::kNone) {
    return std::string("arguments out of range or not allowed for ") + *name;
  }
  out.met_us = static_cast<std::uint64_t>(*met);
  out.wait_nav_nominal = wait_nav_nominal;
  out.command = cmd;
  return std::nullopt;
}

}  // namespace

std::optional<std::string> load_command_sequence(const std::string& path,
                                                 std::vector<SequenceEntry>& out) {
  toml::table root;
  try {
    root = toml::parse_file(path);
  } catch (const toml::parse_error& e) {
    return path + ": " + std::string(e.description()) + " (line " +
           std::to_string(e.source().begin.line) + ")";
  } catch (const std::exception& e) {
    return path + ": " + e.what();
  }
  for (const auto& [key, value] : root) {
    if (key.str() != "command") {
      return path + ": unknown top-level key '" + std::string(key.str()) + "'";
    }
  }
  std::vector<SequenceEntry> entries;
  if (const toml::node* node = root.get("command"); node != nullptr) {
    const toml::array* commands = node->as_array();
    if (commands == nullptr || !commands->is_array_of_tables()) {
      return path + ": 'command' must be an array of tables ([[command]])";
    }
    entries.reserve(commands->size());
    for (const toml::node& element : *commands) {
      SequenceEntry entry;
      if (auto error = read_entry(*element.as_table(), entry); error.has_value()) {
        return path + ": command " + std::to_string(entries.size() + 1) + ": " + *error;
      }
      if (!entries.empty()) {
        const SequenceEntry& prev = entries.back();
        if (entry.met_us < prev.met_us) {
          return path + ": command " + std::to_string(entries.size() + 1) +
                 ": entries must be sorted by met_us";
        }
        if (entry.command.cmd_seq <= prev.command.cmd_seq) {
          return path + ": command " + std::to_string(entries.size() + 1) +
                 ": cmd_seq must be strictly increasing";
        }
      }
      entries.push_back(entry);
    }
  }
  out = std::move(entries);
  return std::nullopt;
}

}  // namespace hoverslam
