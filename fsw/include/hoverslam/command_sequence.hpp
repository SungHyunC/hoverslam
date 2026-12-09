#pragma once

// Deterministic command injection (docs/icd.md, section 8.3): a TOML file of commands keyed
// to mission elapsed time, loaded and validated at init, fed into the normal command handler
// with cmd_source = SEQUENCE when the cycle's MET reaches each entry.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/state_access.hpp"

namespace hoverslam {

struct SequenceEntry {
  std::uint64_t met_us = 0;
  /// Also wait until nav_status is NOMINAL (key `wait_nav_nominal`); later entries wait too.
  bool wait_nav_nominal = false;
  msgs::Command command;
};

/// Loads a sequence file. Rejects unsorted MET, non-increasing cmd_seq, unknown opcodes or
/// keys, and arguments that fail validate_arguments(). Returns an error message on failure.
[[nodiscard]] std::optional<std::string> load_command_sequence(const std::string& path,
                                                               std::vector<SequenceEntry>& out);

/// Walks a loaded sequence in MET order. Holds a view; the entries must outlive it.
class SequenceCursor {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  SequenceCursor() = default;
  explicit SequenceCursor(std::span<const SequenceEntry> entries) noexcept : entries_(entries) {}

  /// Next entry due at `met_us` (met_us >= entry.met_us and, for an entry that waits for it,
  /// `nav_nominal`), advancing past it; nullopt if none.
  [[nodiscard]] std::optional<msgs::Command> next_due(std::uint64_t met_us,
                                                      bool nav_nominal = true) noexcept {
    if (index_ >= entries_.size()) {
      return std::nullopt;
    }
    const SequenceEntry& entry = entries_.subspan(index_).front();
    if (entry.met_us > met_us || (entry.wait_nav_nominal && !nav_nominal)) {
      return std::nullopt;
    }
    ++index_;
    return entry.command;
  }
  [[nodiscard]] std::size_t remaining() const noexcept { return entries_.size() - index_; }
  [[nodiscard]] std::size_t size() const noexcept { return entries_.size(); }

 private:
  std::span<const SequenceEntry> entries_;
  std::size_t index_ = 0;
};

}  // namespace hoverslam
