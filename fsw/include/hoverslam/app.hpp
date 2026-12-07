#pragma once

#include <cstdint>
#include <iosfwd>
#include <span>
#include <string_view>

namespace hoverslam {

/// Process exit codes of hs-fsw (see docs/icd.md, "Exit codes").
enum class ExitCode : std::uint8_t {
  kOk = 0,
  kError = 1,
  kUsage = 2,
  kHandshakeTimeout = 3,
  kLockstepTimeout = 4,
  kInterfaceMismatch = 5,
};

/// Entry point of the flight software process, separated from main() for testing.
/// `args` excludes the program name. Output goes to `out`, diagnostics to `err`.
[[nodiscard]] ExitCode run(std::span<const std::string_view> args, std::ostream& out,
                           std::ostream& err);

}  // namespace hoverslam
