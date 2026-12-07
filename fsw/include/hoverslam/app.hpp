#pragma once

#include <cstdint>
#include <iosfwd>
#include <span>
#include <string_view>

#include "hoverslam/exit_code.hpp"

namespace hoverslam {

/// Entry point of the flight software process, separated from main() for testing.
/// `args` excludes the program name. Output goes to `out`, diagnostics to `err`.
[[nodiscard]] ExitCode run(std::span<const std::string_view> args, std::ostream& out,
                           std::ostream& err);

}  // namespace hoverslam
