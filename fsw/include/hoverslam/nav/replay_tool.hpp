#pragma once

// hs-fsw-nav-replay (docs/nav.md section 10.3): runs the navigation filter that hs-fsw flies
// (nav::NavFilter, the same compiled code) over a sensor replay log recorded with
// `hs-sim --record-sensors`, and writes a nav output file with implementation code 1.

#include <ostream>
#include <span>
#include <string_view>

#include "hoverslam/exit_code.hpp"

namespace hoverslam::nav {

/// Runs hs-fsw-nav-replay with the arguments after the program name. Exit codes: 0 success,
/// 1 the sensor log cannot be read or the output cannot be written, 2 usage or configuration
/// error.
[[nodiscard]] ExitCode run_replay(std::span<const std::string_view> args, std::ostream& out,
                                  std::ostream& err);

}  // namespace hoverslam::nav
