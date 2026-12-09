#pragma once

#include <cstdint>

namespace hoverslam {

/// Process exit codes of hs-fsw (see docs/icd.md, "Exit codes").
enum class ExitCode : std::uint8_t {
  kOk = 0,
  kError = 1,
  kUsage = 2,
  kHandshakeTimeout = 3,
  kLockstepTimeout = 4,
  kInterfaceMismatch = 5,
  kSelfHalt = 8,  ///< Triplex replica: a non-finite command or state (docs/fdir.md section 5.5).
};

}  // namespace hoverslam
