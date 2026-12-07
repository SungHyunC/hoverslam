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
};

}  // namespace hoverslam
