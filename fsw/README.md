# fsw: flight software (C++20)

Status: placeholder. `hs-fsw` parses its options, can load `config/vehicle.toml`
(`--dry-run`) and exits. The GNC loop, mode state machine, FDIR, telemetry and
command handling arrive in stage 1.

| Path | Contents |
|---|---|
| `include/hoverslam/msgs/` | Generated packet codecs (do not edit; see `interface/messages.toml`) |
| `include/hoverslam/` | Public headers of the fsw core library |
| `src/` | Implementation (`hs_fsw_core` library and `hs-fsw` executable) |
| `tests/` | GoogleTest suite; `tests/generated/` holds the golden vectors |
| `cmake/` | Warning policy and pinned dependencies |

Build: `scripts/fsw.sh [debug|release|asan]` from the repository root. Rules:
C++20, `-Wall -Wextra -Wpedantic -Werror` (plus conversions and shadowing),
clang-tidy clean, no heap allocation or exceptions inside the GNC loop after init.
