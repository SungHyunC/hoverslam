# fsw: flight software (C++20)

Stage 1: the complete 100 Hz GNC loop for the hover demo. It covers the lockstep
executive, flight modes, estimation, guidance, control, FDIR, telemetry and commanding.
Design, test map and measured numbers are in **[docs/fsw/README.md](../docs/fsw/README.md)**.

| Path | Contents |
|---|---|
| `include/hoverslam/msgs/` | Generated packet codecs (do not edit; see `interface/messages.toml`) |
| `include/hoverslam/` | Public headers of the fsw core library (one per module) |
| `src/` | Implementation (`hs_fsw_core` library and the `hs-fsw` executable) |
| `config/fsw.toml` | Controller gains, guidance profile, fault thresholds, timeouts |
| `tests/` | GoogleTest suite, allocation test, stand-in simulator, SIL smoke script |
| `tests/support/` | Test plant (6-DOF), fakes for transport and clock, repo config helpers |
| `tests/generated/` | Golden vectors from msggen |
| `cmake/` | Warning policy and pinned dependencies |

Build: `scripts/fsw.sh [debug|release|asan]` from the repository root. Rules: C++20,
`-Wall -Wextra -Wpedantic -Werror` (plus conversions and shadowing), clang-tidy clean,
no heap allocation or exceptions inside the GNC loop after init (proven by
`NoAllocation.*`).
