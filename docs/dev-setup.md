# Development setup

Everything builds and tests on Linux. On Windows, use WSL 2 with Ubuntu 24.04;
GitHub Actions (`ubuntu-latest`) is the reference environment.

## Toolchain versions

| Tool | Version used | Source |
|---|---|---|
| g++ | 13.3 | Ubuntu 24.04 `build-essential` |
| CMake | 3.28 (minimum 3.25) | Ubuntu 24.04 |
| Ninja | 1.11 | Ubuntu 24.04 `ninja-build` |
| Python | 3.10 or newer (3.12 on Ubuntu 24.04), standard library only | Ubuntu 24.04 |
| Rust | stable (1.100 at bootstrap), minimal profile + rustfmt + clippy; MSRV 1.85 | rustup, user space |
| GoogleTest | 1.17.0 | CMake FetchContent |
| toml++ | 3.4.0 | CMake FetchContent |
| Node.js | 24 (Windows install is fine) | nodejs.org |
| Vite / TypeScript | 7.x / 5.9 | npm (lockfile) |
| clang-tidy | whatever `apt install clang-tidy` gives on ubuntu-latest | CI only by default |

## One-time setup in WSL

The C++ tools ship with Ubuntu 24.04 (`sudo apt install build-essential cmake
ninja-build git` if missing). Rust installs in user space, no sudo:

```sh
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs \
  | sh -s -- -y --profile minimal --default-toolchain stable -c rustfmt -c clippy
source ~/.cargo/env
rustc --version && cargo fmt --version && cargo clippy --version
```

`rust-toolchain.toml` pins the channel and components, so rustup picks the
right toolchain automatically inside the repo.

## Keep build outputs on the Linux filesystem

If the repository lives on the Windows drive (`/mnt/c/...`), compiling there is
slow because every file access crosses the 9P bridge. The scripts therefore put
all build outputs under `~/.cache/hoverslam/` on the Linux filesystem:

| Output | Location |
|---|---|
| CMake build trees | `$HS_BUILD_ROOT/fsw-<debug\|release\|asan\|asan-O0\|tidy>` |
| Cargo target dir | `$CARGO_TARGET_DIR` = `$HS_BUILD_ROOT/target` |

`HS_BUILD_ROOT` defaults to `~/.cache/hoverslam`; override it to move
everything. Even better for heavy work: clone the repository inside WSL
(`~/src/hoverslam`) and work there.

## Build and test each part

From the repository root inside WSL (or from Windows by prefixing
`wsl -d Ubuntu-24.04 -- bash -lc 'cd /mnt/c/path/to/hoverslam && <command>'`):

| Part | Command | What it does |
|---|---|---|
| Everything (no web, no tidy) | `scripts/check-all.sh` | msggen drift check, Rust, fsw debug + asan |
| Generated code | `scripts/msggen.sh` | regenerate from `interface/messages.toml` |
| Generated code (verify) | `scripts/msggen.sh --check` | exit 1 if any generated file is stale |
| Rust workspace | `scripts/rust.sh` | `cargo fmt --check`, `clippy -D warnings`, `cargo test` |
| fsw debug | `scripts/fsw.sh debug` | configure, build, ctest |
| fsw release | `scripts/fsw.sh release` | RelWithDebInfo |
| fsw ASan + UBSan | `scripts/fsw.sh asan` | `-DHS_SANITIZE=ON` (UBSan with `float-cast-overflow`), Debug at `-O1`, without `-Werror` (the script says why) |
| fsw ASan + UBSan at `-O0` | `scripts/fsw.sh asan-O0` | the same unoptimized, with `-Werror`; CI runs it weekly and on demand (`sanitizers-O0.yml`) |
| fsw TSan | `scripts/fsw.sh tsan` | `-DHS_TSAN=ON` (ThreadSanitizer: the divert planner's thread and its handoff, docs/fsw/guidance.md), Debug at `-O1`, without `-Werror` |
| fsw clang-tidy | `scripts/clang-tidy.sh` | needs `clang-tidy` (CI installs it) |
| SIL hover flights | `scripts/sil.sh --seeds 1-10 --jobs 4` | release hs-fsw + hs-sim in lockstep, report in `out/sil/` |
| SIL precision landing | `scripts/sil.sh --scenario sim/scenarios/precision_landing.toml --sequence config/sequences/precision_landing.toml --bounds tools/sil/precision_bounds.toml --seeds 1-10` | the `sil-precision` campaign; wind variants, results table, wind sweep, track plot and demo GIF in [sil.md](sil.md) |
| Live demo | `scripts/demo.sh` | hs-sim real time + hs-fsw + hs-ground, dashboard on :47280 ([demo.md](demo.md)) |

Plain commands, if you prefer them:

```sh
source scripts/env.sh                      # sets HS_BUILD_ROOT and CARGO_TARGET_DIR
cmake -S fsw -B $HS_BUILD_ROOT/fsw-debug -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build $HS_BUILD_ROOT/fsw-debug
ctest --test-dir $HS_BUILD_ROOT/fsw-debug --output-on-failure

cargo test --workspace
cargo run -p hs-sim -- --help
cargo run -p hs-ground -- --help
$HS_BUILD_ROOT/fsw-debug/hs-fsw --help
```

`fsw/CMakePresets.json` provides `debug`, `release` and `asan` presets for IDEs
(`cmake --preset asan`); they build into `fsw/build/<preset>`, which is
gitignored. The `asan` preset stays at `-O0` for the debugger.

## Web dashboard with Windows Node

The dashboard is plain Vite + TypeScript and does not need WSL. From PowerShell
or cmd on Windows:

```powershell
cd ground\web
npm ci          # first time, or after package-lock.json changes
npm run dev     # http://localhost:5173
npm run build   # type-check + production build into ground/web/dist
```

WSL 2 forwards `localhost`, so the dashboard in a Windows browser reaches
`hs-ground` running inside WSL on port 47280. Do not share one `node_modules`
between Windows and Linux Node: esbuild and rollup ship platform-specific
binaries. If you also build inside WSL, delete `node_modules` first.

## Running the processes (once implemented)

```sh
hs-fsw --sequence config/sequences/hover_demo.toml &   # deterministic commands
cargo run --release -p hs-sim -- --pacing afap         # CI-style run
cargo run --release -p hs-ground -- live               # live dashboard backend
```

See [icd.md](icd.md) for ports, pacing modes and exit codes.
