#!/usr/bin/env bash
# Configure, build and test the C++ flight software out of tree.
#   scripts/fsw.sh [debug|release|clang|asan|asan-O0|tsan]   (default: debug)
# Build directory: $HS_BUILD_ROOT/fsw-<config> (default ~/.cache/hoverslam/fsw-<config>).
set -euo pipefail
. "$(dirname "$0")/env.sh"
config="${1:-debug}"
run=()  # prefix for the commands that execute fsw binaries (the build runs gtest discovery)
build_dir="$HS_BUILD_ROOT/fsw-$config"
case "$config" in
  debug) args=(-DCMAKE_BUILD_TYPE=Debug) ;;
  release) args=(-DCMAKE_BUILD_TYPE=RelWithDebInfo) ;;
  clang)
    # The release build with Clang instead of GCC: the second C++ compiler behind FDIR-2's
    # "bit-identical" (the management vector replays bit for bit, -ffp-contract=off). CC and
    # CXX override the compilers (default clang and clang++).
    args=(-DCMAKE_BUILD_TYPE=RelWithDebInfo "-DCMAKE_C_COMPILER=${CC:-clang}"
          "-DCMAKE_CXX_COMPILER=${CXX:-clang++}")
    ;;
  asan)
    # Debug keeps the asserts. -O1, as ASan's documentation advises for speed (HS_SANITIZE
    # adds -fno-omit-frame-pointer for the stack traces): at -O0 the tests took 16 min of the
    # CI job's 17.6. No -Werror: optimized, GCC warns falsely under the sanitizers
    # (-Wmaybe-uninitialized in <regex>, -Wmismatched-new-delete on the allocation test's
    # operators), and its manual advises against -Werror with sanitizers. The debug and
    # release builds keep -Werror.
    args=(-DCMAKE_BUILD_TYPE=Debug -DHS_SANITIZE=ON -DHS_WERROR=OFF
          "-DCMAKE_CXX_FLAGS_DEBUG=-g -O1")
    export ASAN_OPTIONS="detect_leaks=1:abort_on_error=1"
    export UBSAN_OPTIONS="print_stacktrace=1:halt_on_error=1"
    ;;
  asan-O0)
    # The same unoptimized (CMake's Debug flags) and with -Werror, as asan was before -O1:
    # -O1 can fold away undefined behaviour that -O0 traps, such as an unused overflowing
    # conversion. CI runs it weekly and on demand (.github/workflows/sanitizers-O0.yml).
    args=(-DCMAKE_BUILD_TYPE=Debug -DHS_SANITIZE=ON)
    export ASAN_OPTIONS="detect_leaks=1:abort_on_error=1"
    export UBSAN_OPTIONS="print_stacktrace=1:halt_on_error=1"
    ;;
  tsan)
    # ThreadSanitizer: the divert planner's thread and its handoff with the loop
    # (docs/fsw/guidance.md, "Planner thread and handoff"). Every test runs, the threaded
    # planner tests and the SIL smoke flight (hs-fsw with its planner thread) among them.
    # Debug keeps the asserts; -O1 for speed, without -Werror as for asan.
    args=(-DCMAKE_BUILD_TYPE=Debug -DHS_TSAN=ON -DHS_WERROR=OFF "-DCMAKE_CXX_FLAGS_DEBUG=-g -O1")
    export TSAN_OPTIONS="halt_on_error=1:second_deadlock_stack=1"
    # GCC's ThreadSanitizer stops at startup ("unexpected memory mapping") on kernels with
    # high mmap randomization (vm.mmap_rnd_bits 32); without ASLR it runs.
    run=(setarch "$(uname -m)" -R)
    ;;
  *) echo "usage: $0 [debug|release|clang|asan|asan-O0|tsan]" >&2; exit 2 ;;
esac
cmake -S "$REPO_ROOT/fsw" -B "$build_dir" -G Ninja "${args[@]}"
"${run[@]}" cmake --build "$build_dir"
"${run[@]}" ctest --test-dir "$build_dir" --output-on-failure -j "$(nproc)"
