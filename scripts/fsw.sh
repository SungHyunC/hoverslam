#!/usr/bin/env bash
# Configure, build and test the C++ flight software out of tree.
#   scripts/fsw.sh [debug|release|asan|asan-O0]   (default: debug)
# Build directory: $HS_BUILD_ROOT/fsw-<config> (default ~/.cache/hoverslam/fsw-<config>).
set -euo pipefail
. "$(dirname "$0")/env.sh"
config="${1:-debug}"
build_dir="$HS_BUILD_ROOT/fsw-$config"
case "$config" in
  debug) args=(-DCMAKE_BUILD_TYPE=Debug) ;;
  release) args=(-DCMAKE_BUILD_TYPE=RelWithDebInfo) ;;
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
  *) echo "usage: $0 [debug|release|asan|asan-O0]" >&2; exit 2 ;;
esac
cmake -S "$REPO_ROOT/fsw" -B "$build_dir" -G Ninja "${args[@]}"
cmake --build "$build_dir"
ctest --test-dir "$build_dir" --output-on-failure -j "$(nproc)"
