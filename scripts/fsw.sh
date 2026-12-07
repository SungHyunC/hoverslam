#!/usr/bin/env bash
# Configure, build and test the C++ flight software out of tree.
#   scripts/fsw.sh [debug|release|asan]   (default: debug)
# Build directory: $HS_BUILD_ROOT/fsw-<config> (default ~/.cache/hoverslam/fsw-<config>).
set -euo pipefail
. "$(dirname "$0")/env.sh"
config="${1:-debug}"
build_dir="$HS_BUILD_ROOT/fsw-$config"
case "$config" in
  debug) args=(-DCMAKE_BUILD_TYPE=Debug) ;;
  release) args=(-DCMAKE_BUILD_TYPE=RelWithDebInfo) ;;
  asan)
    args=(-DCMAKE_BUILD_TYPE=Debug -DHS_SANITIZE=ON)
    export ASAN_OPTIONS="detect_leaks=1:abort_on_error=1"
    export UBSAN_OPTIONS="print_stacktrace=1:halt_on_error=1"
    ;;
  *) echo "usage: $0 [debug|release|asan]" >&2; exit 2 ;;
esac
cmake -S "$REPO_ROOT/fsw" -B "$build_dir" -G Ninja "${args[@]}"
cmake --build "$build_dir"
ctest --test-dir "$build_dir" --output-on-failure -j "$(nproc)"
