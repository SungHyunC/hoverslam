#!/usr/bin/env bash
# Run clang-tidy on fsw sources using the compile database of a debug build.
# Needs clang-tidy on PATH (CI installs it; not available in the default WSL setup).
set -euo pipefail
. "$(dirname "$0")/env.sh"
build_dir="$HS_BUILD_ROOT/fsw-tidy"
cmake -S "$REPO_ROOT/fsw" -B "$build_dir" -G Ninja -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DHS_BUILD_TESTS=OFF
mapfile -t sources < <(cd "$REPO_ROOT" && git ls-files 'fsw/src/*.cpp')
cd "$REPO_ROOT"
clang-tidy -p "$build_dir" --quiet --warnings-as-errors='*' "${sources[@]}"
