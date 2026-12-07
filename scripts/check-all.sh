#!/usr/bin/env bash
# Everything CI runs that works in the default WSL setup (no clang-tidy, no npm).
set -euo pipefail
here="$(dirname "$0")"
"$here/msggen.sh" --check
"$here/rust.sh"
"$here/fsw.sh" debug
"$here/fsw.sh" asan
echo "all checks passed"
