#!/usr/bin/env bash
# Software-in-the-loop campaigns: build hs-fsw and hs-sim (release), then fly
# hs-fsw --sequence <sequence> (default config/sequences/hover_demo.toml)
# against hs-sim --scenario <scenario> (default sim/scenarios/hover.toml) at
# afap pacing for each seed and write report.json + report.md (docs/sil.md).
#
#   scripts/sil.sh [--no-build] [hs_sil.py options...]   (--no-build may appear anywhere)
#   scripts/sil.sh --seeds 1-10 --jobs 4 --out out/sil
#   scripts/sil.sh --scenario sim/scenarios/precision_landing.toml \
#     --sequence config/sequences/precision_landing.toml \
#     --bounds tools/sil/precision_bounds.toml --seeds 1-10 --out out/sil-precision
#
# Exit code: 0 every run passed, 1 at least one failed, 2 usage error.
# Options are documented in tools/sil/hs_sil.py (--help).
set -euo pipefail
. "$(dirname "$0")/env.sh"
cd "$REPO_ROOT"

build=1
args=()
for a in "$@"; do
  if [ "$a" = "--no-build" ]; then build=0; else args+=("$a"); fi
done

fsw_dir="$HS_BUILD_ROOT/fsw-sil"
if [ "$build" = 1 ]; then
  # Release build of the executable only; the test suite has its own jobs.
  cmake -S fsw -B "$fsw_dir" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DHS_BUILD_TESTS=OFF >/dev/null
  cmake --build "$fsw_dir" --target hs-fsw
  cargo build --release --locked -p hs-sim
fi

# The report quotes the command that reproduces it.
cmd="scripts/sil.sh"
for a in "$@"; do
  if [[ "$a" =~ ^[A-Za-z0-9_./=:,+@-]+$ ]]; then cmd+=" $a"; else cmd+=" $(printf '%q' "$a")"; fi
done
export HS_SIL_COMMAND="$cmd"

exec python3 tools/sil/hs_sil.py \
  --fsw "$fsw_dir/hs-fsw" \
  --sim "$CARGO_TARGET_DIR/release/hs-sim" \
  ${args[@]+"${args[@]}"}
