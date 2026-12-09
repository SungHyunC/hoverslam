#!/usr/bin/env bash
# The voter overhead in real time (docs/fdir.md section 7.5, tools/sil/voter_overhead.py): build
# hs-fsw (RelWithDebInfo), hs-sim and hs-voter (release), then fly the precision landing in real
# time, simplex and triplex, one flight at a time, and report the added round trip per cycle.
#
#   scripts/voter-overhead.sh [--no-build] [voter_overhead.py options...]
#   scripts/voter-overhead.sh --seeds 1-10 --out out/voter-overhead
#
# Exit code: 0 every flight landed and passed, 1 otherwise, 2 usage error.
set -euo pipefail
. "$(dirname "$0")/env.sh"
cd "$REPO_ROOT"

build=1
args=()
for a in "$@"; do
  if [ "$a" = "--no-build" ]; then build=0; else args+=("$a"); fi
done

# The build tree of scripts/sil-triplex.sh.
fsw_dir="$HS_BUILD_ROOT/fsw-sil"
if [ "$build" = 1 ]; then
  cmake -S fsw -B "$fsw_dir" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DHS_BUILD_TESTS=OFF >/dev/null
  cmake --build "$fsw_dir" --target hs-fsw
  cargo build --release --locked -p hs-sim -p hs-voter
fi

cmd="scripts/voter-overhead.sh"
for a in "$@"; do
  if [[ "$a" =~ ^[A-Za-z0-9_./=:,+@-]+$ ]]; then cmd+=" $a"; else cmd+=" $(printf '%q' "$a")"; fi
done
export HS_MC_COMMAND="$cmd"

exec python3 tools/sil/voter_overhead.py \
  --fsw "${HS_FSW:-$fsw_dir/hs-fsw}" \
  --voter "${HS_VOTER:-$CARGO_TARGET_DIR/release/hs-voter}" \
  --sim "${HS_SIM:-$CARGO_TARGET_DIR/release/hs-sim}" \
  ${args[@]+"${args[@]}"}
