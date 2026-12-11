#!/usr/bin/env bash
# Builds what the media flights need, as the repository's own scripts do:
#   hs-fsw, hs-fsw-nav-replay, the fault relay  (RelWithDebInfo, scripts/sil-fdir.sh's tree)
#   hs-sim, hs-ground, hs-voter                 (release, --locked)
#   the dashboard                               (ground/web/dist, npm ci + npm run build)
set -euo pipefail
. "$(dirname "$0")/env.sh"
cd "$REPO_ROOT"

fsw_dir="$HS_BUILD_ROOT/fsw-faults"
# A build folder configured from another checkout: CMake would stop with "does not match the source";
# say what to do instead. (env.sh keeps one folder per checkout unless HS_BUILD_ROOT is set.)
if [ -f "$fsw_dir/CMakeCache.txt" ]; then
  was="$(sed -n 's/^CMAKE_HOME_DIRECTORY:INTERNAL=//p' "$fsw_dir/CMakeCache.txt")"
  now="$(cd -P fsw && pwd -P)"
  if [ -n "$was" ] && [ "$(cd -P "$was" 2>/dev/null && pwd -P || echo "$was")" != "$now" ]; then
    echo "build.sh: $fsw_dir was configured for $was, not for this checkout ($now)." >&2
    echo "build.sh: unset HS_BUILD_ROOT (env.sh then uses one build folder per checkout), point it elsewhere, or delete $fsw_dir." >&2
    exit 2
  fi
fi
cmake -S fsw -B "$fsw_dir" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo >/dev/null
cmake --build "$fsw_dir" --target hs_fsw hs_fsw_fault_relay hs_fsw_nav_replay
cargo build --release --locked -p hs-sim -p hs-ground -p hs-voter
(cd ground/web && npm ci --no-audit --no-fund --loglevel=error && npm run build --silent)
echo "build.sh: binaries in $fsw_dir and $CARGO_TARGET_DIR/release, dashboard in ground/web/dist" >&2
