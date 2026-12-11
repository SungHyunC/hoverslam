#!/usr/bin/env bash
# Builds what the media flights need, as the repository's own scripts do:
#   hs-fsw, hs-fsw-nav-replay, the fault relay  (RelWithDebInfo, scripts/sil-fdir.sh's tree)
#   hs-sim, hs-ground, hs-voter                 (release, --locked)
#   the dashboard                               (ground/web/dist, npm ci + npm run build)
set -euo pipefail
. "$(dirname "$0")/env.sh"
cd "$REPO_ROOT"

fsw_dir="$HS_BUILD_ROOT/fsw-faults"
build_folder_ok "$fsw_dir" build.sh || exit 2
cmake -S fsw -B "$fsw_dir" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo >/dev/null
cmake --build "$fsw_dir" --target hs_fsw hs_fsw_fault_relay hs_fsw_nav_replay
cargo build --release --locked -p hs-sim -p hs-ground -p hs-voter
(cd ground/web && npm ci --no-audit --no-fund --loglevel=error && npm run build --silent)
echo "build.sh: binaries in $fsw_dir and $CARGO_TARGET_DIR/release, dashboard in ground/web/dist" >&2
