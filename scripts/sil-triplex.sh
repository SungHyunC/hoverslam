#!/usr/bin/env bash
# Triplex voter SIL cases (docs/fdir.md sections 6.3 and 7.4): build hs-fsw, hs-sim and
# hs-voter (release), then fly 3 precision-landing seeds in simplex and in triplex, and the
# channel-fault cases X1-X5 and X7 on the first seed, and write report.md + report.json.
#
#   scripts/sil-triplex.sh [--no-build] [sil_triplex.py options...]   (--no-build may appear anywhere)
#   scripts/sil-triplex.sh --jobs 4 --out out/sil-triplex
#
# Exit code: 0 every flight passed its gates (tools/sil/sil_triplex.py), 1 otherwise, 2 usage error.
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
  cmake -S fsw -B "$fsw_dir" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DHS_BUILD_TESTS=OFF >/dev/null
  cmake --build "$fsw_dir" --target hs-fsw
  cargo build --release --locked -p hs-sim -p hs-voter
fi

exec python3 tools/sil/sil_triplex.py \
  --fsw "$fsw_dir/hs-fsw" \
  --voter "$CARGO_TARGET_DIR/release/hs-voter" \
  --sim "$CARGO_TARGET_DIR/release/hs-sim" \
  "${args[@]}"
