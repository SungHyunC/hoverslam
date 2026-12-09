#!/usr/bin/env bash
# The stage-3 triplex campaign (docs/fdir.md section 7.1, tools/sil/triplex_campaign.py): build
# hs-fsw (RelWithDebInfo), hs-sim and hs-voter (release), then fly channel faults X1-X4 at drawn
# ticks, each against the simplex flight of its seed, and write results.md and results.json.
#
#   scripts/triplex-campaign.sh [--no-build] [triplex_campaign.py options...]
#   scripts/triplex-campaign.sh --jobs 4 --out out/triplex-campaign
#   scripts/triplex-campaign.sh --flights 17 --out out/triplex-campaign/refly
#
# Exit code: 0 every flight passed, 1 a flight failed, 2 usage error, 130 interrupted.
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

cmd="scripts/triplex-campaign.sh"
for a in "$@"; do
  if [[ "$a" =~ ^[A-Za-z0-9_./=:,+@-]+$ ]]; then cmd+=" $a"; else cmd+=" $(printf '%q' "$a")"; fi
done
export HS_MC_COMMAND="$cmd"

exec python3 tools/sil/triplex_campaign.py \
  --fsw "${HS_FSW:-$fsw_dir/hs-fsw}" \
  --voter "${HS_VOTER:-$CARGO_TARGET_DIR/release/hs-voter}" \
  --sim "${HS_SIM:-$CARGO_TARGET_DIR/release/hs-sim}" \
  ${args[@]+"${args[@]}"}
