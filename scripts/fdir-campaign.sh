#!/usr/bin/env bash
# Stage-3 Monte Carlo campaigns (docs/fdir.md section 7, docs/sil.md "Stage-3 campaigns"):
# build hs-fsw, its nav replay and the fault relay (RelWithDebInfo) and hs-sim (release), then
# fly a campaign of tools/sil/fdir_campaign.py and write results.md, results.json and
# summary.md. Rerunning the same command resumes; --flights K re-flies flight K by itself.
#
#   scripts/fdir-campaign.sh [--no-build] --campaign FILE [fdir_campaign.py options...]
#   scripts/fdir-campaign.sh --campaign tools/sil/campaigns/stage3/fdir_sensor_faults.toml --jobs 4
#   scripts/fdir-campaign.sh --campaign tools/sil/campaigns/stage3/fdir_sensor_faults.toml --flights 17 \
#     --out out/fdir-campaign/refly-17
#
# Exit code: 0 the campaign gate passed, 1 it failed, 2 usage error, 130 interrupted.
set -euo pipefail
. "$(dirname "$0")/env.sh"
cd "$REPO_ROOT"

build=1
args=()
for a in "$@"; do
  if [ "$a" = "--no-build" ]; then build=0; else args+=("$a"); fi
done

# The build tree of scripts/sil-faults.sh and scripts/sil-fdir.sh.
fsw_dir="$HS_BUILD_ROOT/fsw-faults"
if [ "$build" = 1 ]; then
  cmake -S fsw -B "$fsw_dir" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo >/dev/null
  cmake --build "$fsw_dir" --target hs_fsw hs_fsw_fault_relay hs_fsw_nav_replay
  cargo build --release --locked -p hs-sim
fi

# The report quotes the command that reproduces it.
cmd="scripts/fdir-campaign.sh"
for a in "$@"; do
  if [[ "$a" =~ ^[A-Za-z0-9_./=:,+@-]+$ ]]; then cmd+=" $a"; else cmd+=" $(printf '%q' "$a")"; fi
done
export HS_MC_COMMAND="$cmd"

exec python3 tools/sil/fdir_campaign.py \
  --fsw "${HS_FSW:-$fsw_dir/hs-fsw}" \
  --relay "${HS_RELAY:-$fsw_dir/tests/hs-fsw-fault-relay}" \
  --replay "${HS_REPLAY:-$fsw_dir/hs-fsw-nav-replay}" \
  --sim "${HS_SIM:-$CARGO_TARGET_DIR/release/hs-sim}" \
  ${args[@]+"${args[@]}"}
