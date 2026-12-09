#!/usr/bin/env bash
# Monte Carlo SIL campaigns: build hs-fsw, hs-fsw-fault-relay and hs-sim (release), then fly
# a seeded campaign of tools/sil/montecarlo.py and write results.md, results.json and
# summary.md (docs/sil.md, "Monte Carlo"). Rerunning the same command resumes an
# interrupted campaign; --flights K re-flies flight K by itself.
#
#   scripts/montecarlo.sh [--no-build] --campaign FILE [montecarlo.py options...]
#   scripts/montecarlo.sh --campaign tools/sil/campaigns/precision_nominal.toml --jobs 4
#   scripts/montecarlo.sh --campaign tools/sil/campaigns/precision_relay_faults.toml --flights 17 \
#     --out out/montecarlo/refly-17
#
# Exit code: 0 the campaign gate passed, 1 it failed, 2 usage error, 130 interrupted.
# Options are documented in tools/sil/montecarlo.py (--help).
set -euo pipefail
. "$(dirname "$0")/env.sh"
cd "$REPO_ROOT"

build=1
args=()
for a in "$@"; do
  if [ "$a" = "--no-build" ]; then build=0; else args+=("$a"); fi
done

# The same build tree as scripts/sil-faults.sh: hs-fsw and the relay (a test tool).
fsw_dir="$HS_BUILD_ROOT/fsw-faults"
if [ "$build" = 1 ]; then
  cmake -S fsw -B "$fsw_dir" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo >/dev/null
  cmake --build "$fsw_dir" --target hs_fsw hs_fsw_fault_relay
  cargo build --release --locked -p hs-sim
fi

# The report quotes the command that reproduces it.
cmd="scripts/montecarlo.sh"
for a in "$@"; do
  if [[ "$a" =~ ^[A-Za-z0-9_./=:,+@-]+$ ]]; then cmd+=" $a"; else cmd+=" $(printf '%q' "$a")"; fi
done
export HS_MC_COMMAND="$cmd"

exec python3 tools/sil/montecarlo.py \
  --fsw "$fsw_dir/hs-fsw" \
  --sim "$CARGO_TARGET_DIR/release/hs-sim" \
  --relay "$fsw_dir/tests/hs-fsw-fault-relay" \
  ${args[@]+"${args[@]}"}
