#!/usr/bin/env bash
# The per-push stage-3 fault sample (docs/fdir.md section 7.1, docs/sil.md "sil-fdir"):
# build hs-fsw, its nav replay and the fault relay (RelWithDebInfo) and hs-sim (release),
# then fly tools/sil/sil_fdir.py: the catalogue cases S1-S14, S9c, L1-L5 and C1 on seed 1 and the
# three abort cases of section 4.5 on seeds 1-3, and the long-mission height cases H1-H4 of
# section 4.3 on seeds 1-2 (management off and on), simplex, and write report.md and
# results.json.
#
#   scripts/sil-fdir.sh [--no-build] [sil_fdir.py options...]   (--no-build may appear anywhere)
#   scripts/sil-fdir.sh --jobs 4 --out out/sil-fdir
#   scripts/sil-fdir.sh --cases S5,R6-DIVERT --out out/sil-fdir-s5
#
# Exit code: 0 every flight passed, 1 a flight failed, 2 usage error, 130 interrupted.
# Options are documented in tools/sil/sil_fdir.py (--help).
set -euo pipefail
. "$(dirname "$0")/env.sh"
cd "$REPO_ROOT"

build=1
args=()
for a in "$@"; do
  if [ "$a" = "--no-build" ]; then build=0; else args+=("$a"); fi
done

# The build tree of scripts/sil-faults.sh: hs-fsw, the relay (a test tool) and the replay.
fsw_dir="$HS_BUILD_ROOT/fsw-faults"
if [ "$build" = 1 ]; then
  cmake -S fsw -B "$fsw_dir" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo >/dev/null
  cmake --build "$fsw_dir" --target hs_fsw hs_fsw_fault_relay hs_fsw_nav_replay
  cargo build --release --locked -p hs-sim
fi

exec python3 tools/sil/sil_fdir.py \
  --fsw "$fsw_dir/hs-fsw" \
  --relay "$fsw_dir/tests/hs-fsw-fault-relay" \
  --replay "$fsw_dir/hs-fsw-nav-replay" \
  --sim "$CARGO_TARGET_DIR/release/hs-sim" \
  "${args[@]}"
