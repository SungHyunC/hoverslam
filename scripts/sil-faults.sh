#!/usr/bin/env bash
# Software-in-the-loop sensor-fault cases: build hs-fsw, hs-fsw-fault-relay and hs-sim
# (release), then fly every case of fsw/tests/sil_faults.py for each seed with the relay
# between hs-sim and hs-fsw, and write report.md + results.json and, per run, the frames fsw
# received as <case>-seed-<n>.hssens (docs/nav.md section 10.1).
#
#   scripts/sil-faults.sh [--no-build] [sil_faults.py options...]   (--no-build may appear anywhere)
#   scripts/sil-faults.sh --seeds 1-3 --jobs 4 --out out/sil-faults
#
# Exit code: 0 every run touched down inside hs-sim's limits without HARD_IMPACT or IMPACT_*, 1 otherwise,
# 2 usage error. Options are documented in fsw/tests/sil_faults.py (--help).
set -euo pipefail
. "$(dirname "$0")/env.sh"
cd "$REPO_ROOT"

build=1
args=()
for a in "$@"; do
  if [ "$a" = "--no-build" ]; then build=0; else args+=("$a"); fi
done

fsw_dir="$HS_BUILD_ROOT/fsw-faults"
if [ "$build" = 1 ]; then
  # Release build of hs-fsw and of the relay, a test tool (so the tests are configured too).
  cmake -S fsw -B "$fsw_dir" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo >/dev/null
  cmake --build "$fsw_dir" --target hs_fsw hs_fsw_fault_relay
  cargo build --release --locked -p hs-sim
fi

exec python3 fsw/tests/sil_faults.py \
  --fsw "$fsw_dir/hs-fsw" \
  --relay "$fsw_dir/tests/hs-fsw-fault-relay" \
  --sim "$CARGO_TARGET_DIR/release/hs-sim" \
  "${args[@]}"
