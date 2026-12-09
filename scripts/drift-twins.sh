#!/usr/bin/env bash
# FDIR-10's second clause (docs/fdir.md 3.7): fly the common-drift campaign, then each
# flight's fault-free twin (the same hs-sim seed, mission and configuration, no fault), and
# report the landing error the drift caused (from the twin's landing point) and the one from
# the pad, both over the drift accumulated since onset (tools/sil/drift_twins.py).
#
#   scripts/drift-twins.sh [--no-build] [--out DIR] [--jobs N] [--port-base P]
#
# Writes DIR/drift (the campaign, as the weekly workflow flies it) and DIR/report.md.
# Exit code: 0 the clause met, 1 not met, 2 usage error or a flight that did not fly.
set -euo pipefail
. "$(dirname "$0")/env.sh"
cd "$REPO_ROOT"

build=1 out=out/drift-twins jobs=4 port=41000
while [ $# -gt 0 ]; do
  case "$1" in
    --no-build) build=0 ;;
    --out) out="$2"; shift ;;
    --jobs) jobs="$2"; shift ;;
    --port-base) port="$2"; shift ;;
    *) echo "drift-twins.sh: unknown option $1" >&2; exit 2 ;;
  esac
  shift
done
campaign=tools/sil/campaigns/stage3/fdir_common_drift.toml
fsw_dir="$HS_BUILD_ROOT/fsw-faults"

cmd="scripts/drift-twins.sh --out $out --jobs $jobs --port-base $port"
fb=()
[ "$build" = 0 ] && fb=(--no-build)
rc=0
scripts/fdir-campaign.sh ${fb[@]+"${fb[@]}"} --campaign "$campaign" --jobs "$jobs" --port-base "$port" \
  --out "$out/drift" || rc=$?
if [ "$rc" -gt 1 ]; then exit "$rc"; fi
HS_MC_COMMAND="$cmd" exec python3 tools/sil/drift_twins.py --campaign "$campaign" --drift "$out/drift" \
  --fsw "${HS_FSW:-$fsw_dir/hs-fsw}" --sim "${HS_SIM:-$CARGO_TARGET_DIR/release/hs-sim}" \
  --jobs "$jobs" --port-base "$port" --out "$out"
