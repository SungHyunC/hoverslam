#!/usr/bin/env bash
# Regenerates every file in media/out from a clean checkout plus the weekly run's artifacts:
#
#   gh run download 48340606695 -D <run-dir> -n campaign-fdir_sensor_faults -n campaign-fdir_second_fault \
#     -n campaign-fdir_relay_faults -n campaign-fdir_control -n campaign-fdir_common_drift \
#     -n campaign-fdir_pad -n campaign-triplex -n voter-overhead
#   media/make_all.sh --run-dir <run-dir> [--port-base 30000] [--jobs 4] [--skip-setup] [--skip-build]
#
# Steps: pinned tools (setup.sh) -> the repository's builds (build.sh) -> the media flights
# (fly.py) -> FDIR-10's twin flights (scripts/drift-twins.sh) -> the renders (render.py, three
# in parallel) -> the dashboard captures (capture.py) -> data.json (data.py) -> the charts
# (charts.py) -> the drawn stills (stills.py) -> the video, its VTT and the storyboard (video.py).
#
# Ports: everything stays within port-base .. port-base+1599 (the defaults: 30000-31599); any
# base from 1024 to 63936 works. The flights use base (base+1000 for the real-time station),
# the twins base with 4 jobs of 400 ports each, the captures base+1200. Run nothing else on
# those ports meanwhile.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"

run_dir="" port=30000 jobs=4 setup=1 build=1
while [ $# -gt 0 ]; do
  case "$1" in
    --run-dir) run_dir="$2"; shift ;;
    --port-base) port="$2"; shift ;;
    --jobs) jobs="$2"; shift ;;
    --skip-setup) setup=0 ;;
    --skip-build) build=0 ;;
    -h|--help) sed -n '2,17p' "$0"; exit 0 ;;
    *) echo "make_all.sh: unknown option $1" >&2; exit 2 ;;
  esac
  shift
done
[ -n "$run_dir" ] || { echo "make_all.sh: --run-dir is required (gh run download 48340606695 -D DIR)" >&2; exit 2; }
for f in campaign-fdir_sensor_faults campaign-fdir_second_fault campaign-fdir_relay_faults campaign-fdir_control          campaign-fdir_common_drift campaign-fdir_pad campaign-triplex voter-overhead; do
  [ -f "$run_dir/$f/results.json" ] || { echo "make_all.sh: $run_dir/$f/results.json is missing (run 48340606695's artifact $f)" >&2; exit 2; }
done
[ "$jobs" -ge 1 ] && [ "$jobs" -le 4 ] || { echo "make_all.sh: --jobs must be 1-4" >&2; exit 2; }
[ "$port" -ge 1024 ] && [ "$((port + 1599))" -le 65535 ] || { echo "make_all.sh: --port-base must be 1024-63936 (it uses base .. base+1599)" >&2; exit 2; }
run_dir="$(cd "$run_dir" && pwd)"

[ "$setup" = 1 ] && "$here/setup.sh"
. "$here/env.sh"
[ "$build" = 1 ] && "$here/build.sh"

work="$MEDIA_CACHE/work"
out="$here/out"
mkdir -p "$work" "$out"
step() { echo "== make_all.sh: $*" >&2; }

step "flights"
"$MEDIA_PY" "$here/fly.py" --work "$work" --port-base "$port" --jobs "$jobs"

step "FDIR-10 twin flights"
rm -f "$work/drift-twins/results.json"
rc=0
(cd "$REPO_ROOT" && scripts/drift-twins.sh --no-build --jobs "$jobs" --port-base "$port" --out "$work/drift-twins") || rc=$?
# 0: the clause met. 1 with a fresh results.json: the clause not met, still a result to show
# (drift_twins.py writes it just before that exit). Anything else, or 1 without it (a crash), fails.
if [ "$rc" -ne 0 ] && ! { [ "$rc" -eq 1 ] && [ -f "$work/drift-twins/results.json" ]; }; then
  echo "make_all.sh: drift-twins.sh failed (exit $rc), see $work/drift-twins" >&2; exit 1
fi

step "renders"
pids=()
for w in crosswind s7 x1; do
  "$MEDIA_PY" "$here/render.py" --work "$work" --out "$out" --only "$w" > "$work/render-$w.log" 2>&1 & pids+=($!)
done
for p in "${pids[@]}"; do
  if ! wait "$p"; then
    for q in "${pids[@]}"; do kill "$q" 2>/dev/null || true; done   # the other renders, by their own PIDs
    wait 2>/dev/null || true
    echo "make_all.sh: a render failed, see $work/render-*.log" >&2; exit 1
  fi
done

step "ground station captures"
"$MEDIA_PY" "$here/capture.py" --work "$work" --out "$out" --port-base "$((port + 1200))"

step "data.json, charts, stills, video"
"$MEDIA_PY" "$here/data.py" --run-dir "$run_dir" --work "$work" --out "$out"
"$MEDIA_PY" "$here/charts.py" --out "$out"
"$MEDIA_PY" "$here/stills.py" --out "$out"
"$MEDIA_PY" "$here/video.py" --out "$out"
step "done: $(cd "$out" && find . -type f | wc -l) files in media/out"
