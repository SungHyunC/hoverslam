#!/usr/bin/env bash
# Regenerates every file in media/out from a clean checkout plus the weekly run's artifacts:
#
#   gh run download 48340606695 -D <run-dir>
#   media/make_all.sh --run-dir <run-dir> [--port-base 30000] [--jobs 4] [--skip-setup] [--skip-build]
#
# Steps: pinned tools (setup.sh) -> the repository's builds (build.sh) -> the media flights
# (fly.py) -> FDIR-10's twin flights (scripts/drift-twins.sh) -> the renders (render.py, three
# in parallel) -> the dashboard captures (capture.py) -> data.json (data.py) -> the charts
# (charts.py) -> the drawn stills (stills.py) -> the video, its VTT and the storyboard (video.py).
#
# Ports: everything stays within port-base .. port-base+1599 (the defaults: 30000-31599). The
# flights use base (base+1000 for the real-time station), the twins base with 4 jobs of 400
# ports each, the captures base+1200. Run nothing else on those ports meanwhile.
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
    -h|--help) sed -n '2,14p' "$0"; exit 0 ;;
    *) echo "make_all.sh: unknown option $1" >&2; exit 2 ;;
  esac
  shift
done
[ -n "$run_dir" ] || { echo "make_all.sh: --run-dir is required (gh run download 48340606695 -D DIR)" >&2; exit 2; }
[ -d "$run_dir/campaign-fdir_sensor_faults" ] || { echo "make_all.sh: $run_dir is not run 48340606695's artifacts" >&2; exit 2; }
[ "$jobs" -ge 1 ] && [ "$jobs" -le 4 ] || { echo "make_all.sh: --jobs must be 1-4" >&2; exit 2; }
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
rc=0
(cd "$REPO_ROOT" && scripts/drift-twins.sh --no-build --jobs "$jobs" --port-base "$port" --out "$work/drift-twins") || rc=$?
[ "$rc" -le 1 ] || exit "$rc"   # 1 = the clause not met: still a result to show

step "renders"
pids=()
for w in crosswind s7 x1; do
  "$MEDIA_PY" "$here/render.py" --work "$work" --out "$out" --only "$w" > "$work/render-$w.log" 2>&1 & pids+=($!)
done
for p in "${pids[@]}"; do wait "$p" || { echo "make_all.sh: a render failed, see $work/render-*.log" >&2; exit 1; }; done

step "ground station captures"
"$MEDIA_PY" "$here/capture.py" --work "$work" --out "$out" --port-base "$((port + 1200))"

step "data.json, charts, stills, video"
"$MEDIA_PY" "$here/data.py" --run-dir "$run_dir" --work "$work" --out "$out"
"$MEDIA_PY" "$here/charts.py" --out "$out"
"$MEDIA_PY" "$here/stills.py" --out "$out"
"$MEDIA_PY" "$here/video.py" --out "$out"
step "done: $(cd "$out" && find . -type f | wc -l) files in media/out"
