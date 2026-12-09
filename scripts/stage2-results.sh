#!/usr/bin/env bash
# Stage-2 results: every number and figure of the README's stage-2 section, from one command
# (docs/sil.md, "Stage-2 results"). Flies, on this host and this commit:
#
#   precision   precision_landing seeds 1-100, precision_headwind and precision_crosswind
#               seeds 1-50 each (the bounds campaigns), recorded; the regression bounds are
#               derived from them (tools/sil/derive_bounds.py; --write-bounds updates
#               tools/sil/precision_bounds.toml); CI's 18 seeds are flown once per sensor-noise
#               salt 0-15 (hs-sim --sensor-noise-salt) for the median bounds; then the 200 runs
#               are flown again under the bounds file and must all pass, medians included
#   nav         the reference filter against truth on those 200 flights (tools/nav/check_flight.py)
#   ci          the CI SIL campaigns (hover 1-10, hover_dispersed 1-10 and hold30 1-3, the 18
#               sil-precision runs, the 21 sensor-fault flights) and the navigation cross-check of
#               their logs, the reference vector and the synthetic log, in both configurations
#   timing      the 18 sil-precision runs again one at a time (--jobs 1) for the cycle times, and
#               fsw's allocation and stack tests (hs_fsw_alloc_test, release)
#   wind        the wind sweep, 0-40 m/s in 5 m/s steps, head- and crosswind, seeds 1-10
#   figures     the track plot, the divert, nav-error and GNSS-bias plots of one flight (fsw's
#               C++ filter replayed over its sensors), and, unless --no-gif, the demo GIF
#
# and writes results.md and results.json (tools/sil/stage2_results.py) with every number the
# README quotes, under --out (default out/stage2). --publish then copies the figures to
# docs/img/stage2/ and results.md to docs/stage2-results.md, which the README links.
#
#   scripts/stage2-results.sh [--jobs N] [--out DIR] [--port-base P] [--write-bounds] [--no-gif]
#                             [--publish]
#                             [--only STEP[,STEP...]]   (steps: precision nav ci timing wind figures summary)
#
# About 21 min with --jobs 4 on the development host (most of it the Python reference filter
# in nav and ci). Exit code: 0 everything ran and every gate passed, 1 a gate failed, 2 usage.
# --port-base must be at most 48975: the fault flights use up to 16380 ports above it.
set -euo pipefail
{ # parsed whole before it runs, so editing this file during a run cannot change the run
. "$(dirname "$0")/env.sh"
cd "$REPO_ROOT"

jobs=8
out=out/stage2
port_base=44000
write_bounds=0
gif=1
publish=0
only=""
while [ $# -gt 0 ]; do
  case "$1" in
    --jobs) jobs=${2:?}; shift ;;
    --out) out=${2:?}; shift ;;
    --port-base) port_base=${2:?}; shift ;;
    --write-bounds) write_bounds=1 ;;
    --no-gif) gif=0 ;;
    --publish) publish=1 ;;
    --only) only=",${2:?},"; shift ;;
    -h|--help) sed -n '2,32p' "$0"; exit 0 ;;
    *) echo "stage2-results: unknown option $1" >&2; exit 2 ;;
  esac
  shift
done
# The highest port: the ci step's fault flights (sil_faults.py) run at port_base + 8000 + 400 per
# run, 30 runs, each pair using 380 ports; the wind sweep at port_base + 10000 + 200 per job.
top=$(( 19980 > 10180 + 200 * jobs ? 19980 : 10180 + 200 * jobs ))
if ! [[ "$port_base" =~ ^[0-9]+$ && "$jobs" =~ ^[0-9]+$ ]] || [ "$jobs" -lt 1 ] || [ "$port_base" -lt 1024 ] \
   || [ $((port_base + top)) -gt 65355 ]; then
  echo "stage2-results: --port-base must be 1024-$((65355 - top)) and --jobs >= 1 (got $port_base, $jobs)" >&2
  exit 2
fi
step() { [ -z "$only" ] || [[ "$only" == *",$1,"* ]]; }
log() { echo "stage2-results: $*" >&2; }
status=0
fail() { log "FAILED: $*"; status=1; }

# Published files must not carry local paths: --out inside the repository is used relative to it,
# and --publish refuses one outside it (its campaign commands would quote the path).
case "$out" in
  "$REPO_ROOT"/*) out=${out#"$REPO_ROOT"/} ;;
esac
if [ "$publish" = 1 ] && [[ "$out" == /* || "$out" == ../* ]]; then
  echo "stage2-results: --publish needs --out inside the repository (got $out)" >&2
  exit 2
fi
# The command line with every option as used, for results.md (stage2_results.py).
cmd="scripts/stage2-results.sh --jobs $jobs --out $out --port-base $port_base"
[ "$write_bounds" = 1 ] && cmd+=" --write-bounds"
[ "$gif" = 0 ] && cmd+=" --no-gif"
[ "$publish" = 1 ] && cmd+=" --publish"
[ -n "$only" ] && cmd+=" --only ${only:1:${#only}-2}"
export HS_STAGE2_COMMAND="$cmd"

seq_p=config/sequences/precision_landing.toml
bounds=tools/sil/precision_bounds.toml
salts=$(seq -s " " 0 15)   # sensor-noise salts of the median-bound campaigns (0: the noise CI flies)
fsw_dir="$HS_BUILD_ROOT/fsw-sil"
replay="$fsw_dir/hs-fsw-nav-replay"
mkdir -p "$out"
# results.md lists every invocation that wrote this output directory, in order: a run of every
# step starts the list, a run with --only (a step again, e.g. timing on an idle host) adds to it.
if [ -z "$only" ]; then : > "$out/commands.txt"; fi
echo "$cmd" >> "$out/commands.txt"

log "building hs-fsw, hs-fsw-nav-replay, hs-sim and the Rust replay tools (release)"
cmake -S fsw -B "$fsw_dir" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DHS_BUILD_TESTS=OFF >/dev/null
cmake --build "$fsw_dir" --target hs_fsw hs_fsw_nav_replay -j "$jobs"
cargo build --release --locked -j "$jobs" -p hs-sim -p hs-nav-replay

precision() {  # precision <dir> [--bounds FILE]: the three bounds campaigns
  local dir=$1; shift
  local pb=$port_base
  for spec in precision_landing:1-100 precision_headwind:1-50 precision_crosswind:1-50; do
    local name=${spec%%:*} seeds=${spec#*:}
    scripts/sil.sh --no-build --scenario "sim/scenarios/$name.toml" --sequence "$seq_p" "$@" \
      --seeds "$seeds" --jobs "$jobs" --port-base "$pb" --out "$dir/$name" --record-sensors >/dev/null \
      || return 1
    pb=$((pb + 2000))
  done
}

if step precision; then
  log "precision: the bounds campaigns (200 runs)"
  precision "$out/precision" || true   # no bounds yet: a run fails only on the simulator's verdict
  log "precision: CI's 18 seeds under sensor-noise salts 0-15 (median bounds)"
  medians=()
  for salt in $salts; do
    for spec in precision_landing:1-10 precision_headwind:1-3,6 precision_crosswind:1-3,6; do
      name=${spec%%:*}
      scripts/sil.sh --no-build --scenario "sim/scenarios/$name.toml" --sequence "$seq_p" --seeds "${spec#*:}" \
        --jobs "$jobs" --port-base "$((port_base + 6000))" --out "$out/medians/salt-$salt/$name" \
        --sim-arg=--sensor-noise-salt="$salt" >/dev/null || true   # derive_bounds refuses a run that failed
      medians+=("$out/medians/salt-$salt/$name")
    done
  done
  derive=(python3 tools/sil/derive_bounds.py "$out/precision/precision_landing"
          "$out/precision/precision_headwind" "$out/precision/precision_crosswind"
          --medians "${medians[@]}" --out "$out/bounds.md")
  before=$out/bounds-before.toml   # the committed bounds, for a "Before" column (needs git)
  if git show HEAD:"$bounds" > "$before" 2>/dev/null; then derive+=(--before "$before")
  else log "precision: no git checkout, so bounds.md has no Before column"; fi
  commit=$(git rev-parse --short=12 HEAD 2>/dev/null || { c=${HS_COMMIT:-unknown}; echo "${c:0:12}"; })
  if [ "$write_bounds" = 1 ]; then derive+=(--write "$bounds" --commit "$commit"); fi
  "${derive[@]}" >/dev/null || fail "derive_bounds"
  log "precision: the same 200 runs under $bounds"
  precision "$out/precision-gated" --bounds "$bounds" || fail "a precision run failed its bounds"
  python3 tools/sil/stage2_table.py "Nominal (2.2 m/s)=$out/precision-gated/precision_landing" \
    "Headwind 6 m/s=$out/precision-gated/precision_headwind" \
    "Crosswind 6 m/s=$out/precision-gated/precision_crosswind" --out "$out/table.md"
fi

if step nav; then
  log "nav: the reference filter against truth on the 200 precision flights"
  python3 tools/nav/check_flight.py --campaign dispersed --jobs "$jobs" --report "$out/nav_check.json" \
    "$out"/precision/precision_*/seed-* >/dev/null || fail "nav flight check"
fi

if step ci; then
  log "ci: the CI SIL campaigns"
  ci=$out/ci
  pb=$((port_base + 8000))
  scripts/sil.sh --no-build --seeds 1-10 --jobs "$jobs" --port-base "$pb" --out "$ci/sil" --record-sensors \
    >/dev/null || fail "sil-hover"
  scripts/sil.sh --no-build --scenario sim/scenarios/hover_dispersed.toml --seeds 1-10 --jobs "$jobs" \
    --port-base "$pb" --out "$ci/sil-dispersed/hover" --record-sensors >/dev/null || fail "sil-dispersed"
  scripts/sil.sh --no-build --scenario sim/scenarios/hover_dispersed.toml --sequence config/sequences/hover_hold30.toml \
    --seeds 1-3 --jobs 3 --port-base "$pb" --out "$ci/sil-dispersed/hold30" --record-sensors >/dev/null \
    || fail "sil-dispersed hold30"
  for spec in precision_landing:1-10 precision_headwind:1-3,6 precision_crosswind:1-3,6; do
    name=${spec%%:*}
    scripts/sil.sh --no-build --scenario "sim/scenarios/$name.toml" --sequence "$seq_p" --bounds "$bounds" \
      --seeds "${spec#*:}" --jobs 4 --port-base "$pb" --out "$ci/sil-precision/$name" --record-sensors \
      >/dev/null || fail "sil-precision $name"
  done
  scripts/sil-faults.sh --seeds 1-3 --jobs 4 --port-base "$pb" --out "$ci/sil-faults" >/dev/null \
    || fail "sil-faults"
  log "ci: the navigation cross-check, both configurations"
  # As CI: of the fault flights, the frames fsw received (<run>/<run>.hssens), not the simulator's own log.
  rm -rf "$ci/faults-received"; mkdir -p "$ci/faults-received"
  cp "$ci"/sil-faults/*/*.hssens "$ci/faults-received/"
  variant=(--vehicle tools/nav/testdata/variant/vehicle.toml --nav tools/nav/testdata/variant/nav.toml)
  for pass in default variant; do
    cfg=(); [ "$pass" = variant ] && cfg=("${variant[@]}")
    checks=(--vector); [ "$pass" = default ] && checks+=(--conformance)
    scripts/nav-crosscheck.sh --no-build --expect-logs 72 "${checks[@]}" --jobs "$jobs" \
      --out "$out/crosscheck-$pass" ${cfg[@]+"${cfg[@]}"} --impl "cpp=$replay" \
      "$ci/sil" "$ci/sil-dispersed" "$ci/sil-precision" "$ci/faults-received" tools/nav/testdata/synthetic \
      >/dev/null || fail "cross-check ($pass)"
  done
fi

if step timing; then
  log "timing: the 18 sil-precision runs one at a time, and fsw's allocation and stack tests"
  mkdir -p "$out/timing"
  # Cycle times measure the host: they mean something only on an idle one (load average below 1).
  cat /proc/loadavg > "$out/timing/loadavg-before.txt"
  for spec in precision_landing:1-10 precision_headwind:1-3,6 precision_crosswind:1-3,6; do
    name=${spec%%:*}
    scripts/sil.sh --no-build --scenario "sim/scenarios/$name.toml" --sequence "$seq_p" --bounds "$bounds" \
      --seeds "${spec#*:}" --jobs 1 --port-base "$((port_base + 9000))" --out "$out/timing/$name" >/dev/null \
      || fail "timing $name"
  done
  cat /proc/loadavg > "$out/timing/loadavg-after.txt"
  rel="$HS_BUILD_ROOT/fsw-release"
  cmake -S fsw -B "$rel" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo >/dev/null
  cmake --build "$rel" --target hs_fsw_alloc_test -j "$jobs" >/dev/null
  "$rel/tests/hs_fsw_alloc_test" > "$out/timing/alloc_test.txt" 2>&1 || fail "hs_fsw_alloc_test"
fi

if step wind; then
  log "wind: the wind sweep (head and cross, 0-40 m/s, seeds 1-10)"
  python3 tools/sil/wind_sweep.py --speeds 0,5,10,15,20,25,30,35,40 --seeds 1-10 --jobs "$jobs" \
    --port-base "$((port_base + 10000))" --out "$out/wind" >/dev/null || fail "wind sweep"
  # A run that never flew (a port in use, a crash) or whose fsw stream is incomplete is the
  # host's failure, not the flight's: the sweep's numbers would be wrong, so stop here.
  python3 - "$out/wind/sweep.json" <<'PY' || fail "wind sweep: runs did not fly cleanly (see above)"
import json, sys
bad = {c: s for d, pts in json.load(open(sys.argv[1]))["points"].items() for sp, p in pts.items()
       for c, s in p["causes"].items() if c in ("no summary", "fsw event stream incomplete")}
for c, s in bad.items():
    print(f"stage2-results: wind sweep: {c}: seeds {s}", file=sys.stderr)
sys.exit(1 if bad else 0)
PY
fi

if step figures; then
  log "figures: track plot, one flight's divert, nav error and GNSS bias, demo GIF"
  fig=$out/figures
  mkdir -p "$fig"
  python3 tools/sil/plot_tracks.py "$out/precision-gated/precision_landing" --max-runs 20 \
    --out "$fig/tracks.svg" || fail "track plot"
  flight=$out/precision/precision_landing/seed-0007
  "$replay" "$flight/sim/sensors.hssens" "$fig/seed-0007.hsnav" >/dev/null || fail "nav replay"
  python3 tools/sil/plot_flight.py "$flight" --hsnav "$fig/seed-0007.hsnav" --out-dir "$fig" || fail "flight plots"
  cp "$out/wind/sweep-landed.svg" "$out/wind/sweep-miss.svg" "$fig/" 2>/dev/null || true
  if [ "$gif" = 1 ]; then
    tools/demo-gif/make_demo_gif.sh --no-build --seed 7 --port-base "$((port_base + 11000))" \
      --out "$fig/precision_landing.gif" || fail "demo GIF"
  fi
fi

if step summary; then
  log "summary: results.md and results.json"
  python3 tools/sil/stage2_results.py "$out" || fail "stage2_results"
fi
if [ "$publish" = 1 ]; then
  log "publish: figures to docs/img/stage2/, results.md to docs/stage2-results.md"
  mkdir -p docs/img/stage2
  cp "$out"/figures/*.svg docs/img/stage2/
  if [ -f "$out/figures/precision_landing.gif" ]; then cp "$out/figures/precision_landing.gif" docs/img/stage2/; fi
  cp "$out/results.md" docs/stage2-results.md
fi
log "done (exit $status): $out/results.md"
exit $status
}
