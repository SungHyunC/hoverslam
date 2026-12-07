#!/usr/bin/env bash
# Live hover demo: hs-sim in real time, hs-fsw flying it, hs-ground serving the
# dashboard. Open http://localhost:<port-base + 180>/ (default :47280), press
# ARM, then LAUNCH (20 m, 10 s), and watch the climb, hover and landing.
#
#   scripts/demo.sh [--auto] [--seed N] [--duration-s S] [--port-base P] [--no-build]
#
#   --auto         fly config/sequences/hover_demo.toml (ARM at T+1 s, LAUNCH at T+2 s)
#                  instead of waiting for the operator
#   --seed N       hs-sim seed for wind and sensor noise (default 1)
#   --duration-s S simulated time limit, i.e. how long the vehicle waits on the pad
#                  for the operator plus the flight (default 600)
#   --port-base P  UDP/HTTP port base (default 47100; dashboard at P + 180)
#   --no-build     use the binaries already built
#
# Ctrl-C stops all three processes. The flight ends about 2 s after landing
# (hs-sim stops, hs-fsw follows); hs-ground keeps serving the dashboard and the
# recording in runs/ until Ctrl-C. Docs: docs/demo.md.
set -euo pipefail
. "$(dirname "$0")/env.sh"
cd "$REPO_ROOT"

auto=0 seed=1 duration=600 port_base=47100 build=1
while [ $# -gt 0 ]; do
  case "$1" in
    --auto) auto=1 ;;
    --seed) seed=$2; shift ;;
    --duration-s) duration=$2; shift ;;
    --port-base) port_base=$2; shift ;;
    --no-build) build=0 ;;
    -h|--help) sed -n '2,18p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "demo.sh: unknown option $1 (see --help)" >&2; exit 2 ;;
  esac
  shift
done

fsw_dir="$HS_BUILD_ROOT/fsw-sil"
bin="$CARGO_TARGET_DIR/release"
if [ "$build" = 1 ]; then
  cmake -S fsw -B "$fsw_dir" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DHS_BUILD_TESTS=OFF >/dev/null
  cmake --build "$fsw_dir" --target hs-fsw
  cargo build --release --locked -p hs-sim -p hs-ground
fi
if [ ! -f ground/web/dist/index.html ]; then
  if command -v npm >/dev/null; then
    (cd ground/web && npm ci && npm run build)
  else
    echo "demo.sh: build the dashboard first: (cd ground/web && npm ci && npm run build)" >&2
    echo "         (Node 24; on WSL the Windows install works from the same checkout)" >&2
    exit 2
  fi
fi

log_dir="out/demo"
mkdir -p "$log_dir" runs
pids=()
cleanup() {
  trap - INT TERM EXIT
  for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap cleanup INT TERM EXIT

"$bin/hs-ground" live --port-base "$port_base" --record-dir runs >"$log_dir/ground.log" 2>&1 &
pids+=($!)

fsw_args=(--port-base "$port_base" --handshake-timeout 30)
[ "$auto" = 1 ] && fsw_args+=(--sequence config/sequences/hover_demo.toml)
"$fsw_dir/hs-fsw" "${fsw_args[@]}" >"$log_dir/fsw.log" 2>&1 &
pids+=($!)

echo "dashboard: http://localhost:$((port_base + 180))/"
if [ "$auto" = 1 ]; then
  echo "flying config/sequences/hover_demo.toml (ARM at T+1 s, LAUNCH 20 m / 10 s at T+2 s)"
else
  echo "on the pad: press ARM, then LAUNCH (20 m, 10 s) in the dashboard"
fi
echo "logs: $log_dir/{ground,fsw,sim}.log; Ctrl-C to stop"

# TruthState goes to the ground station (port base + 110), so the dashboard
# overlays sim truth on the estimate.
"$bin/hs-sim" --scenario sim/scenarios/hover.toml --seed "$seed" --pacing realtime \
  --duration-s "$duration" --port-base "$port_base" --out-dir "$log_dir/sim" \
  2>&1 | tee "$log_dir/sim.log" || true

echo "flight over (sim summary: $log_dir/sim/summary.json); dashboard stays up, Ctrl-C to stop"
wait "${pids[0]}" 2>/dev/null || true
