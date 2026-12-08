#!/usr/bin/env bash
# Demo GIF of the ground-station dashboard during a real SIL precision landing
# (docs/sil.md, "Demo GIF"): hs-fsw + hs-sim, never the fake vehicle.
#
#   1. record: hs-ground live records while hs-fsw flies
#      config/sequences/precision_landing.toml against hs-sim on
#      sim/scenarios/precision_landing.toml (--seed) at real-time pacing;
#      The flight must pass: summary.json pass.pass true and fsw ending in
#      LANDED, or the script stops before making a GIF of it;
#   2. replay: hs-ground replay <recording> --speed <N>x --exit-at-end
#      --start-delay 4, which serves the dashboard 4 s before the first record;
#   3. capture: tools/demo-gif/capture.mjs loads the dashboard in that time,
#      puts a caption bar naming the scenario, seed and replay speed at the top
#      (and checks it is there before every frame), and screenshots headlessly
#      (Chrome/Chromium/Edge via the DevTools protocol) in a 1280 x 4000 viewport
#      from the replay's T+0 (the first MET);
#   4. assemble: ffmpeg crops the frames to the page's final height (every
#      panel), builds a two-pass palette and writes the GIF, shrinking it until it
#      is under --max-mb.
#
#   tools/demo-gif/make_demo_gif.sh --seed 7 --out out/demo-gif/precision_landing.gif
#
# Options: --seed N (7), --speed X (4), --fps F (5), --width W (960), --max-mb M (5),
# --port-base P (47500; the replay uses P + 200), --out FILE, --no-build,
# --node CMD, --chrome PATH, --ffmpeg CMD (or HS_NODE, HS_CHROME, HS_FFMPEG).
# On WSL the Windows node.exe, chrome.exe and ffmpeg.exe work: paths handed to a
# *.exe are converted with wslpath, and WSL forwards localhost to Windows.
set -euo pipefail
. "$(dirname "$0")/../../scripts/env.sh"
cd "$REPO_ROOT"

seed=7 speed=4 fps=5 width=960 max_mb=5 port_base=47500 build=1
view_w=1280 view_h=4000  # [px] browser viewport; the frames are cropped to the page
start_delay=4            # [s] dashboard up before the replay's first record
out=out/demo-gif/precision_landing.gif
node="${HS_NODE:-}" chrome="${HS_CHROME:-}" ffmpeg="${HS_FFMPEG:-}"
while [ $# -gt 0 ]; do
  case "$1" in
    --seed) seed=${2:?}; shift ;;
    --speed) speed=${2:?}; shift ;;
    --fps) fps=${2:?}; shift ;;
    --width) width=${2:?}; shift ;;
    --max-mb) max_mb=${2:?}; shift ;;
    --port-base) port_base=${2:?}; shift ;;
    --out) out=${2:?}; shift ;;
    --node) node=${2:?}; shift ;;
    --chrome) chrome=${2:?}; shift ;;
    --ffmpeg) ffmpeg=${2:?}; shift ;;
    --no-build) build=0 ;;
    -h|--help) sed -n '2,30p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "make_demo_gif.sh: unknown option $1 (see --help)" >&2; exit 2 ;;
  esac
  shift
done

first_of() { for c in "$@"; do if command -v "$c" >/dev/null 2>&1; then command -v "$c"; return 0; fi; done; return 1; }
[ -n "$node" ] || node=$(first_of node node.exe "/mnt/c/Program Files/nodejs/node.exe") || true
[ -n "$chrome" ] || chrome=$(first_of chromium chromium-browser google-chrome \
  "/mnt/c/Program Files/Google/Chrome/Application/chrome.exe" \
  "/mnt/c/Program Files (x86)/Microsoft/Edge/Application/msedge.exe") || true
[ -n "$ffmpeg" ] || ffmpeg=$(first_of ffmpeg ffmpeg.exe) || true
for t in node chrome ffmpeg; do
  if [ -z "${!t}" ]; then echo "make_demo_gif.sh: no $t found; pass --$t" >&2; exit 2; fi
done

# A path as the given tool sees it: Windows form for a Windows executable under WSL.
tool_path() { case "$1" in *.exe) wslpath -w "$2" ;; *) printf '%s\n' "$2" ;; esac; }

fsw_dir="$HS_BUILD_ROOT/fsw-sil"
bin="$CARGO_TARGET_DIR/release"
if [ "$build" = 1 ]; then
  cmake -S fsw -B "$fsw_dir" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo -DHS_BUILD_TESTS=OFF >/dev/null
  cmake --build "$fsw_dir" --target hs-fsw
  cargo build --release --locked -p hs-sim -p hs-ground
fi
if [ ! -f ground/web/dist/index.html ]; then
  echo "make_demo_gif.sh: build the dashboard first: (cd ground/web && npm ci && npm run build)" >&2
  exit 2
fi

out=$(realpath -m "$out")
work="$(dirname "$out")/work-seed-$seed"
rm -rf "$work"
mkdir -p "$work/rec" "$work/frames"
pids=()
cleanup() { for p in "${pids[@]}"; do kill -INT "$p" 2>/dev/null || true; done; wait 2>/dev/null || true; }
trap cleanup EXIT

wait_port() {  # wait_port <port> <pid> <log>
  for _ in $(seq 100); do
    if ! kill -0 "$2" 2>/dev/null; then echo "make_demo_gif.sh: process died, see $3" >&2; tail -5 "$3" >&2; exit 1; fi
    if (exec 3<>"/dev/tcp/127.0.0.1/$1") 2>/dev/null; then return 0; fi
    sleep 0.1
  done
  echo "make_demo_gif.sh: nothing listening on :$1, see $3" >&2; exit 1
}

# 1. Record a real SIL flight with the live station.
echo "make_demo_gif.sh: recording precision_landing seed $seed in real time (about 45 s)" >&2
"$bin/hs-ground" live --port-base "$port_base" --record-dir "$work/rec" >"$work/ground-live.log" 2>&1 &
ground_pid=$!
pids+=("$ground_pid")
wait_port $((port_base + 180)) "$ground_pid" "$work/ground-live.log"
"$fsw_dir/hs-fsw" --port-base "$port_base" --handshake-timeout 30 \
  --sequence config/sequences/precision_landing.toml >"$work/fsw.log" 2>&1 &
fsw_pid=$!
pids+=("$fsw_pid")
"$bin/hs-sim" --scenario sim/scenarios/precision_landing.toml --seed "$seed" --pacing realtime \
  --port-base "$port_base" --out-dir "$work/sim" >"$work/sim.log" 2>&1 || {
  echo "make_demo_gif.sh: hs-sim failed, see $work/sim.log" >&2; tail -5 "$work/sim.log" >&2; exit 1; }
wait "$fsw_pid" || true
sleep 0.5
kill -INT "$ground_pid"
wait "$ground_pid" || true
pids=()
rec=$(ls "$work"/rec/*.hsrec | head -1)
grep -E "^hs-sim: (touchdown|PASS|FAIL)" "$work/sim.log" >&2 || true
# Only a flight that passed goes into the GIF under a "LAND_AT TP-1" caption.
if ! python3 -c "import json,sys; sys.exit(0 if json.load(open('$work/sim/summary.json'))['pass']['pass'] is True else 1)"; then
  echo "make_demo_gif.sh: the flight did not pass (summary.json pass.pass), see $work/sim.log" >&2; exit 1
fi
if ! grep -q "^hs-fsw: exit 0, final mode LANDED$" "$work/fsw.log"; then
  echo "make_demo_gif.sh: fsw did not end in LANDED, see $work/fsw.log" >&2; grep "^hs-fsw: exit" "$work/fsw.log" >&2 || true; exit 1
fi

# 2 + 3. Replay faster than real time and capture it.
replay_base=$((port_base + 200))
url="http://localhost:$((replay_base + 180))/"
span=$(python3 -c "import json;print(json.load(open('$work/sim/summary.json'))['sim_time_s'])")
duration=$(python3 -c "print(round($span / $speed + 3, 1))")
caption="SIL precision landing: hs-fsw + hs-sim, scenario precision_landing, seed $seed, LAND_AT TP-1 | replay ${speed}x"
"$node" "$(tool_path "$node" "$REPO_ROOT/tools/demo-gif/capture.mjs")" --chrome "$(tool_path "$node" "$chrome")" --url "$url" \
  --frames "$(tool_path "$node" "$work/frames")" --fps "$fps" --duration "$duration" --width "$view_w" --height "$view_h" --caption "$caption" \
  >"$work/capture.log" 2>&1 &
cap_pid=$!
pids+=("$cap_pid")
for _ in $(seq 300); do [ -f "$work/frames/ready" ] && break; kill -0 "$cap_pid" 2>/dev/null || break; sleep 0.1; done
[ -f "$work/frames/ready" ] || { echo "make_demo_gif.sh: capture did not start, see $work/capture.log" >&2; cat "$work/capture.log" >&2; exit 1; }
"$bin/hs-ground" replay "$rec" --speed "${speed}x" --exit-at-end --start-delay "$start_delay" --port-base "$replay_base" \
  >"$work/ground-replay.log" 2>&1 &
pids+=("$!")
wait "$cap_pid" || { echo "make_demo_gif.sh: capture failed, see $work/capture.log" >&2; cat "$work/capture.log" >&2; exit 1; }
cat "$work/capture.log" >&2

# 4. Assemble; shrink until it fits.
frames_in=$(tool_path "$ffmpeg" "$work/frames/frame_%04d.png")
page_h=$(tr -d '\r\n' <"$work/frames/height")
for w in "$width" $((width * 85 / 100)) $((width * 70 / 100)) $((width * 55 / 100)); do
  : >"$out"
  gif_out=$(tool_path "$ffmpeg" "$out")
  "$ffmpeg" -loglevel error -y -framerate "$fps" -i "$frames_in" -vf \
    "crop=iw:$page_h:0:0,tpad=stop_mode=clone:stop_duration=2,scale=$w:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=128:stats_mode=diff[p];[b][p]paletteuse=dither=bayer:bayer_scale=5:diff_mode=rectangle" \
    -loop 0 "$gif_out"
  size=$(stat -c %s "$out")
  echo "make_demo_gif.sh: $out ${w}px wide, $((size / 1024)) KiB" >&2
  if [ "$size" -le $((max_mb * 1024 * 1024)) ]; then break; fi
done
echo "make_demo_gif.sh: recording $rec; reproduce with: tools/demo-gif/make_demo_gif.sh --seed $seed --speed $speed --fps $fps --width $width" >&2
