#!/usr/bin/env bash
# Regenerates one 3D clip and its outputs in media/blender/out/<flight>/ from a clean checkout, in
# one command (Linux or WSL):
#
#   media/blender/make_3d.sh [--flight crosswind|s7|x1] [--port-base 37000] [--samples 48]
#                            [--still-samples 512] [--skip-build] [--out DIR] [--skip-render]
#                            [--review] [--stall-seconds 300]
#
#   crosswind  sil-precision's crosswind case, seed 1 (tools/sil/hs_sil.py): the hero clip, its
#              four stills, the contact sheet and the overview's poster
#   s7         catalogue case S7, seed 1 (tools/sil/sil_fdir.py): GNSS receiver B ramps away
#   x1         triplex case X1, seed 1 (tools/sil/sil_triplex.py): replica B crashes
#
# Every flight also gets the overview's 2x cut (hoverslam-3d-<flight>-2x.mp4, the flight span
# the 2D render showed). --skip-render stops after check.py: the flights, scene.blend, check.json.
# A run that renders needs a clean tree (stamp.py: the footers name the commit); --review allows a
# dirty one and marks every frame "review frame, not for publishing" (compose.py --review).
#
# Blender 5.2: $BLENDER if set, else `blender` on PATH, else the newest
# "C:\Program Files\Blender Foundation\Blender */blender.exe" seen from WSL. Every Blender
# step runs at below-normal priority (build.py, check.py and render.py lower their own priority
# class or nice level first, read it back, and stop if it is not lower: priority.py). --stall-seconds: a render step that writes nothing for that long is
# stopped and fails the run (watch.sh).
#
# Steps: a small venv (Pillow, imageio-ffmpeg, matplotlib's fonts) -> the binaries, as
# media/build.sh builds them -> the flight through its own runner twice, plain and with hs-sim's
# --render-export, and inert.py's file-by-file comparison of the two (the export changes nothing);
# for s7 also the relay case R6-DIVERT both ways (the fault relay's path), and for s7 and x1 the
# real-time twin recorded by hs-ground (media/fly.py), whose export-csv the strip reads ->
# story.py (s7, x1) -> build.py (scene.blend) -> check.py (pose, properness, contact, dynamics,
# wind; any failure stops here) -> render.py (Cycles) -> compose.py.
#
# Caches: $MEDIA_CACHE (default ~/.cache/hoverslam-3d): venv/, build/, work/. Outputs:
# media/blender/out/<flight>/ (git-ignored). Ports: --port-base .. +1599 (media/fly.py's span).
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"

flight=crosswind port=37000 samples=48 still_samples=512 build=1 render=1 out="" review=() stall=300
while [ $# -gt 0 ]; do
  case "$1" in
    --flight) flight="$2"; shift ;;
    --port-base) port="$2"; shift ;;
    --samples) samples="$2"; shift ;;
    --still-samples) still_samples="$2"; shift ;;
    --skip-build) build=0 ;;
    --skip-render) render=0 ;;
    --out) out="$2"; shift ;;
    --review) review=(--review) ;;
    --stall-seconds) stall="$2"; shift ;;
    -h|--help) sed -n '2,35p' "$0"; exit 0 ;;
    *) echo "make_3d.sh: unknown option $1" >&2; exit 2 ;;
  esac
  shift
done
case "$flight" in
  crosswind) pic_h=860 scenario=sim/scenarios/precision_crosswind.toml t0_2x=1.0 ;;
  s7|x1) pic_h=680 scenario=sim/scenarios/precision_landing.toml t0_2x=12.0 ;;
  *) echo "make_3d.sh: --flight must be crosswind, s7 or x1" >&2; exit 2 ;;
esac
[ "$port" -ge 1024 ] && [ "$((port + 1599))" -le 65535 ] || { echo "make_3d.sh: --port-base must be 1024-63936" >&2; exit 2; }
case "$stall" in ''|*[!0-9]*) echo "make_3d.sh: --stall-seconds must be a whole number of seconds" >&2; exit 2 ;; esac
[ "$stall" -ge 30 ] || { echo "make_3d.sh: --stall-seconds must be at least 30" >&2; exit 2; }

# Every path a removal depends on is resolved first (paths.sh: symbolic links, relative paths,
# trailing slashes); one that cannot be resolved stops the script before anything is removed.
. "$here/paths.sh"
MEDIA_CACHE="$(canonical_dir "${MEDIA_CACHE:-$HOME/.cache/hoverslam-3d}")"   || { echo "make_3d.sh: cannot resolve MEDIA_CACHE" >&2; exit 2; }
export MEDIA_CACHE
. "$here/../env.sh"
out="$(canonical_dir "${out:-$here/out/$flight}")" || { echo "make_3d.sh: cannot resolve --out" >&2; exit 2; }
# Removals: recursive only in $work (the cache's, this script's own), and in --out only through
# owned.py (the picture sets, the flight copy) or by a fixed file name.
own_work make_3d.sh "$MEDIA_CACHE/work" > /dev/null || exit 2
work="$(own_work make_3d.sh "$MEDIA_CACHE/work/3d-$flight")" || exit 2
outside make_3d.sh "$out" "$MEDIA_CACHE/work" || exit 2
step() { echo "== make_3d.sh ($flight): $*" >&2; }

# ---- Blender
blender="${BLENDER:-}"
if [ -z "$blender" ]; then
  blender="$(command -v blender || true)"
fi
if [ -z "$blender" ]; then
  blender="$(ls -d /mnt/c/Program\ Files/Blender\ Foundation/Blender\ */blender.exe 2>/dev/null | sort -V | tail -1 || true)"
fi
[ -n "$blender" ] && [ -x "$blender" ] || { echo "make_3d.sh: no Blender found; set BLENDER to its executable" >&2; exit 2; }
case "$blender" in
  *.exe) bpath() { wslpath -w "$1"; } ;;   # a Windows Blender from WSL takes Windows paths
  *) bpath() { printf '%s\n' "$1"; } ;;
esac
bl() { "$blender" -b --factory-startup --python-exit-code 1 "$@"; }  # a Python error fails the step
step "Blender: $blender ($("$blender" --version 2>/dev/null | head -1))"

# ---- tools
step "venv"
[ -x "$MEDIA_CACHE/venv/bin/python" ] || python3 -m venv "$MEDIA_CACHE/venv"
grep -E '^(numpy|matplotlib|pillow|imageio-ffmpeg)==' "$here/../requirements.txt" > "$work/requirements.txt"
"$MEDIA_CACHE/venv/bin/pip" install -q --disable-pip-version-check -r "$work/requirements.txt"
py="$MEDIA_CACHE/venv/bin/python"
if [ "$render" = 1 ] && [ "${#review[@]}" = 0 ]; then
  # Before an hour of Cycles, not after: compose.py would refuse frames rendered from a dirty tree.
  s="$("$py" "$here/stamp.py" "$REPO_ROOT")" || { echo "make_3d.sh: cannot stamp the commit" >&2; exit 1; }
  case "$s" in *-dirty) echo "make_3d.sh: the tree has changes ($s); commit them, or pass --review" >&2; exit 1 ;; esac
fi
if [ "$render" = 1 ]; then
  # compose.py uses only the pinned ffmpeg (media/ffpin.py); checked here, before the render, not first
  # in compose after it.
  # ffpin-check:begin
  "$py" -c 'import sys; sys.path.insert(0, sys.argv[1]); import ffpin; ffpin.exe()' "$here/.." \
    || { echo "make_3d.sh: not the pinned ffmpeg" >&2; exit 1; }
  # ffpin-check:end
fi

fsw_dir="$HS_BUILD_ROOT/fsw-faults"
if [ "$build" = 1 ]; then
  step "build hs-fsw (+ the fault relay, the nav replay), hs-sim, hs-ground, hs-voter"
  build_folder_ok "$fsw_dir" make_3d.sh || exit 2
  (cd "$REPO_ROOT" &&
    cmake -S fsw -B "$fsw_dir" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo >/dev/null &&
    cmake --build "$fsw_dir" --target hs_fsw hs_fsw_fault_relay hs_fsw_nav_replay &&
    cargo build --release --locked -p hs-sim -p hs-ground -p hs-voter)
fi
fsw="$fsw_dir/hs-fsw" relay="$fsw_dir/tests/hs-fsw-fault-relay" replay="$fsw_dir/hs-fsw-nav-replay"
sim="$CARGO_TARGET_DIR/release/hs-sim" voter="$CARGO_TARGET_DIR/release/hs-voter"
inert() { "$py" "$here/inert.py" "$@" || { echo "make_3d.sh: the render export changed a result, see $out/inert*.json" >&2; exit 1; }; }
runner() {  # runner <log> <command...>: a runner that must pass
  local log="$1"; shift
  (cd "$REPO_ROOT" && "$@") > "$log" 2>&1 || { echo "make_3d.sh: $* failed, see $log" >&2; exit 1; }
}

# ---- the flight through its runner, without and with the render export
# Not compared: each flight's commands.txt (its command lines, which name the output directories and,
# on the export side, --render-export itself) and the logs (fsw.log, sim.log, relay.log: host
# timing and paths); inert.py compares every result file the runners write.
rm -rf "$work/plain" "$work/export" "$work/media"
mkdir -p "$work/plain" "$work/export"
story=()
case "$flight" in
  crosswind)
    step "flights (tools/sil/hs_sil.py: sil-precision's crosswind case, seed 1)"
    hs() {  # hs <out> [extra hs_sil args]
      local d="$1"; shift
      runner "$d.log" python3 tools/sil/hs_sil.py --fsw "$fsw" --sim "$sim" \
        --scenario sim/scenarios/precision_crosswind.toml --sequence config/sequences/precision_landing.toml \
        --bounds tools/sil/precision_bounds.toml --seeds 1 --port-base "$port" --out "$d" "$@"
    }
    hs "$work/plain/run"
    hs "$work/export/run" --sim-arg=--render-export --sim-arg="$work/export/run/seed-0001/sim/render"
    inert --runner "hs_sil.py (hs-fsw + hs-sim)" --plain "$work/plain/run" --export "$work/export/run" \
      --out "$out/inert.json" seed-0001/sim/truth.csv seed-0001/events.csv seed-0001/sim/summary.json \
      seed-0001/fsw_landed.json report.json
    run_dir="$work/export/run/seed-0001"
    ;;
  s7)
    step "flights (tools/sil/sil_fdir.py --cases S7, and media/fly.py's real-time twin)"
    runner "$work/media.log" python3 "$here/../fly.py" --work "$work/media" --only s7,rt-s7 --port-base "$port" --jobs 1
    fdir() {  # fdir <out> <cases> [--render-export]
      local d="$1" c="$2"; shift 2
      runner "$d.log" python3 tools/sil/sil_fdir.py --fsw "$fsw" --sim "$sim" --relay "$relay" --replay "$replay" \
        --cases "$c" --out "$d" --port-base "$port" --jobs 1 "$@"
    }
    fdir "$work/export/fdir" S7 --render-export
    inert --runner "sil_fdir.py --cases S7 (hs-fsw + hs-sim's fault table)" --plain "$work/media/flights/s7" \
      --export "$work/export/fdir" --out "$out/inert.json" S7/sim/truth.csv S7/events.csv S7/sim/summary.json \
      S7/S7.hssens S7/replay.hsnav S7/replay.json S7/fsw_landed.json results.json
    step "the relay's path: sil_fdir.py --cases R6-DIVERT (hs-fsw + hs-fsw-fault-relay + hs-sim), seeds 1-3, both ways"
    fdir "$work/plain/relay" R6-DIVERT
    fdir "$work/export/relay" R6-DIVERT --render-export
    files=(results.json)
    for s in 1 2 3; do
      files+=("R6-DIVERT-seed-$s/sim/truth.csv" "R6-DIVERT-seed-$s/events.csv" "R6-DIVERT-seed-$s/sim/summary.json"
              "R6-DIVERT-seed-$s/R6-DIVERT-seed-$s.hssens" "R6-DIVERT-seed-$s/relay.json"
              "R6-DIVERT-seed-$s/replay.json")
    done
    inert --runner "sil_fdir.py --cases R6-DIVERT (hs-fsw + hs-fsw-fault-relay + hs-sim)" --plain "$work/plain/relay" \
      --export "$work/export/relay" --out "$out/inert-relay.json" "${files[@]}"
    run_dir="$work/export/fdir/S7"
    story=(s7 --run "$run_dir" --results "$work/export/fdir/results.json"
           --sensor-health "$work/media/flights/rt-s7/export/sensor_health.csv")
    ;;
  x1)
    step "flights (tools/sil/sil_triplex.py --seeds 1 --cases X1, and media/fly.py's real-time twin)"
    runner "$work/media.log" python3 "$here/../fly.py" --work "$work/media" --only triplex,rt-x1 --port-base "$port" --jobs 3
    runner "$work/export/triplex.log" python3 tools/sil/sil_triplex.py --fsw "$fsw" --voter "$voter" --sim "$sim" \
      --seeds 1 --cases X1 --out "$work/export/triplex" --port-base "$port" --jobs 3 --render-export
    inert --runner "sil_triplex.py --seeds 1 --cases X1 (hs-voter + 3 hs-fsw + hs-sim)" \
      --plain "$work/media/flights/triplex" --export "$work/export/triplex" --out "$out/inert.json" \
      X1/sim/truth.csv X1/sim/summary.json X1/voter.json simplex-seed-1/sim/truth.csv simplex-seed-1/sim/summary.json \
      triplex-seed-1/sim/truth.csv triplex-seed-1/sim/summary.json triplex-seed-1/voter.json report.json
    run_dir="$work/export/triplex/X1"
    story=(x1 --triplex "$work/export/triplex" --voter-csv "$work/media/flights/rt-x1/export/voter.csv")
    ;;
esac
# The copy of the run; owned.py removes the old one only if make_3d.sh made it (its mark). The mark
# goes in first, so a copy cut short by a killed run is still removed by the next run, which always
# copies the run afresh (nothing of an old copy is reused).
"$py" "$here/owned.py" --remove-copy "$out/flight"
mkdir "$out/flight"
"$py" "$here/owned.py" --mark-copy "$out/flight"
cp -r "$run_dir"/. "$out/flight"/
rm -f "$out/flight"/*.hssens "$out/flight/sim"/*.hssens "$out/flight"/*.hsnav  # the binary sensor logs: not drawn
story_args=()
if [ "${#story[@]}" -gt 0 ]; then
  step "story (story.py)"
  "$py" "$here/story.py" "${story[@]}" --out "$out/story.json"
  story_args=(--name "$flight" --story "$out/story.json")
fi

# ---- Blender: scene, checks, pictures
step "scene"
bl --python "$(bpath "$here/build.py")" -- --flight "$(bpath "$out/flight")" --out "$(bpath "$out/scene.blend")" \
  --picture-height "$pic_h"
step "checks"
rm -f "$out/check.json"
bl "$(bpath "$out/scene.blend")" --python "$(bpath "$here/check.py")" -- \
  --flight "$(bpath "$out/flight")" --out "$(bpath "$out/check.json")" --scenario "$scenario" > "$work/check.log" 2>&1 \
  || { echo "make_3d.sh: check.py failed, see $work/check.log" >&2; exit 1; }
if [ "$render" = 0 ]; then
  step "done (--skip-render): $out/check.json"
  exit 0
fi
# The frames' commit, recorded beside them (stamp.py --render-set: an old set from another commit,
# an unrecorded one or a dirty tree is removed first, so a set never mixes commits; a folder
# holding anything render.py does not write stops the run, untouched: owned.py). compose.py
# reads it and refuses a footer whose commit the pictures were not rendered at.
rstamp="$("$py" "$here/stamp.py" "$REPO_ROOT")" || { echo "make_3d.sh: cannot stamp the commit" >&2; exit 1; }
# The render steps are watched (watch.sh): no output for $stall s stops Blender, by its PID, and the
# run. Each frame prints a line every 1-6 s; a Blender ended on the Windows side would otherwise
# leave this script waiting for ever.
. "$here/watch.sh"
watched() {  # watched <log> <render.py args...>
  local log="$1"; shift
  run_watched "$stall" "$log" "$blender" -b --factory-startup --python-exit-code 1 "$(bpath "$out/scene.blend")" \
    --python "$(bpath "$here/render.py")" -- "$@" \
    || { echo "make_3d.sh: render.py $1 failed or stalled, see $log" >&2; exit 1; }
}
step "clip frames (Cycles, $samples samples)"
"$py" "$here/stamp.py" --render-set "$out/frames" "$rstamp"
watched "$work/render-clip.log" clip --out "$(bpath "$out/frames")" --samples "$samples"
if [ "$flight" = crosswind ]; then
  step "stills (Cycles, $still_samples samples)"
  "$py" "$here/stamp.py" --render-set "$out/stills" "$rstamp"
  watched "$work/render-stills.log" stills --out "$(bpath "$out/stills")" --samples "$still_samples"
fi

# ---- compose
step "compose"
# The footer's commit: HEAD, with -dirty if the tree has any change (stamp.py); taken here, after the
# pictures, so a change made while they rendered shows too (compose.py then refuses: the stamps differ).
commit="$("$py" "$here/stamp.py" "$REPO_ROOT")" || { echo "make_3d.sh: cannot stamp the commit" >&2; exit 1; }
c() { "$py" "$here/compose.py" "$1" "${review[@]}" "${@:2}"; }
c clip --frames "$out/frames" --flight "$out/flight" --commit "$commit" "${story_args[@]}" \
  --out "$out/hoverslam-3d-$flight.mp4"
# The overview's cut: 2x real time over the 2D render's span (media/render.py: from t0 to 1.5 s
# after the touchdown).
c clip --frames "$out/frames" --flight "$out/flight" --commit "$commit" "${story_args[@]}" --speed 2 \
  --t0 "$t0_2x" --t1-after-touchdown 1.5 --out "$out/hoverslam-3d-$flight-2x.mp4"
if [ "$flight" = crosswind ]; then
  c stills --stills "$out/stills" --flight "$out/flight" --commit "$commit" --out "$out"
  c sheet --frames "$out/frames" --flight "$out/flight" --commit "$commit" --out "$out/hoverslam-3d-contact-sheet.png"
  # The poster: the 2D poster's moment (T+20 s), as the overview shows it (2x).
  c frames --frames "$out/frames" --flight "$out/flight" --commit "$commit" --speed 2 --met 20 --poster \
    --prefix poster- --out "$out"
fi
# The set is published: no file of it may name this machine (public.py: no absolute path, home
# directory, user or host name, in text, in binary metadata or in raw bytes). It walks the whole
# folder but the intermediates (its own flight/, frames/ and stills/; scene.blend, scene.blend1), so
# a new output is checked without being named here.
# public-check:begin
"$py" "$here/public.py" --walk "$out" || { echo "make_3d.sh: an output names this machine" >&2; exit 1; }
# public-check:end
step "done: $out"
