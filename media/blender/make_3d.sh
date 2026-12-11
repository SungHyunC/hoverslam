#!/usr/bin/env bash
# Regenerates the 3D hero clip, its four stills and the contact sheet in media/blender/out from a
# clean checkout, in one command (Linux or WSL):
#
#   media/blender/make_3d.sh [--port-base 37000] [--samples 48] [--still-samples 512] [--skip-build]
#                            [--out DIR] (default media/blender/out) [--skip-render]
#
# --skip-render stops after check.py: the flights, scene.blend and check.json, no pictures.
#
# Blender 5.2: $BLENDER if set, else `blender` on PATH, else the newest
# "C:\Program Files\Blender Foundation\Blender */blender.exe" seen from WSL. Every Blender
# step runs at below-normal priority (build.py, check.py and render.py lower their own priority
# class or nice level first).
#
# Steps: a small venv (Pillow, imageio-ffmpeg, matplotlib's fonts) -> hs-fsw and hs-sim, as
# media/build.sh builds them -> the crosswind flight twice with tools/sil/hs_sil.py, plain and with
# hs-sim's --render-export, and a byte comparison of the two truth.csv (the export changes nothing)
# -> build.py (scene.blend) -> check.py (pose, contact, dynamics, wind; any failure stops here)
# -> render.py clip and stills (Cycles) -> compose.py clip, stills and contact sheet.
#
# Caches: $MEDIA_CACHE (default ~/.cache/hoverslam-3d): venv/, build/, work/. Outputs:
# media/blender/out/ (git-ignored). Ports: --port-base .. +199 for the two flights.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"

port=37000 samples=48 still_samples=512 build=1 render=1 out="$here/out"
while [ $# -gt 0 ]; do
  case "$1" in
    --port-base) port="$2"; shift ;;
    --samples) samples="$2"; shift ;;
    --still-samples) still_samples="$2"; shift ;;
    --skip-build) build=0 ;;
    --skip-render) render=0 ;;
    --out) out="$2"; shift ;;
    -h|--help) sed -n '2,22p' "$0"; exit 0 ;;
    *) echo "make_3d.sh: unknown option $1" >&2; exit 2 ;;
  esac
  shift
done

export MEDIA_CACHE="${MEDIA_CACHE:-$HOME/.cache/hoverslam-3d}"
. "$here/../env.sh"
mkdir -p "$out"
out="$(cd "$out" && pwd)"
work="$MEDIA_CACHE/work/3d"
mkdir -p "$MEDIA_CACHE" "$out" "$work"
step() { echo "== make_3d.sh: $*" >&2; }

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

if [ "$build" = 1 ]; then
  step "build hs-fsw and hs-sim"
  (cd "$REPO_ROOT" &&
    cmake -S fsw -B "$HS_BUILD_ROOT/fsw-faults" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo >/dev/null &&
    cmake --build "$HS_BUILD_ROOT/fsw-faults" --target hs_fsw &&
    cargo build --release --locked -p hs-sim)
fi
fsw="$HS_BUILD_ROOT/fsw-faults/hs-fsw"
sim="$CARGO_TARGET_DIR/release/hs-sim"

# ---- the flight, without and with the render export
step "flights (sil-precision's crosswind case, seed 1)"
rm -rf "$work/plain" "$work/export"
fly() {  # fly <out> [extra hs_sil args]
  local d="$1"; shift
  (cd "$REPO_ROOT" && python3 tools/sil/hs_sil.py --fsw "$fsw" --sim "$sim" \
    --scenario sim/scenarios/precision_crosswind.toml --sequence config/sequences/precision_landing.toml \
    --bounds tools/sil/precision_bounds.toml --seeds 1 --port-base "$port" --out "$d" "$@") > "$d.log" 2>&1 \
    || { echo "make_3d.sh: the flight in $d failed, see $d.log" >&2; exit 1; }
}
fly "$work/plain"
fly "$work/export" --sim-arg=--render-export --sim-arg="$work/export/seed-0001/sim/render"
a="$(sha256sum < "$work/plain/seed-0001/sim/truth.csv")"
b="$(sha256sum < "$work/export/seed-0001/sim/truth.csv")"
[ "$a" = "$b" ] || { echo "make_3d.sh: truth.csv differs with --render-export" >&2; exit 1; }
step "truth.csv identical with and without --render-export (${a%% *})"
rm -rf "$out/flight"
cp -r "$work/export/seed-0001" "$out/flight"

# ---- Blender: scene, checks, pictures
step "scene"
bl --python "$(bpath "$here/build.py")" -- --flight "$(bpath "$out/flight")" --out "$(bpath "$out/scene.blend")"
step "checks"
rm -f "$out/check.json"
bl "$(bpath "$out/scene.blend")" --python "$(bpath "$here/check.py")" -- \
  --flight "$(bpath "$out/flight")" --out "$(bpath "$out/check.json")" > "$work/check.log" 2>&1 \
  || { echo "make_3d.sh: check.py failed, see $out/check.json" >&2; exit 1; }
if [ "$render" = 0 ]; then
  step "done (--skip-render): $out/check.json"
  exit 0
fi
step "clip frames (Cycles, $samples samples)"
bl "$(bpath "$out/scene.blend")" --python "$(bpath "$here/render.py")" -- clip --out "$(bpath "$out/frames")" \
  --samples "$samples"
step "stills (Cycles, $still_samples samples)"
bl "$(bpath "$out/scene.blend")" --python "$(bpath "$here/render.py")" -- stills --out "$(bpath "$out/stills")" \
  --samples "$still_samples"

# ---- compose
step "compose"
commit="${HS_COMMIT:-$(git -C "$REPO_ROOT" rev-parse --short HEAD)}"  # HS_COMMIT: for a checkout WSL git cannot read
"$py" "$here/compose.py" clip --frames "$out/frames" --flight "$out/flight" --commit "$commit" \
  --out "$out/hoverslam-3d-crosswind.mp4"
"$py" "$here/compose.py" stills --stills "$out/stills" --flight "$out/flight" --commit "$commit" --out "$out"
"$py" "$here/compose.py" sheet --frames "$out/frames" --flight "$out/flight" --commit "$commit" \
  --out "$out/hoverslam-3d-contact-sheet.png"
step "done: $out/hoverslam-3d-crosswind.mp4, $out/hoverslam-3d-*.png"
