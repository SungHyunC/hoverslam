#!/usr/bin/env bash
# The overview recut with the 3D flight shots, and the before/after sheet (Linux or WSL):
#
#   media/make_all.sh --run-dir <dir> ...           # the 2D media in media/out (charts, stills,
#                                                   # ground-station clips, the 2D overview)
#   media/blender/make_3d.sh --flight crosswind     # and --flight s7, --flight x1
#   media/blender/overview_3d.sh [--out DIR]
#
# Writes DIR (default media/blender/out/overview/): hoverslam-overview.mp4, hoverslam-overview.vtt,
# storyboard.md and poster.jpg (the 3D crosswind frame at T+20 s), plus before-after.png. The
# overview is media/video.py --flight-shots 3d over a copy of media/out with the three 3D 2x clips
# added as clips/3d-<flight>-2x.mp4: the same scenes, captions and timings, so the VTT must equal
# the 2D one byte for byte (this script fails otherwise). The sheet shows only the shots that
# change: each 3D clip beside the 2D render at one moment, and six moments of the overview, each
# the same second of both overviews.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
media="$(cd "$here/.." && pwd)"

out=""
while [ $# -gt 0 ]; do
  case "$1" in
    --out) out="$2"; shift ;;
    -h|--help) sed -n '2,15p' "$0"; exit 0 ;;
    *) echo "overview_3d.sh: unknown option $1" >&2; exit 2 ;;
  esac
  shift
done
export MEDIA_CACHE="${MEDIA_CACHE:-$HOME/.cache/hoverslam-3d}"
py="$MEDIA_CACHE/venv/bin/python"
[ -x "$py" ] || { echo "overview_3d.sh: no venv at $MEDIA_CACHE/venv; run make_3d.sh first" >&2; exit 2; }
two="$media/out"
for f in data.json hoverslam-overview.mp4 hoverslam-overview.vtt clips/render-crosswind.mp4 clips/render-s7.mp4 \
         clips/render-x1.mp4; do
  [ -f "$two/$f" ] || { echo "overview_3d.sh: $two/$f is missing; run media/make_all.sh first" >&2; exit 2; }
done
for n in crosswind s7 x1; do
  for f in "$here/out/$n/hoverslam-3d-$n.mp4" "$here/out/$n/hoverslam-3d-$n-2x.mp4"; do
    [ -f "$f" ] || { echo "overview_3d.sh: $f is missing; run make_3d.sh --flight $n first" >&2; exit 2; }
  done
done
[ -f "$here/out/crosswind/poster.jpg" ] || { echo "overview_3d.sh: no 3D poster; run make_3d.sh --flight crosswind" >&2; exit 2; }
out="${out:-$here/out/overview}"
mkdir -p "$out"
out="$(cd "$out" && pwd)"
step() { echo "== overview_3d.sh: $*" >&2; }

step "the overview's inputs: media/out, with the 3D 2x clips"
rm -rf "$out/media"
mkdir -p "$out/media/clips"
cp -r "$two/data.json" "$two/stills" "$two/charts" "$out/media/"
cp "$two"/clips/gs-*.mp4 "$out/media/clips/"
for n in crosswind s7 x1; do cp "$here/out/$n/hoverslam-3d-$n-2x.mp4" "$out/media/clips/3d-$n-2x.mp4"; done

step "video.py --flight-shots 3d"
"$py" "$media/video.py" --out "$out/media" --flight-shots 3d
cmp "$two/hoverslam-overview.vtt" "$out/media/hoverslam-overview.vtt" \
  || { echo "overview_3d.sh: the 3D overview's captions differ from the 2D overview's" >&2; exit 1; }
for f in hoverslam-overview.mp4 hoverslam-overview.vtt storyboard.md; do mv "$out/media/$f" "$out/$f"; done
cp "$here/out/crosswind/poster.jpg" "$out/poster.jpg"
rm -rf "$out/media"

step "before/after sheet"
# Flight spans (media/render.py, compose.py --speed 2): the 2x clips start at MET t0 (crosswind 1 s,
# s7 and x1 12 s), frame k at t0 + 2k/30; the real-time 3D clips start at MET 1 s (cut.T0), frame
# k at 1 + k/30. The overview's flight scenes start at 21 s (crosswind), 49 s (S7) and 72 s (X1)
# and show clip second t at scene second t. ffmpeg gives the first frame at or after the time asked,
# so each time is a quarter frame before the frame's own.
at() { "$py" -c "import sys; k=round(float(sys.argv[1])*30); print(f'{k/30-1/120:.4f}')" "$1"; }
r2() { at "$("$py" -c "import sys; print((float(sys.argv[1])-float(sys.argv[2]))/2)" "$2" "$1")"; }  # r2 <t0> <met>
r1() { at "$("$py" -c "import sys; print(float(sys.argv[1])-1.0)" "$1")"; }
rows=(
  --row "Crosswind clip, T+20.0 s|$two/clips/render-crosswind.mp4|$(r2 1 20)|$here/out/crosswind/hoverslam-3d-crosswind.mp4|$(r1 20)"
  --row "S7 clip, T+22.0 s (0.05 s after isolation)|$two/clips/render-s7.mp4|$(r2 12 22)|$here/out/s7/hoverslam-3d-s7.mp4|$(r1 22)"
  --row "X1 clip, T+16.2 s (just after the crash)|$two/clips/render-x1.mp4|$(r2 12 16.2)|$here/out/x1/hoverslam-3d-x1.mp4|$(r1 16.2)"
)
for m in "26.0|overview 0:26, crosswind scene: T+11 s, the climb" \
         "36.0|overview 0:36, crosswind scene: T+31 s, the descent onto TP-1" \
         "51.6|overview 0:51.6, S7 scene: T+17.2 s, just after the fault's onset" \
         "54.1|overview 0:54.1, S7 scene: T+22.2 s, receiver B isolated" \
         "74.1|overview 1:14.1, X1 scene: T+16.2 s, replica B crashed and isolated" \
         "82.0|overview 1:22, X1 scene: T+32 s, the flight goes on"; do
  t="$(at "${m%%|*}")"
  rows+=(--row "${m#*|}|$two/hoverslam-overview.mp4|$t|$out/hoverslam-overview.mp4|$t")
done
"$py" "$here/before_after.py" --out "$out/before-after.png" "${rows[@]}" \
  --source "source: media/blender/overview_3d.sh (frames from media/out and media/blender/out)"
step "done: $out"
