#!/usr/bin/env bash
# The overview cut again with the 3D flight shots, a guard on everything else, and the
# before/after sheet (Linux or WSL):
#
#   media/make_all.sh --run-dir <dir> ...           # the 2D media in media/out: charts, stills,
#                                                   # the 2D renders, the ground-station clips
#   media/blender/make_3d.sh --flight crosswind     # and --flight s7, --flight x1
#   media/blender/overview_3d.sh --published <mp4> [--out DIR] [--review]
#
# --published <mp4>: the overview the new cut is compared with in the before/after sheet: the
# old side of its nine overview rows (the three clip rows set the 2D renders from media/out
# beside the 3D clips). It is only read: it is not cut, and the guard does not check it. Pass the
# overview you want to show the change from; to show what the 3D shots change, a cut with the 2D
# renders, such as a copy of an earlier run's $MEDIA_CACHE/work/overview/2d/hoverslam-overview.mp4
# or of an earlier published overview. It must be outside $MEDIA_CACHE/work/overview/, which
# this script empties before it reads the file: one inside is refused before anything is removed.
# Its sha256 goes into the log, and the first 12 hex digits into the sheet's source line.
#
# Writes DIR (default media/blender/out/overview/): hoverslam-overview.mp4, hoverslam-overview.vtt,
# storyboard.md and poster.jpg (the 3D crosswind frame at T+20 s), guard.json, stamps.json and
# before-after.png, and nothing else there: the media copy and both cuts are made in
# $MEDIA_CACHE/work/overview/, the only folder this script removes. --review accepts 3D clips
# composed at another commit than their frames (compose.py --review); not for publishing.
#
# Both cuts are made here by media/video.py from one copy of media/out: --flight-shots 2d (the
# 2D renders) and --flight-shots 3d (the three 3D 2x clips as clips/3d-<flight>-2x.mp4). They
# have the same scenes, captions and timings, so this script fails unless the two VTTs are equal
# byte for byte and every frame outside the three flight scenes is the same in both
# (overview_guard.py: every composed frame by sha256, and every encoded frame decoded, both exactly;
# video.py encodes each scene on its own, so nothing outside a flight scene depends on it). What that does not cover: the ground-station clips come from media/out, and
# make_all.sh records them again from the real dashboard on every run, so they are the same
# flight replayed, not the frames of another run's cut. The sheet shows each shot that differs from
# the --published overview: the three 3D clips beside the 2D renders, two moments of each flight
# scene, and one of each ground-station scene, the --published frame beside the new frame.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
media="$(cd "$here/.." && pwd)"

out="" published="" review=""
while [ $# -gt 0 ]; do
  case "$1" in
    --out) out="$2"; shift ;;
    --published) published="$2"; shift ;;
    --review) review="--review" ;;
    -h|--help) sed -n '2,26p' "$0"; exit 0 ;;
    *) echo "overview_3d.sh: unknown option $1" >&2; exit 2 ;;
  esac
  shift
done
[ -f "$published" ] || { echo "overview_3d.sh: --published <the overview to compare with> is required" >&2; exit 2; }
published="$(readlink -f -- "$published")" || { echo "overview_3d.sh: cannot resolve --published" >&2; exit 2; }
# Every path a removal depends on is resolved first (paths.sh: symbolic links, relative paths,
# trailing slashes); one that cannot be resolved stops the script before anything is removed.
# Everything this script makes is made in its own work folder in the cache, $w, and only there is
# anything removed; into --out it copies its named final files (RESULTS), overwriting those names
# and touching nothing else there.
. "$here/paths.sh"
MEDIA_CACHE="$(canonical_dir "${MEDIA_CACHE:-$HOME/.cache/hoverslam-3d}")"   || { echo "overview_3d.sh: cannot resolve MEDIA_CACHE" >&2; exit 2; }
export MEDIA_CACHE
out="$(canonical_dir "${out:-$here/out/overview}")" || { echo "overview_3d.sh: cannot resolve --out" >&2; exit 2; }
own_work overview_3d.sh "$MEDIA_CACHE/work" > /dev/null || exit 2
w="$(own_work overview_3d.sh "$MEDIA_CACHE/work/overview")" || exit 2
outside overview_3d.sh "$out" "$w" || exit 2
# The file --published names is read after $w is emptied: one inside it would be gone by then.
case "$published" in
  "$w"/*) echo "overview_3d.sh: --published $published is inside the work folder $w, which this script empties; copy it elsewhere first" >&2; exit 2 ;;
esac
py="$MEDIA_CACHE/venv/bin/python"
[ -x "$py" ] || { echo "overview_3d.sh: no venv at $MEDIA_CACHE/venv; run make_3d.sh first" >&2; exit 2; }
two="$media/out"
for f in data.json clips/render-crosswind.mp4 clips/render-s7.mp4 clips/render-x1.mp4 clips/gs-crosswind.mp4 \
         clips/gs-s7.mp4 clips/gs-x1.mp4; do
  [ -f "$two/$f" ] || { echo "overview_3d.sh: $two/$f is missing; run media/make_all.sh first" >&2; exit 2; }
done
for n in crosswind s7 x1; do
  for f in "$here/out/$n/hoverslam-3d-$n.mp4" "$here/out/$n/hoverslam-3d-$n-2x.mp4"; do
    [ -f "$f" ] || { echo "overview_3d.sh: $f is missing; run make_3d.sh --flight $n first" >&2; exit 2; }
  done
done
[ -f "$here/out/crosswind/poster.jpg" ] || { echo "overview_3d.sh: no 3D poster; run make_3d.sh --flight crosswind" >&2; exit 2; }
step() { echo "== overview_3d.sh: $*" >&2; }
pub_sha="$(sha256sum "$published" | cut -c1-64)"
step "--published: $(basename "$published"), sha256 $pub_sha"
rm -rf "${w:?}"
mkdir -p "$w"
RESULTS=(hoverslam-overview.mp4 hoverslam-overview.vtt storyboard.md poster.jpg guard.json stamps.json before-after.png)

step "the 3D clips' and poster's commits (stamp.py --composed-from)"
# The 3D clips (the overview's 2x, the sheet's real-time) and the poster: each was composed at the
# commit its 3D frames were rendered at (compose.py's .stamp.json); otherwise this stops, unless
# --review (frames for a look, not for publishing).
clips=()
for n in crosswind s7 x1; do clips+=("$here/out/$n/hoverslam-3d-$n-2x.mp4" "$here/out/$n/hoverslam-3d-$n.mp4"); done
"$py" "$here/stamp.py" --composed-from $review "${clips[@]}" "$here/out/crosswind/poster.jpg" \
  > "$w/stamps.json" || { echo "overview_3d.sh: a 3D clip was not composed at its frames' commit" >&2; exit 1; }
step "the overview's inputs: one copy of media/out, with the 3D 2x clips added"
m="$w/media"
mkdir -p "$m/clips"
cp -r "$two/data.json" "$two/stills" "$two/charts" "$m/"
cp "$two"/clips/gs-*.mp4 "$two"/clips/render-*.mp4 "$m/clips/"
for n in crosswind s7 x1; do cp "$here/out/$n/hoverslam-3d-$n-2x.mp4" "$m/clips/3d-$n-2x.mp4"; done

cutv() {  # cutv <2d|3d>: video.py over the copy, its outputs moved to $w/<2d|3d>/
  mkdir -p "$w/$1"
  "$py" "$media/video.py" --out "$m" --flight-shots "$1" --frame-hashes "$w/$1/frames.json"
  for f in hoverslam-overview.mp4 hoverslam-overview.vtt storyboard.md; do mv "$m/$f" "$w/$1/$f"; done
}
step "video.py --flight-shots 2d (the reference for the guard)"
cutv 2d
step "video.py --flight-shots 3d"
cutv 3d
cmp "$w/2d/hoverslam-overview.vtt" "$w/3d/hoverslam-overview.vtt" \
  || { echo "overview_3d.sh: the 3D overview's captions differ from the 2D overview's" >&2; exit 1; }

step "guard: every frame outside the flight scenes"
"$py" "$here/overview_guard.py" --data "$m/data.json" --two "$w/2d/hoverslam-overview.mp4" \
  --three "$w/3d/hoverslam-overview.mp4" --two-hashes "$w/2d/frames.json" --three-hashes "$w/3d/frames.json" \
  --out "$w/guard.json" || { echo "overview_3d.sh: the guard failed, see $w/guard.json" >&2; exit 1; }
for f in hoverslam-overview.mp4 hoverslam-overview.vtt storyboard.md; do cp "$w/3d/$f" "$w/$f"; done
cp "$here/out/crosswind/poster.jpg" "$w/poster.jpg"

step "before/after sheet"
# Flight spans (media/render.py, compose.py --speed 2): the 2x clips start at MET t0 (crosswind 1 s,
# s7 and x1 12 s), frame k at t0 + 2k/30; the real-time 3D clips start at MET 1 s (cut.T0), frame
# k at 1 + k/30. The overview's flight scenes start at 21 s (crosswind), 49 s (S7) and 72 s (X1)
# and show clip second t at scene second t; its ground-station scenes run 39-49 s, 62-72 s and
# 84-93 s. ffmpeg gives the first frame at or after the time asked, so each time is a quarter
# frame before the frame's own.
at() { "$py" -c "import sys; k=round(float(sys.argv[1])*30); print(f'{k/30-1/120:.4f}')" "$1"; }
r2() { at "$("$py" -c "import sys; print((float(sys.argv[2])-float(sys.argv[1]))/2)" "$1" "$2")"; }  # r2 <t0> <met>
r1() { at "$("$py" -c "import sys; print(float(sys.argv[1])-1.0)" "$1")"; }
rows=(
  --row "Crosswind clip, T+20.0 s|$two/clips/render-crosswind.mp4|$(r2 1 20)|$here/out/crosswind/hoverslam-3d-crosswind.mp4|$(r1 20)"
  --row "S7 clip, T+22.2 s (receiver B isolated at T+21.95)|$two/clips/render-s7.mp4|$(r2 12 22.2)|$here/out/s7/hoverslam-3d-s7.mp4|$(r1 22.2)"
  --row "X1 clip, T+16.2 s (just after the crash)|$two/clips/render-x1.mp4|$(r2 12 16.2)|$here/out/x1/hoverslam-3d-x1.mp4|$(r1 16.2)"
)
for mo in "26.0|overview 0:26, crosswind scene: T+11 s, the climb" \
          "36.0|overview 0:36, crosswind scene: T+31 s, the descent onto TP-1" \
          "44.0|overview 0:44, ground station (crosswind): recorded again from the same flight" \
          "51.6|overview 0:51.6, S7 scene: T+17.2 s, just after the fault's onset" \
          "54.1|overview 0:54.1, S7 scene: T+22.2 s, receiver B isolated" \
          "66.0|overview 1:06, ground station (S7): recorded again from the same flight" \
          "74.1|overview 1:14.1, X1 scene: T+16.2 s, replica B crashed and isolated" \
          "82.0|overview 1:22, X1 scene: T+32 s, the flight goes on" \
          "90.0|overview 1:30, ground station (X1): recorded again from the same flight"; do
  t="$(at "${mo%%|*}")"
  rows+=(--row "${mo#*|}|$published|$t|$w/hoverslam-overview.mp4|$t")
done
"$py" "$here/before_after.py" --out "$w/before-after.png" "${rows[@]}" \
  --source "source: media/blender/overview_3d.sh (the 2D renders from media/out, the --published overview, sha256 ${pub_sha:0:12}, the new cut)"
# The set is published: no file of it may name this machine (public.py), checked on every file
# that is copied out, binaries too.
# public-check:begin
"$py" "$here/public.py" "${RESULTS[@]/#/$w/}" || { echo "overview_3d.sh: an output names this machine" >&2; exit 1; }
# public-check:end
for f in "${RESULTS[@]}"; do cp "$w/$f" "$out/$f"; done
step "done: $out (the cuts, their frame hashes and the media copy stay in $w)"
