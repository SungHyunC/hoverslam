#!/usr/bin/env bash
# Navigation cross-check (docs/nav.md section 10.3): build hs-nav-replay and
# hs-nav-compare (release), then run every filter implementation over the given
# sensor logs and compare them pairwise (tools/nav/crosscheck.py).
#
#   scripts/nav-crosscheck.sh [--no-build] [crosscheck.py options...] INPUT...   (--no-build may appear anywhere)
#   scripts/sil.sh --seeds 1-10 --jobs 4 --out out/sil --record-sensors
#   scripts/nav-crosscheck.sh --vector --conformance --jobs 4 out/sil
#
# INPUT: .hssens files or directories holding them. Results: out/nav-crosscheck/.
# Exit code: 0 every comparison agrees, 1 a comparison differs (or a log was refused by some
# implementations only, or read where section 10.1 requires a refusal), 2 a tool failed or usage error.
set -euo pipefail
. "$(dirname "$0")/env.sh"
cd "$REPO_ROOT"

build=1
args=()
for a in "$@"; do
  if [ "$a" = "--no-build" ]; then build=0; else args+=("$a"); fi
done

if [ "$build" = 1 ]; then
  cargo build --release --locked -p hs-nav-replay
fi

exec python3 tools/nav/crosscheck.py \
  --rust "$CARGO_TARGET_DIR/release/hs-nav-replay" \
  --compare "$CARGO_TARGET_DIR/release/hs-nav-compare" \
  "${args[@]}"
