#!/usr/bin/env bash
# Navigation cross-check (docs/nav.md section 10.3): build hs-nav-replay and
# hs-nav-compare (release), then run every filter implementation over the given
# sensor logs and compare them pairwise (tools/nav/crosscheck.py).
#
#   scripts/nav-crosscheck.sh [--no-build] [--expect-logs N] [crosscheck.py options...] INPUT...
#   (--no-build and --expect-logs may appear anywhere; --expect-logs N fails with exit 2 unless the
#   INPUTs hold exactly N .hssens logs, so a SIL job that stops recording cannot shrink the check)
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
expect=""
args=()
inputs=()
takes_value=" --out --rust --compare --impl --require-management --vehicle --site --nav --tolerance --jobs "
skip=0
while [ $# -gt 0 ]; do
  a="$1"
  shift
  if [ "$a" = "--no-build" ]; then
    build=0
  elif [ "$a" = "--expect-logs" ]; then
    expect="${1:?--expect-logs needs a count}"
    shift
  else
    args+=("$a")
    if [ "$skip" = 1 ]; then
      skip=0
    elif [[ "$takes_value" == *" $a "* ]]; then
      skip=1
    elif [[ "$a" != -* ]]; then
      inputs+=("$a")
    fi
  fi
done

if [ -n "$expect" ]; then
  found=0
  if [ ${#inputs[@]} -gt 0 ]; then
    found="$(find "${inputs[@]}" -name '*.hssens' -type f 2>/dev/null | wc -l)"
  fi
  if [ "$found" -ne "$expect" ]; then
    echo "nav-crosscheck: expected $expect sensor logs under ${inputs[*]:-(no inputs)}, found $found" >&2
    exit 2
  fi
  echo "nav-crosscheck: $found sensor logs, as expected"
fi

if [ "$build" = 1 ]; then
  cargo build --release --locked -p hs-nav-replay
fi

exec python3 tools/nav/crosscheck.py \
  --rust "$CARGO_TARGET_DIR/release/hs-nav-replay" \
  --compare "$CARGO_TARGET_DIR/release/hs-nav-compare" \
  "${args[@]}"
