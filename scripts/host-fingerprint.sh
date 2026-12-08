#!/usr/bin/env bash
# Host fingerprint for the cross-host determinism question (docs/sil.md,
# "Determinism"): CPU, glibc and its CPU-feature dispatch, toolchains, and a
# libm fingerprint of the Dryden turbulence inputs through the simulator's own
# code (sim/examples/libm_fingerprint.rs). The sil-precision CI job prints it;
# run it locally and compare the hashes.
#
#   scripts/host-fingerprint.sh [--out <dir>]     # <dir>/libm-fingerprint.txt: full listing
set -euo pipefail
cd "$(dirname "$0")/.."
. scripts/env.sh

out=""
if [ "${1:-}" = "--out" ]; then out="$2"; fi

section() { printf '\n== %s\n' "$1"; }

section "CPU (lscpu)"
lscpu | sed -n '1,20p'
section "glibc"
ldd --version | sed -n 1p
section "glibc CPU features (ld.so --list-diagnostics)"
ldso=/lib64/ld-linux-x86-64.so.2
if [ -x "$ldso" ] && "$ldso" --list-diagnostics >/dev/null 2>&1; then
  # The CPU model glibc saw and the features it enabled ("active"), which pick
  # the libm implementation (ifunc) on this host.
  "$ldso" --list-diagnostics | grep -E 'cpu_features\.(basic|preferred|isa_1)|\.active\[|hwcap' || true
else
  echo "(ld.so has no --list-diagnostics)"
fi
section "toolchains"
rustc -V
cargo -V
"${CXX:-c++}" --version | sed -n 1p
cmake --version | sed -n 1p
section "libm fingerprint (sim/examples/libm_fingerprint.rs)"
args=()
if [ -n "$out" ]; then
  mkdir -p "$out"
  args=(--out "$out/libm-fingerprint.txt")
fi
cargo run --quiet --release --locked -p hs-sim --example libm_fingerprint -- ${args[@]+"${args[@]}"}
