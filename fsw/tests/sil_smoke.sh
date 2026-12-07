#!/usr/bin/env bash
# End-to-end SIL smoke test without the Rust simulator: the real hs-fsw process flies the
# hover-demo sequence against hs-fsw-fake-sim over loopback UDP.
#   sil_smoke.sh <hs-fsw> <hs-fsw-fake-sim> <repo-root> [port-base] [fake-sim args...]
set -euo pipefail
fsw=$1 sim=$2 root=$3 base=${4:-$((40000 + RANDOM % 5000))}
shift 4 || shift $#
"$fsw" --vehicle "$root/config/vehicle.toml" --config "$root/fsw/config/fsw.toml" \
  --sequence "$root/config/sequences/hover_demo.toml" --port-base "$base" \
  --handshake-timeout 10 &
fsw_pid=$!
trap 'kill $fsw_pid 2>/dev/null || true' EXIT
sim_rc=0
"$sim" --vehicle "$root/config/vehicle.toml" --port-base "$base" "$@" || sim_rc=$?
fsw_rc=0
wait $fsw_pid || fsw_rc=$?
trap - EXIT
echo "sil_smoke: fake-sim exit $sim_rc, hs-fsw exit $fsw_rc"
[ "$sim_rc" -eq 0 ] && [ "$fsw_rc" -eq 0 ]
