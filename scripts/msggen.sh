#!/usr/bin/env bash
# Regenerate code from interface/messages.toml. Pass --check to only verify.
set -euo pipefail
. "$(dirname "$0")/env.sh"
cd "$REPO_ROOT"
cargo run --quiet --locked -p msggen -- --root "$REPO_ROOT" "$@"
