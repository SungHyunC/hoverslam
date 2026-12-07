#!/usr/bin/env bash
# Format check, clippy (warnings are errors) and tests for the Cargo workspace.
set -euo pipefail
. "$(dirname "$0")/env.sh"
cd "$REPO_ROOT"
cargo fmt --all --check
cargo clippy --workspace --all-targets --locked -- -D warnings
cargo test --workspace --locked
