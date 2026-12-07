# Source this file: build outputs live on the Linux filesystem, not under /mnt/c.
# Override HS_BUILD_ROOT to put them elsewhere (CI uses the workspace).
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export REPO_ROOT
export HS_BUILD_ROOT="${HS_BUILD_ROOT:-$HOME/.cache/hoverslam}"
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$HS_BUILD_ROOT/target}"
if [ -f "$HOME/.cargo/env" ]; then
  # shellcheck disable=SC1091
  . "$HOME/.cargo/env"
fi
