# Source this file. The repository's own build layout (scripts/env.sh), moved under the
# media cache so the media build never touches another checkout's build trees.
MEDIA_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export MEDIA_DIR
export MEDIA_CACHE="${MEDIA_CACHE:-$HOME/.cache/hoverslam/media}"
export HS_BUILD_ROOT="${HS_BUILD_ROOT:-$MEDIA_CACHE/build}"
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-$HS_BUILD_ROOT/target}"
. "$MEDIA_DIR/../scripts/env.sh"
export PLAYWRIGHT_BROWSERS_PATH="$MEDIA_CACHE/pw"
export PATH="$MEDIA_CACHE/node/bin:$PATH"
MEDIA_PY="$MEDIA_CACHE/venv/bin/python"
export MEDIA_PY
