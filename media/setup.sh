#!/usr/bin/env bash
# Pinned media tools, installed without root under $MEDIA_CACHE
# (default ~/.cache/hoverslam/media):
#
#   venv/     Python packages of media/requirements.txt (matplotlib, Pillow, Playwright,
#             imageio-ffmpeg, whose static ffmpeg 4.2.2 has libx264)
#   node/     Node.js $NODE_VERSION (linux-x64), for the dashboard build
#   pw/       Playwright's Chromium for the dashboard captures
#
# Idempotent: a tool already at its pinned version is kept.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
. "$here/env.sh"

NODE_VERSION=v24.11.1
mkdir -p "$MEDIA_CACHE"

if [ ! -x "$MEDIA_CACHE/venv/bin/python" ]; then
  python3 -m venv "$MEDIA_CACHE/venv"
fi
"$MEDIA_CACHE/venv/bin/pip" install -q --disable-pip-version-check -r "$here/requirements.txt"

# Node.js is kept only if it runs at the pinned version and its npm runs too: an extraction cut short
# by a killed run fails one of them, and is replaced.
if [ "$("$MEDIA_CACHE/node/bin/node" --version 2>/dev/null || true)" != "$NODE_VERSION" ] \
   || ! PATH="$MEDIA_CACHE/node/bin:$PATH" "$MEDIA_CACHE/node/bin/npm" --version > /dev/null 2>&1; then
  rm -rf "$MEDIA_CACHE/node" "$MEDIA_CACHE/node.tar.xz"
  curl -fsSL "https://nodejs.org/dist/$NODE_VERSION/node-$NODE_VERSION-linux-x64.tar.xz" -o "$MEDIA_CACHE/node.tar.xz"
  mkdir -p "$MEDIA_CACHE/node"
  tar -xJf "$MEDIA_CACHE/node.tar.xz" -C "$MEDIA_CACHE/node" --strip-components=1
  rm -f "$MEDIA_CACHE/node.tar.xz"
fi

PLAYWRIGHT_BROWSERS_PATH="$MEDIA_CACHE/pw" "$MEDIA_CACHE/venv/bin/python" -m playwright install chromium >/dev/null

echo "setup.sh: python $("$MEDIA_CACHE/venv/bin/python" --version 2>&1 | cut -d' ' -f2)," \
  "node $("$MEDIA_CACHE/node/bin/node" --version), ffmpeg $("$MEDIA_CACHE/venv/bin/python" -c 'import imageio_ffmpeg as f; print(f.get_ffmpeg_version())')" >&2
