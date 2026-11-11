#!/usr/bin/env bash
# The Midi Fighter Twister's configuration editor in the browser (github.com/Phaeilo/mft-web-config,
# MIT; a static page using Web MIDI with SysEx): cloned into tools/ the first time, served on this
# computer only. Open the printed address in a Chromium-based browser (Chrome, Brave, Edge) with the
# Twister plugged into this computer, press the link button, allow MIDI access.
#
#   host/mft_web.sh [port]          (default 8770)
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DIR="$ROOT/tools/mft-web-config"
PORT="${1:-8770}"
if [[ ! -f "$DIR/index.html" ]]; then
    git clone --depth 1 https://github.com/Phaeilo/mft-web-config.git "$DIR"
fi
echo "Twister editor: http://localhost:$PORT  (Ctrl-C stops it)"
cd "$ROOT"
exec python3 -I -m http.server "$PORT" --bind 127.0.0.1 --directory "$DIR"
