#!/usr/bin/env bash
# Launch the engine on a lane-lab level from anywhere (the loader resolves asset paths from
# the repo root, so this cds there first). Default: metro v2 with the lane-lab freeway, in play.
#   tools/lanelab_play.sh                 # metro v2, play mode (3-5 min load: roads + lots)
#   tools/lanelab_play.sh ring            # the ring city (loads in seconds)
#   tools/lanelab_play.sh hill --edit     # the hill junction, in the editor state
#   tools/lanelab_play.sh metro --editor  # the Qt editor shell instead of the viewer
set -euo pipefail
cd "$(dirname "$0")/.."
case "${1:-metro}" in
  metro) LEVEL=assets/levels/lanelab_metro.json ;;
  ring)  LEVEL=assets/levels/lanelab_ring.json ;;
  hill)  LEVEL=assets/levels/lanelab_hill.json ;;
  *.json) LEVEL="$1" ;;
  *) echo "usage: $0 [metro|ring|hill|<level.json>] [--edit] [--editor]"; exit 1 ;;
esac
shift $(( $# > 0 ? 1 : 0 ))
BIN=build-viewer/viewer
ARGS=()
for a in "$@"; do
  case "$a" in
    --editor) BIN=build-viewer/editor_app ;;
    *) ARGS+=("$a") ;;
  esac
done
[ -x "$BIN" ] || { echo "error: $BIN not built (cmake --build build-viewer --target $(basename "$BIN"))"; exit 1; }
echo "launching $BIN $LEVEL ${ARGS[*]:-} (a lane-lab level builds its roads at load; metro takes a few minutes)"
exec "$BIN" "$LEVEL" "${ARGS[@]}"
