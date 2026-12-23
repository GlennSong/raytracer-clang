#!/bin/bash
# Draw a level with the Metal viewer at each given time of day, save one frame of each, and fail on a crash or a
# flat picture (docs/metal-parity-audit.md, Gates: river_town's crash and the white night both passed CI unseen,
# because CI compiled the Metal backend and never drew with it). It says a frame has something in it, not that the
# frame is right: look at the pictures for that.
#
#   tools/metal-frames.sh <viewer> <out dir> <level.json> <time>...      (a time: RT_TIME's, an hour or a moment)
#   RT_FRAMES_TIMEOUT=<seconds>   the longest wait for one frame (default 420; a first load grows its city)
set -uo pipefail
[ $# -ge 4 ] || { grep '^#  ' "$0"; exit 2; }
VIEWER="$1"; OUT="$2"; LEVEL="$3"; shift 3
mkdir -p "$OUT"
NAME="$(basename "$LEVEL" .json)"
failed=0
for t in "$@"; do
    png="$OUT/${NAME}_${t}.png"
    log="$OUT/${NAME}_${t}.log"
    rm -f "$png"
    RT_FRAME_DUMP="$png" RT_TIME="$t" RT_HIDE_UI=1 RT_AUDIO=null RT_GPU_TIME=1 MTL_DEBUG_LAYER=1 \
        "$VIEWER" "$LEVEL" >"$log" 2>&1 &
    pid=$!
    ended=0
    for _ in $(seq 1 "${RT_FRAMES_TIMEOUT:-420}"); do
        grep -q "FRAME DUMP\] wrote" "$log" && break
        kill -0 "$pid" 2>/dev/null || { ended=1; break; }
        sleep 1
    done
    kill "$pid" 2>/dev/null
    wait "$pid" 2>/dev/null
    status=$?
    if [ ! -s "$png" ]; then
        [ "$ended" = 1 ] && echo "FAIL $NAME $t: the viewer ended by itself (status $status) before the frame" \
                         || echo "FAIL $NAME $t: no frame in ${RT_FRAMES_TIMEOUT:-420} s"
        tail -40 "$log"
        failed=1
        continue
    fi
    sips -s format bmp "$png" --out "$OUT/frame.bmp" >/dev/null
    python3 "$(dirname "$0")/flat_frame.py" "$OUT/frame.bmp" "$NAME $t" || failed=1
    rm -f "$OUT/frame.bmp"
done
exit $failed
