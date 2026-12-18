#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
export LIBGL_ALWAYS_SOFTWARE=1
mkdir -p run
date +%s.%N >run/start.log
ffmpeg -nostdin -loglevel warning -y -f x11grab -draw_mouse 0 -video_size 1280x800 -framerate 20 \
    -i "$DISPLAY" -c:v libx264 -preset ultrafast -crf 17 -pix_fmt yuv420p run/rviz.mp4 &
rec=$!
finish() {
    kill -INT "$rec" 2>/dev/null || true
    wait "$rec" || true
    tail -60 run/launch.log || true
    tail -40 run/console.log || true
    tail -30 run/sitl/rover.log || true
    tail -1 run/telemetry.csv || true
}
trap finish EXIT
./demo.sh gui:=false
