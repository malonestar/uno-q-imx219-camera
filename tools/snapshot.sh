#!/bin/bash
# snapshot.sh [out.png] [WxH] -- take one colour-corrected photo.
# Runs the camera for ~3 s so exposure and white balance settle, then keeps the last frame.
# Extra wp_cam options go in WP_CAM_ARGS, e.g. WP_CAM_ARGS="--rotate 180 --mains 50".
OUT=${1:-photo.png}
SIZE=${2:-816x616}
HERE=$(dirname "$(readlink -f "$0")")
CAM=${WP_CAM_BIN:-$(command -v wp_cam || echo "$HERE/../wp_cam")}
"$CAM" --size "$SIZE" --fps 15 --frames 45 --format rgb $WP_CAM_ARGS | python3 "$HERE/frames2png.py" "$SIZE" "$OUT"
