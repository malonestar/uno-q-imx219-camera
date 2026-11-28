#!/bin/bash
# compare.sh [WxH] -- one photo through the stock path (libcamera's software ISP) and one through
# wp_cam, same size, saved as stock.png and wp_cam.png in the current folder.
SIZE=${1:-816x616}; W=${SIZE%x*}; H=${SIZE#*x}
HERE=$(dirname "$(readlink -f "$0")")
CAM=${WP_CAM_BIN:-$(command -v wp_cam || echo "$HERE/../wp_cam")}
if pgrep -x wp_cam >/dev/null; then echo "camera busy: wp_cam is already running"; exit 1; fi
timeout -s INT 7 gst-launch-1.0 -q libcamerasrc ! video/x-raw,width=$W,height=$H ! videoconvert \
    ! video/x-raw,format=RGB ! fdsink fd=1 2>/dev/null | python3 "$HERE/frames2png.py" "$SIZE" stock.png
sleep 1
"$CAM" --size "$SIZE" --fps 15 --frames 45 --format rgb $WP_CAM_ARGS | python3 "$HERE/frames2png.py" "$SIZE" wp_cam.png
