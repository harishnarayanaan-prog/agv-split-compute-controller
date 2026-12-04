#!/usr/bin/env bash
set -euo pipefail

# Lock manual webcam exposure for steady 30 fps HSV tracking (Logitech C270 / V4L2)
DEFAULT_DEVICE="/dev/video0"
EXPOSURE_DYNAMIC_FRAMERATE="${EXPOSURE_DYNAMIC_FRAMERATE:-0}"
AUTO_EXPOSURE_MANUAL="${AUTO_EXPOSURE_MANUAL:-1}"
EXPOSURE_TIME_ABSOLUTE="${EXPOSURE_TIME_ABSOLUTE:-120}"

DEV="${1:-}"
if [ -z "$DEV" ]; then
  DEV=$(find /dev/v4l/by-id -maxdepth 1 -name '*video-index0' 2>/dev/null | head -n 1 || true)
fi
if [ -z "$DEV" ]; then
  DEV="$DEFAULT_DEVICE"
fi

if ! command -v v4l2-ctl >/dev/null 2>&1; then
  echo "Error: v4l2-ctl not found. Install v4l-utils (sudo apt install v4l-utils)." >&2
  exit 1
fi

if [ ! -e "$DEV" ]; then
  echo "Error: camera device not found at $DEV" >&2
  exit 1
fi

echo "Configuring manual exposure on $DEV ..."
v4l2-ctl -d "$DEV" --set-ctrl="exposure_dynamic_framerate=$EXPOSURE_DYNAMIC_FRAMERATE"
v4l2-ctl -d "$DEV" --set-ctrl="auto_exposure=$AUTO_EXPOSURE_MANUAL"
v4l2-ctl -d "$DEV" --set-ctrl="exposure_time_absolute=$EXPOSURE_TIME_ABSOLUTE"
echo "Done."
