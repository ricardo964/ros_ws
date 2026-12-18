#!/bin/bash
# Writes .env for docker compose: the USB webcam's video node and the Pi revision code
# (RPi.GPIO in the containers cannot read it from /proc/device-tree).
# The /dev/videoN numbers depend on the boot order, so run it before "docker compose up":
#   ./docker/detect_devices.sh > .env
set -eo pipefail

video=""
for v in /sys/class/video4linux/video*; do
  [ "$(basename "$(readlink -f "$v/device/driver")")" = uvcvideo ] || continue
  [ "$(cat "$v/index" 2>/dev/null || echo 0)" = 0 ] || continue  # skip the metadata node
  video=/dev/$(basename "$v"); break
done
if [ -n "$video" ]; then
  echo "VIDEO_DEVICE=$video"
else
  echo "no USB (uvcvideo) webcam found: the camera service will use /dev/video0" >&2
fi

revision=$(awk '/^Revision/ {print $3}' /proc/cpuinfo)
[ -n "$revision" ] || { echo "no Raspberry Pi revision in /proc/cpuinfo" >&2; exit 1; }
echo "RPI_LGPIO_REVISION=$revision"
