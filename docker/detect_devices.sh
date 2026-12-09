#!/bin/bash
# Writes .env for docker compose: the USB webcam's video node and the Pi revision code
# (RPi.GPIO in the sensors container cannot read it from /proc/device-tree).
# The /dev/videoN numbers depend on the boot order, so run it before "docker compose up":
#   ./docker/detect_devices.sh > .env
set -eo pipefail

video=""
for v in /sys/class/video4linux/video*; do
  [ "$(basename "$(readlink -f "$v/device/driver")")" = uvcvideo ] || continue
  [ "$(cat "$v/index" 2>/dev/null || echo 0)" = 0 ] || continue  # skip the metadata node
  video=/dev/$(basename "$v"); break
done
[ -n "$video" ] || { echo "no USB (uvcvideo) webcam found" >&2; exit 1; }

echo "VIDEO_DEVICE=$video"

revision=$(awk '/^Revision/ {print $3}' /proc/cpuinfo)
[ -n "$revision" ] && echo "RPI_LGPIO_REVISION=$revision"
exit 0
