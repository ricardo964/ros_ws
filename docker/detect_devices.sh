#!/bin/bash
# Writes .env for docker compose: the Pi revision code
# (RPi.GPIO in the containers cannot read it from /proc/device-tree).
#   ./docker/detect_devices.sh > .env
set -eo pipefail

revision=$(awk '/^Revision/ {print $3}' /proc/cpuinfo)
[ -n "$revision" ] || { echo "no Raspberry Pi revision in /proc/cpuinfo" >&2; exit 1; }
echo "RPI_LGPIO_REVISION=$revision"
