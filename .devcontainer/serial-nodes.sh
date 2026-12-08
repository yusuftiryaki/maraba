#!/usr/bin/env bash
# Create USB-serial device nodes inside the dev container (runs on every start:
# the container's /dev is a fresh tmpfs each time).
#
# The kernel numbers these nodes deterministically — ttyUSBn = char 188:n,
# ttyACMn = char 166:n — so a node made now works for an adapter plugged in
# later. devcontainer.json grants the cgroup permission for both majors.
# With nothing plugged in, opening a node fails with ENXIO ("No such device
# or address"), which is the expected "adapter not connected" signal.
#
# Which ports are really present: ls /sys/class/tty | grep -E 'ttyUSB|ttyACM'
set -euo pipefail

for i in 0 1 2 3; do
  [ -e "/dev/ttyUSB$i" ] || sudo mknod -m 0660 "/dev/ttyUSB$i" c 188 "$i"
  [ -e "/dev/ttyACM$i" ] || sudo mknod -m 0660 "/dev/ttyACM$i" c 166 "$i"
done
sudo chgrp dialout /dev/ttyUSB[0-3] /dev/ttyACM[0-3]
