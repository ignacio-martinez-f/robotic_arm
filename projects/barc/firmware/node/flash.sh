#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# Flash the node's firmware (RP2040) from node/build/barc_node.uf2.
#
#   flash.sh
#
# The order: picotool loads the UF2 when it sees a node in BOOTSEL; else, when
# the RPI-RP2 drive is mounted, the UF2 is copied onto it. With neither, a
# running node is put in BOOTSEL by itself: its USB serial port opened at
# 1200 baud (stty) makes the Pico SDK's USB console reboot the RP2040 into
# BOOTSEL, and the script then waits up to 20 s for the drive to be mounted.
# A node that does not answer: hold its BOOTSEL button while plugging its USB
# in (or while pressing reset), then run this again. The picotool built in
# node/build has no USB support, so only one installed on the PC loads.
# It does not rebuild: node/build.sh first. Disarm the arm first: while the
# node reboots the central hears no encoders.
set -u

NODE_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
UF2="$NODE_DIR/build/barc_node.uf2"
[ -f "$UF2" ] || { echo "no $UF2: run node/build.sh first" >&2; exit 1; }

PICOTOOL=$(command -v picotool || true)
[ -n "$PICOTOOL" ] || PICOTOOL=$(ls "$NODE_DIR"/build/_deps/picotool*/picotool 2>/dev/null | head -1)

if [ -n "$PICOTOOL" ] && "$PICOTOOL" info >/dev/null 2>&1; then
    echo "loading $UF2 with $PICOTOOL"
    "$PICOTOOL" load -x "$UF2"
    exit $?
fi

# The drive the RP2040 shows in BOOTSEL.
copy_to_drive() {
    for mount in "/media/$USER/RPI-RP2" "/run/media/$USER/RPI-RP2"; do
        if [ -d "$mount" ]; then
            echo "copying $UF2 to $mount"
            cp "$UF2" "$mount/" && sync
            echo "done: the node reboots into the new firmware"
            exit 0
        fi
    done
}
copy_to_drive
# None yet: a running node, by its port at 1200 baud (the drive is mounted
# by the desktop a few seconds later).
for port in /dev/serial/by-id/usb-Raspberry_Pi_Pico_*; do
    [ -e "$port" ] || continue
    echo "rebooting the node into BOOTSEL ($port at 1200 baud)"
    stty -F "$port" 1200 2>/dev/null || true
    for _ in $(seq 1 20); do
        sleep 1
        copy_to_drive
    done
done
echo "no node in BOOTSEL found (picotool sees none, no RPI-RP2 drive):" >&2
echo "hold BOOTSEL while plugging the node's USB in, then run this again" >&2
exit 1
