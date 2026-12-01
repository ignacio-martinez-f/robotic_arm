#!/usr/bin/env bash
# Flash the node's firmware (RP2040) from node/build/barc_node.uf2.
#
#   flash.sh
#
# Put the node in BOOTSEL first: hold its BOOTSEL button while plugging its
# USB in (or while pressing reset). Then either picotool (the one the Pico
# SDK builds into node/build) loads it, or the UF2 is copied onto the
# RPI-RP2 drive the board shows. It does not rebuild: node/build.sh first.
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
for mount in "/media/$USER/RPI-RP2" "/run/media/$USER/RPI-RP2"; do
    if [ -d "$mount" ]; then
        echo "copying $UF2 to $mount"
        cp "$UF2" "$mount/" && sync
        echo "done: the node reboots into the new firmware"
        exit 0
    fi
done
echo "no node in BOOTSEL found (picotool sees none, no RPI-RP2 drive):" >&2
echo "hold BOOTSEL while plugging the node's USB in, then run this again" >&2
exit 1
