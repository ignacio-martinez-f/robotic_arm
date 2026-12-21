#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# Flash the central's firmware (ESP32-P4) through its USB-UART bridge.
#
#   flash.sh hw|mock [port]
#
# Writes what central/build.sh built (build_<variant>/flash_args) with
# esptool; it does not rebuild. port defaults to /dev/ttyACM0, the board's
# CH343 bridge (1a86:55d3). Only one process can hold that port: BARC's
# micro-ROS agent holds it while BARC is connected over USB, so bring BARC
# down first (scripts/stop.sh). The board resets into the new firmware.
#
# The hw variant drives the arm: flash it the first time with the MOTOR
# POWER OFF (docs/en/firmware/first_flash.md), the drivers' supply disconnected.
set -u

# ---- Paths and settings ----
CENTRAL_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
IDF_DIR=${IDF_PATH:-$HOME/esp/esp-idf}
FLASH_BAUD=${FLASH_BAUD:-460800}     # the CH343 takes this reliably

# ---- Helpers ----

# Prints the usage line and exits with status 2.
usage() {
    echo "usage: $(basename "$0") hw|mock [port]" >&2
    exit 2
}

# ---- Arguments ----
[ $# -ge 1 ] && [ $# -le 2 ] || usage
variant=$1
port=${2:-/dev/ttyACM0}
case "$variant" in hw|mock) ;; *) usage ;; esac

# ---- Checks before writing: a build exists, the port exists and is free,
# esptool is available ----
build="$CENTRAL_DIR/build_$variant"
if [ ! -f "$build/flash_args" ]; then
    echo "no build in $build: run central/build.sh $variant first" >&2
    exit 1
fi
if [ ! -e "$port" ]; then
    echo "no $port: is the board's USB connected? (ls /dev/serial/by-id/)" >&2
    exit 1
fi
if command -v fuser >/dev/null 2>&1 && fuser "$port" >/dev/null 2>&1; then
    echo "$port is in use (BARC's micro-ROS agent?): bring BARC down first" >&2
    exit 1
fi
if ! command -v esptool.py >/dev/null 2>&1; then
    # shellcheck disable=SC1091
    . "$IDF_DIR/export.sh" >/dev/null 2>&1 || {
        echo "cannot load ESP-IDF from $IDF_DIR" >&2
        exit 1
    }
fi

# ---- Flash ----
echo "flashing $variant ($(cat "$CENTRAL_DIR/version.txt" 2>/dev/null)) on $port"
cd "$build" || exit 1
python -m esptool --chip esp32p4 -p "$port" -b "$FLASH_BAUD" \
    --before default_reset --after hard_reset write_flash "@flash_args"
