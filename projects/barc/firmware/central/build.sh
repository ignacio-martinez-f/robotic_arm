#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# Build the central's firmware.
#
#   build.sh hw|mock|all
#
# Each variant builds in its own directory (build_hw, build_mock) with its own
# sdkconfig. The first build fetches micro-ROS at its pinned commits and
# builds libmicroros, which takes several minutes and needs the network: run
# it in the background with a log. Both variants share the one libmicroros
# (it is built inside the component, not per build directory), and later
# builds are incremental. After the build, tools/check_arm_interfaces.sh
# confirms the library carries arm_interfaces as it is in the repo.
#
# This script only builds; flash.sh flashes.
set -u

# ---- Paths and settings ----

CENTRAL_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
FW_DIR=$(cd "$CENTRAL_DIR/.." && pwd)
IDF_DIR=${IDF_PATH:-$HOME/esp/esp-idf}
TARGET=esp32p4

# ---- Helpers ----

# Prints the usage line and exits with status 2.
usage() {
    echo "usage: $(basename "$0") hw|mock|all" >&2
    exit 2
}

# Puts idf.py on the PATH by sourcing ESP-IDF's export.sh, unless it is
# already there. Exits 1 when ESP-IDF cannot be loaded.
load_idf() {
    if ! command -v idf.py >/dev/null 2>&1; then
        # shellcheck disable=SC1091
        . "$IDF_DIR/export.sh" >/dev/null 2>&1 || {
            echo "cannot load ESP-IDF from $IDF_DIR" >&2
            exit 1
        }
    fi
}

# Builds one variant (hw or mock) in build_<variant>. The first time it also
# sets the target, which creates the build directory and its sdkconfig.
build_variant() {
    local variant=$1
    local build="$CENTRAL_DIR/build_$variant"
    local defaults="sdkconfig.defaults;sdkconfig.$variant"
    echo "=== central $variant ($build)"
    if [ -f "$build/CMakeCache.txt" ]; then
        idf.py -C "$CENTRAL_DIR" -B "$build" -DSDKCONFIG_DEFAULTS="$defaults" build || return 1
    else
        idf.py -C "$CENTRAL_DIR" -B "$build" -DSDKCONFIG_DEFAULTS="$defaults" \
            set-target "$TARGET" build || return 1
    fi
}

# ---- Arguments ----
[ $# -eq 1 ] || usage
case "$1" in
    hw|mock) variants=("$1") ;;
    all)     variants=(hw mock) ;;
    *)       usage ;;
esac

# ---- Build ----
load_idf
# The versions are pinned (main/idf_component.yml, dependencies.lock.esp32p4):
# the component manager must not ask the registry for newer ones. Asking also
# breaks today: the registry's metadata for esp_hosted fails its validator.
export IDF_COMPONENT_CHECK_NEW_VERSION=0
status=0
for v in "${variants[@]}"; do
    build_variant "$v" || { echo "build of $v failed" >&2; status=1; }
done
# ---- Check of the micro-ROS library ----
if [ "$status" -eq 0 ]; then
    bash "$FW_DIR/tools/check_arm_interfaces.sh" \
        "$CENTRAL_DIR/components/micro_ros_espidf_component" || status=1
fi
exit "$status"
