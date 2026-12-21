#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# bootstrap.sh — Create the out-of-git "external" tree for the test bench.
#
# `git clone` only restores versioned files. Runtime state and the large
# third-party ESP-IDF component live OUTSIDE git, as a sibling of the repo under
# the project umbrella:
#
#   <umbrella>/robotic_arm/            <- this repo
#   <umbrella>/robotic_arm_external/   <- created here (per project)
#       test_bench/{runtime,esp_components}/
#
# This is the bench's own copy: BARC carries its own bootstrap.sh, so either
# project can be checked out alone and still work. Run once after cloning. It
# creates the external tree, wires the firmware's micro-ROS component symlink,
# and reports the third-party infra (micro-ROS agent, ESP-IDF, Pico SDK) which
# stays system-wide and is only referenced via projects/test_bench/config/paths.env
# (install it per dependencies.md). It is idempotent — safe to re-run.
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
EXTERNAL_ROOT="$(dirname "$REPO_ROOT")/robotic_arm_external"

echo "repo:     $REPO_ROOT"
echo "external: $EXTERNAL_ROOT"
echo

# ---- 1. Per-project external tree (out-of-git runtime/state) ----
for d in test_bench/runtime test_bench/esp_components; do
    mkdir -p "$EXTERNAL_ROOT/$d"
done
echo "[ok] external tree ready"

# ---- 2. Firmware micro-ROS component symlink (gitignored, machine-specific) ----
# Prefer the UDP variant if present; fall back to the base component.
ESPC="$EXTERNAL_ROOT/test_bench/esp_components"
if   [ -d "$ESPC/micro_ros_espidf_component_udp" ]; then TARGET="$ESPC/micro_ros_espidf_component_udp"
elif [ -d "$ESPC/micro_ros_espidf_component" ];     then TARGET="$ESPC/micro_ros_espidf_component"
else TARGET=""
fi
LINK="$REPO_ROOT/projects/test_bench/firmware/motor_controller_esp32p4/components/micro_ros_espidf_component"
if [ -n "$TARGET" ]; then
    mkdir -p "$(dirname "$LINK")"
    ln -sfn "$TARGET" "$LINK"
    echo "[ok] firmware component symlink -> $TARGET"
else
    echo "[--] esp_components is empty: clone the micro-ROS ESP-IDF component into"
    echo "     $ESPC/  then re-run this script (see projects/test_bench/dependencies.md)."
fi

# ---- 3. Report shared third-party infra (NOT installed here) ----
echo
echo "---- external infra (referenced via projects/test_bench/config/paths.env; see projects/test_bench/dependencies.md) ----"
source "$REPO_ROOT/projects/test_bench/config/paths.env"
chk() { if [ -e "$2" ]; then echo "[ok] $1"; else echo "[--] $1 MISSING — $2"; fi; }
chk "micro-ROS agent ws ($MICROROS_WS)" "$MICROROS_WS"
chk "ESP-IDF (~/esp/esp-idf)"           "$HOME/esp/esp-idf/export.sh"
chk "Pico SDK (\$PICO_SDK_PATH)"        "${PICO_SDK_PATH:-$HOME/pico/pico-sdk}"

echo
echo "Next: build firmware (idf.py build) and the ws (colcon build in"
echo "projects/test_bench/ros2_ws). The runtime config.yaml is auto-created on"
echo "first run from system_config's DEFAULT_CONFIG."
