#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# Copy arm_interfaces into the central's micro-ROS build, and have
# libmicroros rebuilt when the copy changed.
#
#   sync_arm_interfaces.sh <component dir> <central project dir>
#
# Runs on every configure of the central (central/CMakeLists.txt), and the
# configure runs again whenever a file of arm_interfaces changes, so every
# build carries the package as it is in the repo. The link mock's copy fell
# behind once (it has no Drives.msg): a firmware built from an older copy
# still connects, because the agent matches topics by type name only, and
# reads the new layout wrong.
#
# Two places hold the copy:
#   <project>/extra_ros_packages/arm_interfaces
#       the component's EXTRA_ROS_PACKAGES: copied into the micro-ROS
#       workspace when the component creates it (the first build);
#   <component>/micro_ros_src/src/extra_packages/arm_interfaces
#       the workspace's own copy, which the component never refreshes.
#       When it differs from the package it is replaced, and what was built
#       from it is removed (arm_interfaces' build, the install tree,
#       libmicroros.a and its headers), so this build rebuilds the library.
#       The other packages keep their build trees: the rebuild is
#       incremental.
#
# check_arm_interfaces.sh, run by the CI after the build, verifies the result.
set -euo pipefail

[ $# -eq 2 ] || { echo "usage: $(basename "$0") <component dir> <project dir>" >&2; exit 2; }

TOOLS_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
# shellcheck source=arm_interfaces_path.sh
. "$TOOLS_DIR/arm_interfaces_path.sh"
COMP=$1
PROJECT=$2

# A clean copy of the package: what colcon needs, without Python caches.
stage="$PROJECT/extra_ros_packages"
rm -rf "$stage"
mkdir -p "$stage"
cp -r "$ARM_INTERFACES_DIR" "$stage/arm_interfaces"
find "$stage" -name '__pycache__' -type d -prune -exec rm -rf {} +
find "$stage" -name '*.pyc' -delete

ws="$COMP/micro_ros_src"
copy="$ws/src/extra_packages/arm_interfaces"
if [ ! -d "$ws/src" ]; then
    # No workspace yet: the component creates it on this build and copies
    # extra_ros_packages into it.
    echo "sync_arm_interfaces: first micro-ROS build, arm_interfaces goes in with it"
    exit 0
fi

if [ -d "$copy" ] && diff -r -q "$stage/arm_interfaces" "$copy" >/dev/null; then
    exit 0
fi

echo "sync_arm_interfaces: arm_interfaces changed; libmicroros will be rebuilt"
mkdir -p "$ws/src/extra_packages"
rm -rf "$copy"
cp -r "$stage/arm_interfaces" "$copy"
rm -rf "$ws/build/arm_interfaces" "$ws/install" "$ws/atomic_workaround" \
       "$COMP/libmicroros.a" "$COMP/include" "$COMP/esp32_toolchain.cmake"
