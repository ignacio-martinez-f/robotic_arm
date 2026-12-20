#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# Fail when the central's micro-ROS build does not carry arm_interfaces as it
# is in the repo.
#
#   check_arm_interfaces.sh [<component dir>]
#
# Run by the CI after the central is built (and by central/build.sh). Checks:
#   1. the workspace's copy equals the package (Python caches aside);
#   2. every message of the package has its header in the library's include
#      tree, and libmicroros.a is newer than the copy it was built from;
#   3. libmicroros.a carries every message's type support (when an nm for
#      the target is on the PATH: riscv32-esp-elf-nm, from ESP-IDF).
# Any failure names what differs and exits 1.
set -euo pipefail

TOOLS_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
# shellcheck source=arm_interfaces_path.sh
. "$TOOLS_DIR/arm_interfaces_path.sh"
COMP=${1:-$TOOLS_DIR/../central/components/micro_ros_espidf_component}
copy="$COMP/micro_ros_src/src/extra_packages/arm_interfaces"
lib="$COMP/libmicroros.a"
inc="$COMP/include/arm_interfaces/arm_interfaces/msg"
status=0
fail() { echo "check_arm_interfaces: $*" >&2; status=1; }

[ -d "$copy" ] || { fail "no copy in the micro-ROS workspace ($copy)"; exit 1; }
[ -f "$lib" ] || { fail "no libmicroros.a ($lib)"; exit 1; }

if ! diff -r -q -x '__pycache__' -x '*.pyc' "$ARM_INTERFACES_DIR" "$copy"; then
    fail "the micro-ROS copy differs from $ARM_INTERFACES_DIR"
fi

nm_tool=""
command -v riscv32-esp-elf-nm >/dev/null 2>&1 && nm_tool=riscv32-esp-elf-nm
symbols=""
[ -n "$nm_tool" ] && symbols=$("$nm_tool" --defined-only "$lib" 2>/dev/null || true)

count=0
for msg in "$ARM_INTERFACES_DIR"/msg/*.msg; do
    name=$(basename "$msg" .msg)
    # TrajectoryChunk -> trajectory_chunk, the header rosidl generates.
    snake=$(echo "$name" | sed -E 's/([a-z0-9])([A-Z])/\1_\2/g' | tr '[:upper:]' '[:lower:]')
    [ -f "$inc/$snake.h" ] || fail "$name: no header $inc/$snake.h"
    [ "$lib" -nt "$copy/msg/$name.msg" ] || fail "$name: libmicroros.a is older than its copy"
    if [ -n "$nm_tool" ]; then
        sym="rosidl_typesupport_c__get_message_type_support_handle__arm_interfaces__msg__$name"
        grep -q "$sym" <<<"$symbols" || fail "$name: libmicroros.a has no $sym"
    fi
    count=$((count + 1))
done

if [ "$status" -eq 0 ]; then
    how="headers"
    [ -n "$nm_tool" ] && how="headers and type supports"
    echo "check_arm_interfaces: the micro-ROS build carries arm_interfaces as in the repo ($count messages, $how)"
fi
exit "$status"
