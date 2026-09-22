#!/bin/bash
# bootstrap.sh — Create the out-of-git "external" tree for BARC.
#
# `git clone` only restores versioned files. Runtime state (routes, tools,
# controller profiles) lives OUTSIDE git, as a sibling of the repo under the
# project umbrella:
#
#   <umbrella>/robotic_arm/            <- this repo
#   <umbrella>/robotic_arm_external/   <- created here (per project)
#       barc/  arm_control/
#
# This is BARC's own copy: the test bench carries its own bootstrap.sh, so
# either project can be checked out alone and still work. Run once after
# cloning; it is idempotent — safe to re-run.
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
EXTERNAL_ROOT="$(dirname "$REPO_ROOT")/robotic_arm_external"

echo "repo:     $REPO_ROOT"
echo "external: $EXTERNAL_ROOT"
echo

# 1. Per-project external tree (out-of-git runtime/state)
for d in barc arm_control; do
    mkdir -p "$EXTERNAL_ROOT/$d"
done
echo "[ok] external tree ready"

# 2. Report shared third-party infra (NOT installed here)
echo
echo "---- external infra (referenced via config/barc/paths.env; see projects/barc/dependencies.md) ----"
source "$REPO_ROOT/config/barc/paths.env"
chk() { if [ -e "$2" ]; then echo "[ok] $1"; else echo "[--] $1 MISSING — $2"; fi; }
chk "micro-ROS agent ws ($MICROROS_WS)" "$MICROROS_WS"

echo
echo "Next: build the ws (colcon build --symlink-install in projects/barc/ros2_ws)"
echo "and launch with scripts/barc/launch_barc.sh."
