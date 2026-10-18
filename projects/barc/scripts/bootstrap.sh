#!/bin/bash
# bootstrap.sh -- Creates the out-of-git external tree for BARC.
#
# `git clone` only restores versioned files. Runtime state (routes, tools,
# controller profiles, extra worlds) lives OUTSIDE git, as a sibling of the
# repo under the project umbrella:
#
#   <umbrella>/robotic_arm/            <- this repo
#   <umbrella>/robotic_arm_external/   <- created here (per project)
#       barc/
#
# This is BARC's own copy: the test bench carries its own bootstrap.sh, so
# either project can be checked out alone and still work. Run it once after
# cloning; it is idempotent, safe to run again. install.sh runs it (--quiet).
#
# THE EXAMPLES
# A tree made here for the first time gets the examples of
# projects/barc/config/examples/ -- today one route, the whole vocabulary of the Routes
# page on geometry that flies in the simulator -- so a new installation opens
# with something to play. Only into a routes/ that does not exist yet: a
# route deleted on purpose is not brought back, and nothing of the user's is
# ever overwritten. The tool library and the pad's profiles need no example
# file: their nodes write the starter one the first time they run.
#
# AN INSTALLATION SCRIPT: `set -e`
# A step that fails leaves a half-made tree that the nodes would then fill
# with defaults in the wrong place, so the first error stops it.

set -eu

QUIET=0
[ "${1:-}" = --quiet ] && QUIET=1

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
EXTERNAL_ROOT="$(dirname "$REPO_ROOT")/robotic_arm_external"

echo "repo:     $REPO_ROOT"
echo "external: $EXTERNAL_ROOT"
echo

# The per-project external tree (out-of-git runtime state).
mkdir -p "$EXTERNAL_ROOT/barc"
echo "[ok] external tree ready"

EXAMPLES="$REPO_ROOT/projects/barc/config/examples"
if [ ! -e "$EXTERNAL_ROOT/barc/routes" ] && [ -d "$EXAMPLES/routes" ]; then
    mkdir -p "$EXTERNAL_ROOT/barc/routes"
    cp -n "$EXAMPLES"/routes/*.yaml "$EXTERNAL_ROOT/barc/routes/"
    echo "[ok] example routes: $(cd "$EXAMPLES/routes" && ls *.yaml | sed 's/\.yaml$//' | tr '\n' ' ')"
fi

# Shared third-party infrastructure is reported, NOT installed here.
echo
echo "---- external infra (referenced via projects/barc/config/paths.env; see projects/barc/dependencies.md) ----"
source "$REPO_ROOT/projects/barc/config/paths.env"
check() {   # check <label> <path>   -> prints [ok] or [--] MISSING
    if [ -e "$2" ]; then echo "[ok] $1"; else echo "[--] $1 MISSING: $2"; fi
}
check "micro-ROS agent ws ($MICROROS_WS)" "$MICROROS_WS"

[ "$QUIET" = 1 ] && exit 0
echo
echo "Next: build the ws (colcon build --symlink-install in projects/barc/ros2_ws)"
echo "and launch with projects/barc/scripts/launch_barc.sh."
