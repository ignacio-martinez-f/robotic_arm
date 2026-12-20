#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# bootstrap.sh -- Creates BARC's data folder, with the examples.
#
# `git clone` only restores versioned files. The operator's data (routines,
# tools, pad profiles, extra worlds) lives OUTSIDE the repo, in the data
# folder every desktop program uses for its own:
#
#   ~/.local/share/barc/          ($XDG_DATA_HOME/barc; $BARC_DATA_DIR wins)
#       routines/  tools.yaml  controller_profiles.yaml  worlds/
#
# The same folder whatever the repo is called or wherever it was cloned, so a
# moved or second clone finds the library the first one taught.
# barc_utils.paths.data_root() is the other half: the nodes read it there.
#
# It is optional: the nodes create what they need the first time they write
# (tools.yaml, controller_profiles.yaml and worlds/ when their node starts,
# routines/ when a routine is taught). install.sh runs it (--quiet). Idempotent.
#
# THE EXAMPLES
# A data folder made here for the first time gets the examples of
# projects/barc/config/examples/ -- today one routine, the whole vocabulary of
# the Routines page on geometry that flies in the simulator -- so a new
# installation opens with something to play. Only into a routines/ that does not
# exist yet: a routine deleted on purpose is not brought back, and nothing of
# the operator's is ever overwritten.
#
# FROM THE OLD PLACE
# Until 0.3.2 the data lived beside the repo, in
# <parent of the repo>/robotic_arm_external/barc/. A data folder that does not
# exist yet is filled from there when that one does: its routines, tools.yaml,
# controller_profiles.yaml, worlds/ and an unfinished teaching draft are
# COPIED, and the old folder is left as it was, with anything else of yours
# that lives beside them.
#
# AN INSTALLATION SCRIPT: `set -e`
# A step that fails leaves a half-made folder, so the first error stops it.

set -eu

QUIET=0
[ "${1:-}" = --quiet ] && QUIET=1

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BARC_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
REPO_ROOT="$(cd "$BARC_ROOT/../.." && pwd)"
DATA_DIR="${BARC_DATA_DIR:-${XDG_DATA_HOME:-$HOME/.local/share}/barc}"
OLD_DIR="$(dirname "$REPO_ROOT")/robotic_arm_external/barc"
EXAMPLES="$BARC_ROOT/config/examples"

echo "repo: $REPO_ROOT"
echo "data: $DATA_DIR"

if [ ! -e "$DATA_DIR" ] && [ -d "$OLD_DIR" ]; then
    mkdir -p "$DATA_DIR"
    for item in tools.yaml controller_profiles.yaml worlds teach_draft.yaml; do
        [ -e "$OLD_DIR/$item" ] && cp -a "$OLD_DIR/$item" "$DATA_DIR/"
    done
    # Routines were called routes then.
    [ -d "$OLD_DIR/routes" ] && cp -a "$OLD_DIR/routes" "$DATA_DIR/routines"
    echo "[ok] data copied from $OLD_DIR (left there as it was)"
fi

mkdir -p "$DATA_DIR"
echo "[ok] data folder ready"

# Until 0.3.4 routines were called routes, and so was their folder: copied
# once, and routes/ left as it was. Nothing inside the files changes.
if [ ! -e "$DATA_DIR/routines" ] && [ -d "$DATA_DIR/routes" ]; then
    cp -a "$DATA_DIR/routes" "$DATA_DIR/routines"
    echo "[ok] routes/ copied to routines/ (routes are routines now; routes/ left as it was)"
fi

if [ ! -e "$DATA_DIR/routines" ] && [ -d "$EXAMPLES/routines" ]; then
    mkdir -p "$DATA_DIR/routines"
    cp -n "$EXAMPLES"/routines/*.yaml "$DATA_DIR/routines/"
    echo "[ok] example routines: $(cd "$EXAMPLES/routines" && ls *.yaml | sed 's/\.yaml$//' | tr '\n' ' ')"
fi

# Shared third-party infrastructure is reported, NOT installed here.
# shellcheck disable=SC1091
source "$BARC_ROOT/config/paths.env"
if [ -e "$MICROROS_WS" ]; then
    echo "[ok] micro-ROS agent workspace ($MICROROS_WS)"
else
    echo "[--] micro-ROS agent workspace missing: $MICROROS_WS (only the USB and WiFi ports need it; install.sh --arm builds it)"
fi

[ "$QUIET" = 1 ] && exit 0
echo
echo "Next: projects/barc/scripts/install.sh, or by hand: colcon build --symlink-install"
echo "in projects/barc/ros2_ws, then projects/barc/scripts/launch_barc.sh."
