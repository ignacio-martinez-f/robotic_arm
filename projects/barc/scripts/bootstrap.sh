#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# bootstrap.sh -- Creates BARC's data folder, with the examples.
#
#   ./projects/barc/scripts/bootstrap.sh            create it and say what was done
#   ./projects/barc/scripts/bootstrap.sh --quiet    the same, without the closing hint
#                                                   (install.sh calls it this way)
#
# `git clone` only restores versioned files. The operator's data (routines,
# tools, pad profiles, extra worlds) lives OUTSIDE the repo, in the data
# folder every desktop program uses for its own:
#
#   ~/.local/share/barc/          ($XDG_DATA_HOME/barc; $BARC_DATA_DIR wins)
#       routines/  tools/  controller_profiles.yaml  worlds/
#
# The same folder whatever the repo is called or wherever it was cloned, so a
# moved or second clone finds the library the first one taught.
# barc_utils.paths.data_root() is the other half: the nodes read it there.
#
# It is optional: the nodes create what they need the first time they write
# (tools/, controller_profiles.yaml and worlds/ when their node starts,
# routines/ when a routine is taught). Idempotent.
#
# WHAT IT STARTS
# Nothing. It creates folders and copies files, and reports whether the
# micro-ROS agent workspace exists.
#
# THE EXAMPLES
# A data folder without a routines/ gets one filled with every *.yaml of
# projects/barc/config/examples/routines/ (cp -n: nothing existing is
# replaced), so a new installation opens with something to play. A routines/
# that already exists is left alone: a routine deleted on purpose is not
# brought back, and nothing of the operator's is ever overwritten.
#
# LEGACY LOCATIONS
# Two older layouts are migrated by copy, never by move:
#   - A data folder that does not exist yet is filled from
#     <parent of the repo>/robotic_arm_external/barc/ when that one exists:
#     its routines, tools.yaml, controller_profiles.yaml, worlds/ and an
#     unfinished teaching draft. The old folder is left as it was, with
#     anything else of yours beside them.
#   - A data folder that has routes/ and no routines/ gets routes/ copied to
#     routines/; routes/ stays. Nothing inside the files changes.
#
# WHAT IT DOES NOT DO
# It does not build or install anything: install.sh does that. It does not
# install the micro-ROS agent, it only reports it.
#
# AN INSTALLATION SCRIPT: `set -e`
# A step that fails leaves a half-made folder, so the first error stops it.

set -eu

# ---- Options and paths ----
QUIET=0
[ "${1:-}" = --quiet ] && QUIET=1

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BARC_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
REPO_ROOT="$(cd "$BARC_ROOT/../.." && pwd)"
DATA_DIR="${BARC_DATA_DIR:-${XDG_DATA_HOME:-$HOME/.local/share}/barc}"
OLD_DIR="$(dirname "$REPO_ROOT")/robotic_arm_external/barc"
EXAMPLES="$BARC_ROOT/config/examples"

# ---- Copy from the legacy data location ----
echo "repo: $REPO_ROOT"
echo "data: $DATA_DIR"

if [ ! -e "$DATA_DIR" ] && [ -d "$OLD_DIR" ]; then
    mkdir -p "$DATA_DIR"
    for item in tools.yaml controller_profiles.yaml worlds teach_draft.yaml; do
        [ -e "$OLD_DIR/$item" ] && cp -a "$OLD_DIR/$item" "$DATA_DIR/"
    done
    # The legacy folder names its routines folder routes/.
    [ -d "$OLD_DIR/routes" ] && cp -a "$OLD_DIR/routes" "$DATA_DIR/routines"
    echo "[ok] data copied from $OLD_DIR (left there as it was)"
fi

# ---- The data folder ----
mkdir -p "$DATA_DIR"
echo "[ok] data folder ready"

# ---- routes/ to routines/ ----
# A data folder with routes/ and no routines/ gets routes/ copied to
# routines/; routes/ is left as it was. Nothing inside the files changes.
if [ ! -e "$DATA_DIR/routines" ] && [ -d "$DATA_DIR/routes" ]; then
    cp -a "$DATA_DIR/routes" "$DATA_DIR/routines"
    echo "[ok] routes/ copied to routines/ (routes are routines now; routes/ left as it was)"
fi

# ---- Example routines ----
if [ ! -e "$DATA_DIR/routines" ] && [ -d "$EXAMPLES/routines" ]; then
    mkdir -p "$DATA_DIR/routines"
    cp -n "$EXAMPLES"/routines/*.yaml "$DATA_DIR/routines/"
    echo "[ok] example routines: $(cd "$EXAMPLES/routines" && ls *.yaml | sed 's/\.yaml$//' | tr '\n' ' ')"
fi

# ---- micro-ROS agent workspace: reported, NOT installed here ----
# shellcheck disable=SC1091
source "$BARC_ROOT/config/paths.env"
if [ -e "$MICROROS_WS" ]; then
    echo "[ok] micro-ROS agent workspace ($MICROROS_WS)"
else
    echo "[--] micro-ROS agent workspace missing: $MICROROS_WS (only the USB and WiFi ports need it; install.sh --arm builds it)"
fi

# ---- Closing hint ----
[ "$QUIET" = 1 ] && exit 0
echo
echo "Next: projects/barc/scripts/install.sh, or by hand: colcon build --symlink-install"
echo "in projects/barc/ros2_ws, then projects/barc/scripts/launch_barc.sh."
