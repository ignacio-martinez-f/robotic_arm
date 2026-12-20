#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# install_into_barc.sh -- copies the probe tower's barc_data/ (Gazebo world
# and model, touch routine) into BARC's data folder, where BARC finds an
# operator's own worlds, models and routines. BARC itself is not touched.
#
# The data folder is BARC's: $BARC_DATA_DIR, else $XDG_DATA_HOME/barc, else
# ~/.local/share/barc (barc_utils.paths). A file already there that differs
# is kept as <file>.<date>.bak first; one that is the same is left alone.
#
#   projects/probe_tower/scripts/install_into_barc.sh [--dry-run]
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
src="$here/../barc_data"
if [ -n "${BARC_DATA_DIR:-}" ]; then
    dest="$BARC_DATA_DIR"
else
    dest="${XDG_DATA_HOME:-$HOME/.local/share}/barc"
fi
dry=0
[ "${1:-}" = "--dry-run" ] && dry=1
stamp="$(date +%Y%m%d)"

cd "$src"
find worlds models routines -type f | sort | while read -r f; do
    to="$dest/$f"
    if [ -f "$to" ] && cmp -s "$f" "$to"; then
        echo "same     $to"
        continue
    fi
    if [ "$dry" = 1 ]; then
        echo "would copy $f -> $to"
        continue
    fi
    mkdir -p "$(dirname "$to")"
    if [ -f "$to" ]; then
        cp -p "$to" "$to.$stamp.bak"
        echo "kept     $to.$stamp.bak"
    fi
    cp "$f" "$to"
    echo "copied   $to"
done
