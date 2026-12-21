#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# install.sh — Install the test-bench desktop launcher(s) into ~/Desktop,
# substituting @REPO_ROOT@ from projects/test_bench/config/paths.env so the Exec path is centralized.
set -euo pipefail

# ---- Install each launcher template ----
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/../../config/paths.env"
DEST="$HOME/Desktop"

for tpl in "$HERE"/*.desktop.in; do
    name="$(basename "${tpl%.in}")"
    out="$DEST/$name"
    sed "s|@REPO_ROOT@|$REPO_ROOT|g" "$tpl" > "$out"
    chmod +x "$out"
    gio set "$out" metadata::trusted true 2>/dev/null || true
    echo "installed $out"
done
