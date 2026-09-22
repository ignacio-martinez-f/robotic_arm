#!/bin/bash
# install.sh — Install the test-bench desktop launcher(s) into ~/Desktop,
# substituting @REPO_ROOT@ from config/test_bench/paths.env so the Exec path is centralized.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/../../../config/test_bench/paths.env"
DEST="$HOME/Desktop"

for tpl in "$HERE"/*.desktop.in; do
    name="$(basename "${tpl%.in}")"
    out="$DEST/$name"
    sed "s|@REPO_ROOT@|$REPO_ROOT|g" "$tpl" > "$out"
    chmod +x "$out"
    gio set "$out" metadata::trusted true 2>/dev/null || true
    echo "installed $out"
done
