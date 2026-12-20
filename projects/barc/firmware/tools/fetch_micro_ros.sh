#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# Put micro_ros_espidf_component, pinned and patched, where the central's
# build finds it.
#
#   fetch_micro_ros.sh <component dir>
#
# The component is third-party and not kept in the repo (the same rule as
# projects/test_bench/dependencies.md); this script is how it is obtained.
# It clones the component at the commit in central/micro_ros/sources.lock and
# applies BARC's changes to it, the same ones the link mock was proven with:
#
#   - colcon.meta replaced by central/micro_ros/colcon.meta (the custom
#     transport, the entity limits and the 16-frame stream histories the
#     trajectory chunks need: dependencies.md, section 7);
#   - idf_component.yml removed: it pulls esp_wifi_remote and esp_hosted,
#     which only the WiFi transport needs (Stage 2 decides how the WiFi
#     link brings them in);
#   - libmicroros.mk: the rcutils atomic workaround applied from IDF 5.3 on,
#     not only on 5.5 (without it the P4 fails to link on 5.3.5);
#   - libmicroros.mk: every "git clone -b <branch> <url> <dir>" rewritten to
#     barc_pinned_clone.sh, which checks out the commit the lock gives, so an
#     upstream commit never changes the firmware by itself.
#
# Runs on every configure of the central (central/CMakeLists.txt) and does
# nothing when the component is already there with the same lock, meta and
# scripts (a stamp file holds their hash). When any of them changed, the
# component is removed and fetched again, and libmicroros is rebuilt.
set -euo pipefail

[ $# -eq 1 ] || { echo "usage: $(basename "$0") <component dir>" >&2; exit 2; }

TOOLS_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
FW_DIR=$(cd "$TOOLS_DIR/.." && pwd)
UROS_CFG="$FW_DIR/central/micro_ros"
LOCK="$UROS_CFG/sources.lock"
META="$UROS_CFG/colcon.meta"
CLONE="$TOOLS_DIR/uros_pinned_clone.sh"
COMP=$1
STAMP="$COMP/.barc_fetch.sha256"

want=$(cat "$LOCK" "$META" "${BASH_SOURCE[0]}" "$CLONE" | sha256sum | cut -d' ' -f1)
if [ -f "$STAMP" ] && [ "$(cat "$STAMP")" = "$want" ] && [ -f "$COMP/libmicroros.mk" ]; then
    exit 0
fi

# The first non-comment line of the lock is the component itself.
read -r url sha < <(grep -Ev '^[[:space:]]*(#|$)' "$LOCK" | head -n 1)
echo "fetch_micro_ros: $url at $sha"

rm -rf "$COMP"
mkdir -p "$(dirname "$COMP")"
git init -q "$COMP"
git -C "$COMP" remote add origin "$url"
for attempt in 1 2 3; do
    git -C "$COMP" fetch -q --depth 1 origin "$sha" && break
    [ "$attempt" -eq 3 ] && { echo "fetch_micro_ros: cannot fetch $url $sha" >&2; exit 1; }
    sleep 5
done
git -C "$COMP" checkout -q FETCH_HEAD

cp -f "$META" "$COMP/colcon.meta"
rm -f "$COMP/idf_component.yml"
cp -f "$CLONE" "$COMP/barc_pinned_clone.sh"
chmod +x "$COMP/barc_pinned_clone.sh"
cp -f "$LOCK" "$COMP/barc_sources.lock"

mk="$COMP/libmicroros.mk"
sed -i -E \
    -e 's/\[ \$\(IDF_VERSION_MINOR\) -eq 5 \]/[ $(IDF_VERSION_MINOR) -ge 3 ]/' \
    -e 's#git clone -b [^ ]+ (https://[^ ]+) (src/[^ ;]+);#$(EXTENSIONS_DIR)/barc_pinned_clone.sh \1 \2;#' \
    "$mk"

# Each change must have landed: a component whose makefile moved on would
# otherwise build unpinned, or fail far from here.
if grep -q 'git clone' "$mk"; then
    echo "fetch_micro_ros: libmicroros.mk still clones unpinned:" >&2
    grep -n 'git clone' "$mk" >&2
    exit 1
fi
if ! grep -q 'IDF_VERSION_MINOR) -ge 3 \]' "$mk"; then
    echo "fetch_micro_ros: the atomic workaround was not widened to IDF 5.3" >&2
    exit 1
fi

echo "$want" > "$STAMP"
echo "fetch_micro_ros: ready in $COMP"
