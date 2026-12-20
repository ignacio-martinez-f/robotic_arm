#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# Clone one repository at the commit sources.lock pins for it.
#
#   barc_pinned_clone.sh <url> <dir>
#
# Copied into the micro-ROS component by fetch_micro_ros.sh, next to the lock
# (barc_sources.lock); the component's libmicroros.mk calls it in place of
# "git clone -b <branch>". A repository the lock does not name is an error,
# never a clone of whatever its branch holds today.
set -euo pipefail

[ $# -eq 2 ] || { echo "usage: $(basename "$0") <url> <dir>" >&2; exit 2; }
url=$1
dir=$2
lock="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/barc_sources.lock"

norm() { local u=${1%/}; echo "${u%.git}"; }
key=$(norm "$url")
sha=""
while read -r u s; do
    case "$u" in ''|\#*) continue ;; esac
    if [ "$(norm "$u")" = "$key" ]; then sha=$s; break; fi
done < "$lock"
if [ -z "$sha" ]; then
    echo "barc_pinned_clone: $url is not pinned in barc_sources.lock" >&2
    exit 1
fi

rm -rf "$dir"
git init -q "$dir"
git -C "$dir" remote add origin "$url"
for attempt in 1 2 3; do
    git -C "$dir" fetch -q --depth 1 origin "$sha" && break
    [ "$attempt" -eq 3 ] && { echo "barc_pinned_clone: cannot fetch $url $sha" >&2; exit 1; }
    sleep 5
done
git -C "$dir" checkout -q FETCH_HEAD
echo "barc_pinned_clone: $dir at $sha"
