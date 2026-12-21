#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# install_launcher.sh -- Puts BARC on the desktop.
#
#   ./projects/barc/scripts/install_launcher.sh              icon on this machine
#   ./projects/barc/scripts/install_launcher.sh --box NAME   icon whose commands run in a distrobox
#
# It writes one file, barc.desktop, to the desktop folder and a copy to the
# applications menu. install.sh calls it. It starts nothing and installs no
# package; the icon runs launch_barc.sh (and stop.sh for its Stop action)
# only when it is double-clicked.
#
# The .desktop file is GENERATED instead of shipped, and not for convenience:
# the freedesktop specification requires `Exec` to be an absolute path or
# something on the PATH. It takes no relative paths. Keeping a ready-made one
# in the repo would mean keeping this machine's path, and on the next one it
# would not start.
#
# So the repo holds no absolute path and the desktop does, which is where it
# belongs.
#
# No entry opens a port: BARC starts in NO PORT, its base state, and the
# operator chooses simulator, USB or WiFi in the link panel of the interface.
# Which arm to talk to is the operator's choice, and a double click is not a
# choice. `launch_barc.sh --port ...` is still there for a console.
#
# Nor does any entry choose peripherals: the launcher opens the interface
# alone, and the pad is switched on from its Utilities menu the day it is
# wanted. So the right-click actions are two, BARC and Stop BARC; starting
# without a screen is a terminal's business (barc_headless.sh, docs/en/barc/terminal.md).
#
# IN A DISTROBOX: `--box NAME`
# On a machine whose distribution has no ROS 2 Jazzy, install.sh puts BARC in
# a distrobox. The icon is still this machine's, on this desktop, and each of
# its commands goes into the box first (`distrobox enter NAME -- ...`). The
# paths are the same inside and out: the box shares the home.
#
# WHAT IT DOES NOT DO
# It does not pick a port, a world or a peripheral for the entry, and it does
# not remove an icon it made earlier: running it again rewrites the same file.
#
# AN INSTALLATION SCRIPT: `set -e`
# It runs once, by hand, and writes one file. Any failed step leaves a
# launcher that is wrong in ways nobody would notice until the double click,
# so the first error stops it.

set -eu

# ---- Paths and the --box option ----
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"

INTO=""
if [ "${1:-}" = --box ]; then
    [ -n "${2:-}" ] || { echo "usage: install_launcher.sh [--box NAME]" >&2; exit 2; }
    INTO="distrobox enter $2 -- "
fi

# ---- Icon ----
# The icon of the SOURCE tree, not the installed one: `colcon build` rebuilds
# install/ from scratch whenever it sees fit, and a desktop launcher left
# without its icon after a build looks broken without being so.
ICON="$REPO_ROOT/projects/barc/ros2_ws/src/barc_gui/icons/arm6dof_256.png"
[ -f "$ICON" ] || ICON=applications-engineering

# ---- Desktop and menu folders ----
# The desktop folder's name is the session's language's (Escritorio, Bureau,
# Schreibtisch...): xdg-user-dir knows it on every freedesktop desktop.
DESKTOP_DIR=$(xdg-user-dir DESKTOP 2>/dev/null || true)
if [ -z "$DESKTOP_DIR" ] || [ "$DESKTOP_DIR" = "$HOME" ] || [ ! -d "$DESKTOP_DIR" ]; then
    DESKTOP_DIR="$HOME/Desktop"
    [ -d "$HOME/Escritorio" ] && DESKTOP_DIR="$HOME/Escritorio"
fi
mkdir -p "$DESKTOP_DIR"
TARGET="$DESKTOP_DIR/barc.desktop"
# The same entry in the applications menu, where every other program is.
MENU_DIR="$HOME/.local/share/applications"

# ---- The .desktop file ----
cat > "$TARGET" <<DESKTOP
[Desktop Entry]
Version=1.0
Type=Application
Name=BARC
Comment=Bench Arm Remote Control: Gazebo + MoveIt2 and the application layer
Exec=bash -c "$INTO$SCRIPT_DIR/launch_barc.sh; read -p 'Press Enter to close...'"
Path=$SCRIPT_DIR
Terminal=true
Icon=$ICON
Categories=Development;Engineering;
Actions=Barc;Stop;

[Desktop Action Barc]
Name=BARC
Exec=bash -c "$INTO$SCRIPT_DIR/launch_barc.sh; read -p 'Press Enter to close...'"

[Desktop Action Stop]
Name=Stop BARC
Exec=bash -c "$INTO$SCRIPT_DIR/stop.sh; read -p 'Press Enter to close...'"
DESKTOP

# ---- Mark it trusted and copy it to the menu ----
chmod +x "$TARGET"
# GNOME does not start a launcher that is not marked as trusted, and it fails
# silently: the icon appears and a double click does nothing.
gio set "$TARGET" metadata::trusted true 2>/dev/null || true
mkdir -p "$MENU_DIR"
cp "$TARGET" "$MENU_DIR/barc.desktop"
update-desktop-database "$MENU_DIR" 2>/dev/null || true

echo "launcher installed in: $TARGET${INTO:+ (opens BARC in the box: $INTO)}"
echo "and in the applications menu: $MENU_DIR/barc.desktop"
echo "double-click it for BARC with its interface; right-click it for Stop BARC."
