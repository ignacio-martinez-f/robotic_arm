#!/bin/bash
# install_launcher.sh — Puts BARC on the desktop.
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
# Every entry carries --port sim: the launcher connects to nothing on its own
# (without --port the layer stays with NO PORT), and a double click is meant
# to open the system with the simulator. Starting with no port is done from a
# console.
#
# AN INSTALLATION SCRIPT: `set -e`
# It runs once, by hand, and writes one file. Any failed step leaves a
# launcher that is wrong in ways nobody would notice until the double click,
# so the first error stops it.

set -eu

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"

# The icon of the SOURCE tree, not the installed one: `colcon build` rebuilds
# install/ from scratch whenever it sees fit, and a desktop launcher left
# without its icon after a build looks broken without being so.
ICON="$REPO_ROOT/projects/barc/ros2_ws/src/barc_gui/icons/brazo6dof_256.png"
[ -f "$ICON" ] || ICON=applications-engineering

# A session in Spanish names the desktop folder Escritorio.
DESKTOP_DIR="$HOME/Desktop"
[ -d "$HOME/Escritorio" ] && DESKTOP_DIR="$HOME/Escritorio"
TARGET="$DESKTOP_DIR/barc.desktop"

cat > "$TARGET" <<DESKTOP
[Desktop Entry]
Version=1.0
Type=Application
Name=BARC
Comment=Bench Arm Remote Control: Gazebo + MoveIt2 and the application layer
Exec=bash -c "$SCRIPT_DIR/launch_barc.sh --port sim; read -p 'Press Enter to close...'"
Path=$SCRIPT_DIR
Terminal=true
Icon=$ICON
Categories=Development;Engineering;
Actions=Both;GuiOnly;PadOnly;None;Stop;

[Desktop Action Both]
Name=GUI and pad
Exec=bash -c "$SCRIPT_DIR/launch_barc.sh --both --port sim; read -p 'Press Enter to close...'"

[Desktop Action GuiOnly]
Name=GUI only
Exec=bash -c "$SCRIPT_DIR/launch_barc.sh --gui --port sim; read -p 'Press Enter to close...'"

[Desktop Action PadOnly]
Name=Pad only
Exec=bash -c "$SCRIPT_DIR/launch_barc.sh --pad --port sim; read -p 'Press Enter to close...'"

[Desktop Action None]
Name=No peripherals
Exec=bash -c "$SCRIPT_DIR/launch_barc.sh --none --port sim; read -p 'Press Enter to close...'"

[Desktop Action Stop]
Name=Stop
Exec=bash -c "$SCRIPT_DIR/stop.sh; read -p 'Press Enter to close...'"
DESKTOP

chmod +x "$TARGET"
# GNOME does not start a launcher that is not marked as trusted, and it fails
# silently: the icon appears and a double click does nothing.
gio set "$TARGET" metadata::trusted true 2>/dev/null || true

echo "launcher installed in: $TARGET"
echo "right-click it to choose the peripherals without being asked."
