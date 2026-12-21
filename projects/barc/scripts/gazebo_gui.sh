#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# gazebo_gui.sh -- Opens Gazebo's window, apart from the server already
# running.
#
# USAGE
#   gazebo_gui.sh        (no arguments)
#   Run by the interface's Utilities menu, or by hand. The simulator itself is
#   started and stopped by sim_stack.sh (through link_manager).
#
# WHAT IT STARTS
#   One `gz sim -g` client in a session of its own, with the camera
#   configuration of barc_gazebo. The simulator starts without a window: the
#   interface runs maximised and leaves no room to watch both, and a server
#   with no window costs noticeably less machine. The window is opened when
#   the scene needs seeing -- collisions, the world, the physics -- and closed
#   when it does not.
#
# WHAT IT DOES NOT DO
#   It does not start the simulator: with no server running there is nothing
#   to look at and it exits 1. Closing the window does not stop the
#   simulation: the window is a client, and the server stays up publishing
#   /joint_states, which is all the watchdog judges the arm by. It can be
#   opened and closed as many times as needed. It does not close the window
#   either; that is done by the window itself, or by stop.sh with the rest.
#
# EXIT CODES
#   0  the window was launched, or one was already open
#   1  no simulator server is running

# ---- Paths and environment ----
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
WS="$REPO_ROOT/projects/barc/ros2_ws"

# ROS's setup.bash files read unset variables, so `set -u` would kill them on
# their first line. It is loosened for that alone and tightened again.
set +u
source /opt/ros/jazzy/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
set -u

source "$SCRIPT_DIR/nodes_common.sh"

# ---- Checks ----
# Only one. Opening a second gives no error: it gives two identical windows on
# top of each other and nobody is sure which one they are looking at.
if pgrep -f -- "$PATTERN_GZ_WINDOW" >/dev/null 2>&1; then
    echo "Gazebo's window is already open"
    exit 0
fi

if ! pgrep -f -- "$PATTERN_GZ_SERVER" >/dev/null 2>&1; then
    echo "the simulator is not running: there is nothing to look at"
    exit 1
fi

# ---- Launch ----
# The camera configuration of barc_gazebo, so the scene appears framed and not
# far away.
CONFIG="$WS/install/barc_gazebo/share/barc_gazebo/config/gui.config"
ARGS="-g --force-version 8"
[ -f "$CONFIG" ] && ARGS="$ARGS --gui-config $CONFIG"

# Detached from the terminal that launched it: whoever opened it -- the
# interface, or a console -- can close without taking the window with it.
LOG="${TMPDIR:-/tmp}/gazebo_gui.log"
setsid gz sim $ARGS >> "$LOG" 2>&1 < /dev/null &
echo "Gazebo's window launched (log in $LOG)"
