#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# barc_headless.sh -- BARC from a terminal: everything up and connected, with
# no interface and no pad.
#
#   barc_headless.sh sim [world]
#   barc_headless.sh usb [device]
#   barc_headless.sh wifi
#
# For a machine with no screen, or a session over ssh: orders then go through
# barc_cmd.sh, to input_router like the interface's, and the whole of it is
# described in docs/en/barc/terminal.md.
#
# THE PORT IS REQUIRED
# With no interface there is no link panel to choose one from later, and a
# system left in NO PORT can do nothing until someone opens one. So without a
# port this prints how it is called and exits.
#
# IT IS THE LAUNCHER, NOT A SECOND ONE
# It runs `launch_barc.sh --none --port ...` and nothing else starts anything:
# what comes up, in which order, and what is left alone because it was
# already running are the launcher's, written once. What this adds is running
# it detached from the terminal, and waiting for CONNECTED while saying how it
# goes -- the nodes the launcher starts, and each step link_manager publishes
# on /link_state -- so the prompt comes back when orders can be given.
#
# Detached, the launcher has no console to close: stop.sh is the way down, as
# always. Its own output -- the roll call, and the watchdog's lines -- goes to
# LOG_HEADLESS (nodes_common.sh).
#
# WHAT IT STARTS
# Through launch_barc.sh --none: the system's nodes and the port's stack
# (sim_stack.sh or arm_stack.sh, by way of link_manager), but not the
# interface and not the pad.
#
# WHAT IT DOES NOT DO
# It does not stop anything (stop.sh), it does not enable the arm (it says how:
# barc_cmd.sh enable) and it does not start over a system that is already up.
#
# EXIT CODES
#   0  connected
#   1  bad arguments, or it did not connect (the reason is printed)
#   2  BARC was already up: nothing was started

set -u

# ---- Paths and the connection timeout ----
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
WS="$REPO_ROOT/projects/barc/ros2_ws"

# How long CONNECTED may take [s]: past sim_stack.sh's own 120 s for MoveIt to
# answer, with the start-up of the layer on top. Beyond it something is stuck,
# and waiting longer tells nothing more.
TIMEOUT=180

# ---- Usage ----
usage() {   # usage   -> prints how it is called
    echo "usage: $(basename "$0") sim [world] | usb [device] | wifi"
    echo ""
    echo "Starts BARC with no interface and no pad, opens that port and waits"
    echo "for CONNECTED. Then give it orders with:"
    echo "   $SCRIPT_DIR/barc_cmd.sh help"
    echo "and bring it down with:"
    echo "   $SCRIPT_DIR/stop.sh"
    echo ""
    echo "  sim [world]    the simulator; world as in barc_gazebo/worlds (arm_world.sdf by default)"
    echo "  usb [device]   the real arm over USB; device as /dev/serial/by-id/... (the first"
    echo "                 of a known chip by default)"
    echo "  wifi           the real arm over WiFi; this machine must be on the arm's network"
    echo ""
    echo "The whole terminal guide: $SCRIPT_DIR/../../../docs/en/barc/terminal.md"
}

# ---- Arguments ----
# launch_barc.sh takes the port and its option joined by the first ':'.
case "${1:-}" in
    sim|usb)
        [ $# -le 2 ] || { usage; exit 1; }
        PORT_ARG="$1${2:+:$2}" ;;
    wifi)
        [ $# -eq 1 ] || { usage; exit 1; }
        PORT_ARG=wifi ;;
    -h|--help)
        usage; exit 0 ;;
    *)
        usage; exit 1 ;;
esac

# ---- ROS and the shared helpers ----
# ROS's setup.bash files read unset variables, so `set -u` would kill them on
# their first line. It is loosened for that alone and tightened again.
set +u
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
set -u

source "$SCRIPT_DIR/nodes_common.sh"

# ---- A system already up is left alone ----
# The launcher would leave whatever is up alone, and link_manager, already
# born, would never see this port. Nothing is started over a running system;
# what it is doing is said instead, and the two ways on.
if is_up link_manager || is_up input_router; then
    echo "BARC is already up; nothing started."
    if read_link; then
        echo "   link: ${LINK_PORT:-no port}, phase $LINK_PHASE${LINK_DETAIL:+, \"$LINK_DETAIL\"}"
    fi
    echo "To open a port on it:     $SCRIPT_DIR/barc_cmd.sh connect ${PORT_ARG%%:*}"
    echo "To start over:            $SCRIPT_DIR/stop.sh"
    exit 2
fi

# ---- Start the launcher detached ----
: > "$LOG_HEADLESS"
echo "== starting BARC with no interface or pad, port ${PORT_ARG%%:*}"
setsid "$SCRIPT_DIR/launch_barc.sh" --none --port "$PORT_ARG" \
    > "$LOG_HEADLESS" 2>&1 < /dev/null &
LAUNCHER=$!

# ---- Progress report ----
# The launcher's lines worth repeating: each node it starts or leaves alone,
# and its closing count. The rest (the watchdog's) stays in its log.
WORTH='^== |already up|DID NOT START|STARTED AND DIED|FELL ON THE WAY|did NOT open|^All up|^Up is what'
shown=0
report_launcher() {   # report_launcher   -> prints the launcher's new lines worth repeating
    local total
    total=$(wc -l < "$LOG_HEADLESS")
    [ "$total" -gt "$shown" ] || return 0
    sed -n "$((shown + 1)),${total}p" "$LOG_HEADLESS" | grep -E -- "$WORTH" | sed 's/^ *//; s/^/   /'
    shown=$total
    return 0
}

# ---- Wait for CONNECTED ----
started=$SECONDS
last_link=""
while :; do
    sleep 2
    report_launcher
    if is_up link_manager && read_link; then
        now="${LINK_PORT}|${LINK_PHASE}|${LINK_DETAIL}"
        if [ "$now" != "$last_link" ]; then
            echo "   link: ${LINK_PORT:-no port}, $LINK_PHASE${LINK_DETAIL:+: $LINK_DETAIL}"
            last_link=$now
        fi
        case "$LINK_PHASE" in
            CONNECTED)
                report_launcher
                echo ""
                echo "CONNECTED via $LINK_PORT after $((SECONDS - started)) s, and DISABLED:"
                echo "Enable it:  $SCRIPT_DIR/barc_cmd.sh enable   (drives on, the first HOME, the tool's initial)"
                echo "Orders:     $SCRIPT_DIR/barc_cmd.sh help"
                echo "Stop it:    $SCRIPT_DIR/stop.sh"
                echo "Launcher:   $LOG_HEADLESS   (nodes: $LOG_NODES)"
                exit 0 ;;
            FAILED)
                echo ""
                echo "link_manager gave up on the port${LINK_DETAIL:+: $LINK_DETAIL}"
                echo "The stack is left up to look at; its account is in $LOG_LINK."
                echo "Close the port and try again:  $SCRIPT_DIR/barc_cmd.sh disconnect"
                echo "or bring it all down:           $SCRIPT_DIR/stop.sh"
                exit 1 ;;
        esac
    fi
    # A port this machine cannot offer is refused at once and the layer
    # stays in NO PORT; the launcher's closing count says so.
    if grep -q "did NOT open" "$LOG_HEADLESS"; then
        echo ""
        echo "the port was refused${LINK_DETAIL:+: $LINK_DETAIL}"
        echo "BARC is up with no port. Open another:  $SCRIPT_DIR/barc_cmd.sh connect sim"
        echo "or bring it all down:                  $SCRIPT_DIR/stop.sh"
        exit 1
    fi
    if ! kill -0 "$LAUNCHER" 2>/dev/null; then
        report_launcher
        echo ""
        echo "the launcher ended before CONNECTED; its output is in $LOG_HEADLESS"
        exit 1
    fi
    if [ $((SECONDS - started)) -ge "$TIMEOUT" ]; then
        echo ""
        echo "no CONNECTED after $TIMEOUT s; BARC is left as it is."
        echo "What is up:   $SCRIPT_DIR/launch_barc.sh --status"
        echo "Logs:         $LOG_HEADLESS, $LOG_NODES, $LOG_LINK"
        exit 1
    fi
done
