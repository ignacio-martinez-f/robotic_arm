#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# restart_app.sh -- Restarts ONLY the application layer.
#
# USAGE
#   restart_app.sh        (no arguments)
#   It is the cure the node alarms name ("restart the layer") and what the
#   GUI's button runs.
#
# WHAT IT STOPS AND STARTS
#   Stops, then starts again, in start-up order: mode_manager, tool_manager,
#   routine_manager, input_router, motion_controller and, if it was on, the
#   pad. It brings back only what was there: if routine_manager or tool_manager
#   were not up, they do not appear now. A "restart" that also adds nodes
#   changes the installation through the back door, and would make the watchdog
#   raise an alarm for a node its list does not expect. They come back on the
#   open port's clock and with the tool they had on (see "The port").
#
#   The pad, if it was on, IS restarted with the layer: it asks through
#   input_router like the GUI, but unlike the GUI it is not the one asking for
#   the cure, and a wedged pad is cured by the same button as the rest. One
#   that was off stays off.
#
# WHAT IT DOES NOT DO
#   - It leaves Gazebo, MoveIt, link_manager, the interface and the watchdog
#     up: the one pressing the button is the GUI, and a cure that kills whoever
#     asked for it leaves the operator looking at a dead screen with no way to
#     know whether it worked.
#   - It does not move the arm. No node here commands the hardware on its own;
#     what is lost is whatever was running, which is what should be lost when
#     the layer is stuck.
#   - It does not run across link_manager. While a port opens or closes,
#     link_manager restarts motion_controller and tool_manager on the new
#     clock (restart_clock_nodes.sh); this script refuses to do the same at the
#     same time and says so.
#
# EXIT CODES
#   0  layer restarted
#   1  one of them did not start
#   2  refused, nothing touched

set -u

# ---- Paths and environment ----
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
WS="$REPO_ROOT/projects/barc/ros2_ws"

# ROS's setup.bash files read unset variables, so `set -u` would kill them on
# their first line. It is loosened for that alone and tightened again.
set +u
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
set -u

source "$SCRIPT_DIR/nodes_common.sh"

# The fallback when /tool_state cannot be read: none named, so tool_manager
# takes the one it wrote down last (fitted_tool.yaml, barc_utils/fitted.py).
FALLBACK_TOOL=""

# ---- Refusal ----
refuse() {   # refuse <reason>   -> exits 2, touching nothing
    # Said here and in the nodes' log. From the GUI's button this script runs
    # detached and nobody reads its output; the log keeps the reason the layer
    # was not restarted.
    echo "NOT restarting the layer: $1"
    echo "== restart_app.sh $(date -Iseconds): NOT restarting the layer: $1" >> "$LOG_NODES"
    exit 2
}

# ----------------------------------------------------------------------
# The port
# ----------------------------------------------------------------------
# Everything is noted before killing, and BEFORE warning the watchdog: each
# CLI reading can eat its whole timeout, and the margin expect_restart gives
# (35 s) has to be left for killing and starting, not for waiting on answers.
#
# motion_controller and tool_manager live on the open port's clock: simulated
# with SIM, wall with no port or with the real arm. motion_controller is not
# asked which clock it is on: it is exactly the node that may be hung or dead
# when this button is pressed, and with no answer it would come back on the
# wall clock with the simulator open, and the arm would stop moving. The clock
# comes from the PORT, which link_manager publishes, and link_manager is not
# restarted here.
#
#   SIM in CONNECTED or LINK_LOST      use_sim_time=true (in LINK_LOST, when
#                                      /clock comes back, link_manager goes
#                                      through the clock restart again)
#   CONNECTING or DISCONNECTING        refused: link_manager is half-way
#                                      through moving these same nodes'
#                                      clock, and two crossed restarts leave
#                                      whichever comes last, on whatever clock
#   anything else (no port, USB,       wall, the clock that never leaves
#   WIFI, FAILED, link_manager         anyone mute; when the port opens
#   silent)                            link_manager moves them to its own
#
# It also refuses while restart_clock_nodes.sh is running, whatever the phase:
# the same crossing, told by the process and not by the message.
if pgrep -f -- "$PATTERN_CLOCK_HELPER" >/dev/null 2>&1; then
    refuse "restart_clock_nodes.sh is moving motion_controller and tool_manager to another clock; wait for it to finish and ask again"
fi
SIM_CLOCK=false
if ! is_up link_manager; then
    echo "   no link_manager to say the port: wall clock"
elif ! read_link; then
    echo "   /link_state does not answer: wall clock"
else
    case "$LINK_PHASE" in
        CONNECTING)
            refuse "the port${LINK_PORT:+ $LINK_PORT} is opening (CONNECTING) and link_manager is about to restart the same motion_controller and tool_manager; wait for CONNECTED and ask again" ;;
        DISCONNECTING)
            refuse "the port${LINK_PORT:+ $LINK_PORT} is closing (DISCONNECTING) and link_manager is about to restart the same motion_controller and tool_manager; wait for it to finish and ask again" ;;
        CONNECTED|LINK_LOST)
            [ "$LINK_PORT" = SIM ] && SIM_CLOCK=true ;;
    esac
    echo "   link: ${LINK_PORT:-no port}, phase $LINK_PHASE"
fi
echo "   clock of motion_controller and tool_manager: use_sim_time=$SIM_CLOCK"

# Noted BEFORE killing: the only way to bring the layer back as it was.
HAD_ROUTINES=""; is_up routine_manager && HAD_ROUTINES=1
HAD_TOOL=""; is_up tool_manager && HAD_TOOL=1
HAD_PAD=""; is_up gamepad_driver && HAD_PAD=1

# The tool it had on, so it comes back with the same one (read_tool,
# nodes_common.sh).
TOOL=""
if [ -n "$HAD_TOOL" ]; then
    read_tool "$FALLBACK_TOOL"
fi

# ----------------------------------------------------------------------
# Down and up
# ----------------------------------------------------------------------
# The watchdog is warned BEFORE killing. Otherwise the cure for an alarm would
# raise another: while restarting, the nodes vanish for a few seconds, the
# watchdog misses them and raises a STOP that locks the arm right after the
# restart. It does not switch the watching off -- the conditions keep being
# published -- it only says that a missing node is accounted for.
#
# If the watchdog is not there, this fails and nothing happens: there would be
# nobody to raise an alarm.
timeout 10 ros2 service call /system_watchdog/expect_restart std_srvs/srv/Trigger {} >/dev/null 2>&1 || true

# The pad first, as in stop.sh: those that ask before those that obey. With
# its own joy_node (stop_pad, nodes_common.sh), and inside the expect_restart
# window, so its silence raises nothing either.
if [ -n "$HAD_PAD" ] && ! stop_pad; then
    echo "   gamepad_driver survived the stop; not starting another on top"
fi

# The watchdog is NOT in this list, and not by oversight: see nodes_common.sh.
stop_layer() {   # stop_layer <signal>
    local signal=$1
    kill_node "$signal" input_router run
    kill_node "$signal" motion_controller run
    kill_node "$signal" routine_manager launch
    kill_node "$signal" tool_manager launch
    kill_node "$signal" mode_manager run
}

# TERM, and KILL only for what is still up after 3 s; 2 s more at most for
# that to go. start_node() starts nothing over a survivor.
LAYER="input_router motion_controller routine_manager tool_manager mode_manager"
stop_layer -TERM
if ! wait_down 30 $LAYER; then
    stop_layer -KILL
    wait_down 20 $LAYER
fi
for n in $LAYER; do
    is_up "$n" && echo "   $n survived the stop; not starting another on top"
done

# Same order as the launcher's start-up: whoever publishes the state first,
# whoever reads it after.
start_node mode_manager 2 "$LOG_NODES" -- ros2 run barc_mode_manager mode_manager
if [ -n "$HAD_TOOL" ]; then
    # With no tool, fitted_tool is not passed: the launch leaves it empty.
    if [ -n "$TOOL" ]; then
        start_node tool_manager 3 "$LOG_NODES" -- ros2 launch barc_tool_manager tool_manager.launch.py fitted_tool:="$TOOL" use_sim_time:=$SIM_CLOCK
    else
        start_node tool_manager 3 "$LOG_NODES" -- ros2 launch barc_tool_manager tool_manager.launch.py use_sim_time:=$SIM_CLOCK
    fi
fi
[ -n "$HAD_ROUTINES" ] && start_node routine_manager 3 "$LOG_NODES" -- ros2 launch barc_routine_manager routine_manager.launch.py
start_node input_router 3 "$LOG_NODES" -- ros2 run barc_input_router input_router
start_node motion_controller 3 "$LOG_NODES" -- ros2 run barc_motion_controller motion_controller --ros-args -p use_sim_time:=$SIM_CLOCK
# The pad last, as the launcher starts it: after the door it asks through.
# A restarted layer is a new session for the pad's settings too: it comes back
# at its defaults (PAD_STATE, nodes_common.sh).
rm -f "$PAD_STATE"
[ -n "$HAD_PAD" ] && start_node gamepad_driver 3 "$LOG_NODES" -- "${PAD_COMMAND[@]}"

# The last one started has had nobody's margin run after it: two seconds of its
# own before the roll call, as in launch_barc.sh.
# ---- Roll call ----
sleep 2
MISSING=""
for n in mode_manager input_router motion_controller; do
    is_up "$n" || MISSING="$MISSING $n"
done
if [ -n "$HAD_PAD" ] && ! is_up gamepad_driver; then
    MISSING="$MISSING gamepad_driver"
fi
if [ -n "$MISSING" ]; then
    echo "layer restarted, but these did NOT start:$MISSING  (see $LOG_NODES)"
    exit 1
fi
echo "application layer restarted"
