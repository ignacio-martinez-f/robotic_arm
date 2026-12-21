#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# barc_cmd.sh -- Orders to a running BARC from a terminal.
#
#   barc_cmd.sh <action> [argument...]   one of input_router's actions
#   barc_cmd.sh status                   mode, port and phase, routine in progress
#   barc_cmd.sh gui [on|off]             open the interface on the running system,
#                                        or close it and leave the system up
#   barc_cmd.sh pad on|off|status        switch the pad (gamepad.sh)
#   barc_cmd.sh help [command] [--es]    all of it, or one command in full;
#                                        --es in Spanish (--en, the default)
#
# THROUGH THE SAME DOOR AS THE INTERFACE
# An action goes to /input_router/ui_action, exactly what a button of the
# interface or of the pad sends: a terminal is one more peripheral, with no
# privilege they lack, and whatever input_router refuses to them it refuses
# here, saying why. So the vocabulary is input_router's, not this script's:
# `help` reads it from the command catalogue next to input_router's code
# (config/commands.yaml, kept equal to its _act_* methods by a test), and an
# action this script has never heard of still goes through and gets its
# answer there.
#
# WHAT THE ANSWER MEANS
# "accepted" is input_router's own: the request passed every check it can make
# by itself (the mode allows it, there is a port and an arm behind it) and was
# sent on. What the node behind it then says -- a refused rearm, a goal with
# no solution -- arrives on /ui/event_log, so the lines that arrive there in
# the next moments are printed below the answer.
#
# `stop` IS input_router's: it stops the routine or goal in progress. BARC itself
# comes down with stop.sh.
#
# The whole guide, with an example of every order: docs/en/barc/terminal.md.
#
# WHAT IT STARTS
# Nothing, except `gui on`, which opens the interface (and the translator) on
# a running system, and `pad on`, which starts the pad driver through
# gamepad.sh. `gui off` and `pad off` close only those.
#
# WHAT IT DOES NOT DO
# It does not start or stop BARC itself (launch_barc.sh, barc_headless.sh and
# stop.sh do), and it has no privilege over the interface: whatever
# input_router refuses to a button it refuses here.
#
# EXIT CODES
#   0  accepted, or done
#   1  refused (the reason is printed), or it did not start
#   2  bad arguments
#   3  input_router is not answering: BARC is not up

set -u

# ---- Paths and the command catalogue ----
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
WS="$REPO_ROOT/projects/barc/ros2_ws"

# The help of every command, this script's own and input_router's, comes from
# the command catalogue that every console reads (barc_gui's /help too):
# barc_input_router/config/commands.yaml, formatted by commands.py next to the
# router. Both are read from THIS tree's sources, so `help` works with BARC
# down and nothing sourced, and shows the vocabulary of the code beside it.
# A test of barc_input_router keeps the catalogue equal to the door's
# `_act_*` methods. /usr/bin/python3 on purpose: another Python first in the
# PATH (ESP-IDF's) may lack PyYAML.
ROUTER_PKG="$WS/src/barc_input_router"
COMMANDS_PY="$ROUTER_PKG/barc_input_router/commands.py"
CATALOGUE="$ROUTER_PKG/config/commands.yaml"

# ---- Help ----
usage() {   # usage [command] [--es|--en]   -> every command, or one; exit 0, 2 unknown
    /usr/bin/python3 "$COMMANDS_PY" terminal "$@"         --prog "$(basename "$0")" --file "$CATALOGUE" || return $?
    # Under the whole list (not under one command): where the rest is.
    if [ $# -eq 0 ] || { [ $# -eq 1 ] && [[ "$1" == --* ]]; }; then
        echo ""
        if [ "${1:-}" = "--es" ]; then
            echo "Arrancar sin pantalla: $SCRIPT_DIR/barc_headless.sh sim"
            echo "Bajar BARC:            $SCRIPT_DIR/stop.sh"
            echo "La guía completa:      $SCRIPT_DIR/../../../docs/en/barc/terminal.md"
        else
            echo "Start without a screen: $SCRIPT_DIR/barc_headless.sh sim"
            echo "Bring BARC down:        $SCRIPT_DIR/stop.sh"
            echo "The whole guide:        $SCRIPT_DIR/../../../docs/en/barc/terminal.md"
        fi
    fi
}

# ---- `help` runs with BARC down; everything else needs ROS ----
case "${1:-help}" in
    help|-h|--help)
        [ $# -gt 0 ] && shift
        # One topic, command or word at most (commands.py refuses two): the
        # flags --es and --en do not count. Several words go in quotes.
        words=0
        for a in "$@"; do [[ "$a" == --* ]] || words=$((words + 1)); done
        [ "$words" -le 1 ] || { usage; exit 2; }
        usage "$@"; exit $? ;;
esac

# ROS's setup.bash files read unset variables, so `set -u` would kill them on
# their first line. It is loosened for that alone and tightened again.
set +u
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
set -u

source "$SCRIPT_DIR/nodes_common.sh"

# ----------------------------------------------------------------------
# Talking to the system (the embedded rclpy helper)
# ----------------------------------------------------------------------
# One short-lived rclpy node, in Python rather than through `ros2 service
# call`: the argument goes in as a string with no YAML quoting to get wrong
# (`demo:once:0:0.5` is a mapping to YAML), and the states are read with the
# LATCHED profile their publishers use (barc_utils.qos), their constants turned
# into names from the messages themselves rather than copied here.
ros_helper() {   # ros_helper call <action> <argument> | status   -> exit 0, 1 refused, 3 no input_router
    python3 - "$@" <<'PY'
import os
import sys
import time

import rclpy
from barc_utils.qos import LATCHED
from barc_interfaces.msg import EventLog, LinkState, PlaybackState, SystemState
from barc_interfaces.msg import RoutineValue, RoutineValues
from barc_interfaces.srv import TriggerAction


def names(msg_type, prefix):
    """{value: NAME} of the constants of msg_type that start with prefix."""
    meta = type(msg_type)
    return {getattr(msg_type, k): k[len(prefix):]
            for k in dir(meta) if k.startswith(prefix)}


def call(node, action, argument):
    lines = []
    node.create_subscription(
        EventLog, "/ui/event_log",
        lambda m: lines.append(m), 50)
    cli = node.create_client(TriggerAction, "/input_router/ui_action")
    if not cli.wait_for_service(timeout_sec=5.0):
        print("input_router is not answering: is BARC up? "
              "(barc_headless.sh sim, or launch_barc.sh)")
        return 3
    req = TriggerAction.Request(action=action, argument=argument)
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
    res = fut.result()
    if res is None:
        print("input_router did not answer in 10 s")
        return 3
    print(("accepted: " if res.success else "refused: ") + res.message)
    # What the nodes behind the door say about it arrives on the event log.
    end = time.monotonic() + 1.5
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    levels = names(EventLog, "LEVEL_")
    for m in lines:
        print(f"   log [{m.source}] {levels.get(m.level, m.level)}: {m.text}")
    return 0 if res.success else 1


def status(node):
    got = {}
    for topic, kind in (("/system_state", SystemState),
                        ("/link_state", LinkState),
                        ("/playback_state", PlaybackState),
                        ("/routine_values", RoutineValues)):
        node.create_subscription(kind, topic,
                                 lambda m, t=topic: got.__setitem__(t, m),
                                 LATCHED)
    end = time.monotonic() + 4.0
    needed = ("/system_state", "/link_state", "/playback_state")
    while not all(t in got for t in needed) and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    # /routine_values is only there once a routine with logic has run: a
    # moment more for it, and only with a routine in progress.
    pb = got.get("/playback_state")
    if pb is not None and pb.state != PlaybackState.STATE_IDLE:
        end = time.monotonic() + 1.0
        while "/routine_values" not in got and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)

    st = got.get("/system_state")
    if st is None:
        print("mode:    nobody publishes /system_state (is mode_manager up?)")
    else:
        modes = names(SystemState, "MODE_")
        mode = modes.get(st.mode, st.mode)
        base = modes.get(st.base_mode, st.base_mode)
        line = f"mode:    {mode}"
        if base != mode:
            line += f" (base {base})"
        # The header line of the interface, when it says more than the mode.
        if st.status_message and st.status_message != mode:
            line += f" -- {st.status_message}"
        print(line)
        if st.estop_latched:
            print("stop:    LATCHED" + (" (physical button pressed)"
                                        if st.estop_hw else ""))
        if st.alarm_cause != SystemState.ALARM_NONE:
            causes = names(SystemState, "ALARM_")
            sev = names(SystemState, "SEVERITY_")
            print(f"alarm:   {causes.get(st.alarm_cause, st.alarm_cause)}, "
                  f"{sev.get(st.alarm_severity, st.alarm_severity)}: "
                  f"{st.alarm_detail}")

    ls = got.get("/link_state")
    if ls is None:
        print("port:    nobody publishes /link_state (is link_manager up?)")
    else:
        ports = {LinkState.SIM: "SIM", LinkState.USB: "USB",
                 LinkState.WIFI: "WIFI"}
        phase = names(LinkState, "PHASE_").get(ls.phase, ls.phase)
        line = f"port:    {ports.get(ls.port, 'no port')}, phase {phase}"
        if ls.detail:
            line += f" -- {ls.detail}"
        print(line)

    pb = got.get("/playback_state")
    if pb is None or pb.state == PlaybackState.STATE_IDLE:
        print("routine:   none in progress")
    else:
        state = names(PlaybackState, "STATE_").get(pb.state, pb.state)
        # In actions, as the interface counts them: a run of moves flown as
        # one trajectory, or a tool action. Counted from 1, the lap too. The
        # progress is the action's; a tool action reports only when it ends.
        kind = "tool" if pb.action_kind == PlaybackState.ACTION_TOOL else "move"
        done = (f"{pb.action_progress * 100:.0f} %, " if pb.action_progress >= 0 else "")
        print(f"routine:   {pb.routine_name}, {state}, action "
              f"{pb.action_index + 1} of {pb.action_count} ({kind}, steps "
              f"{pb.action_first_step + 1}-{pb.action_last_step + 1}), "
              f"{done}{pb.action_elapsed:.1f} s, lap {pb.laps_completed + 1}")
        if pb.waiting_for:
            print(f"waiting:   {pb.waiting_for}")
        # Its signals and variables as it sees them; ? is unknown (reads false).
        rv = got.get("/routine_values")
        if rv is not None and rv.routine == pb.routine_name and rv.values:
            tag = {RoutineValue.KIND_IN: "", RoutineValue.KIND_OUT: " (out)",
                   RoutineValue.KIND_VARIABLE: " (var)"}
            print("values:    " + ", ".join(
                f"{v.name}{tag.get(v.kind, '')}={v.text if v.known else '?'}"
                for v in rv.values))
    return 0


rclpy.init()
node = rclpy.create_node(f"barc_cmd_{os.getpid()}")
try:
    if sys.argv[1] == "call":
        code = call(node, sys.argv[2], sys.argv[3])
    else:
        code = status(node)
finally:
    node.destroy_node()
    rclpy.try_shutdown()
sys.exit(code)
PY
}

# ----------------------------------------------------------------------
# This script's own commands: status, gui, pad
# ----------------------------------------------------------------------
case "$1" in
status)
    [ $# -eq 1 ] || { usage; exit 2; }
    ros_helper status
    # The peripherals, by their processes: neither is asked anything, and
    # the interface publishes no heartbeat.
    gui="off"; is_up barc_gui && gui="on"
    pad="off"; is_up gamepad_driver && pad="on"
    echo "peripherals: interface $gui, pad $pad"
    exit 0 ;;

gui)
    [ $# -le 2 ] || { usage; exit 2; }
    case "${2:-on}" in
    on) ;;
    off)
        # The interface alone. Closing its window stops the whole system, so
        # this is the way to leave the system up without it. The translator
        # stays: it is cheap, it serves any interface opened again, and it is
        # watched as an optional node.
        if ! is_up barc_gui; then
            echo "the interface is not open"
            exit 0
        fi
        kill_node -TERM barc_gui
        if ! wait_down 50 barc_gui; then
            kill_node -KILL barc_gui
            wait_down 20 barc_gui || { echo "the interface did NOT close"; exit 1; }
        fi
        echo "interface closed; the rest of the system is still up"
        exit 0 ;;
    *)  usage; exit 2 ;;
    esac
    if ! is_up input_router; then
        echo "BARC is not up: there is nothing for the interface to show."
        echo "Start it with its interface:  $SCRIPT_DIR/launch_barc.sh"
        exit 3
    fi
    if is_up barc_gui; then
        echo "the interface is already open"
        exit 0
    fi
    # The same command line and screen the launcher uses (nodes_common.sh),
    # so the interface opened here has every button the launcher's would.
    # The translator goes with it, as in the launcher: without it the
    # interface shows the nodes' English and nothing breaks.
    display_env
    gui_command "$SCRIPT_DIR"
    start_node barc_translator 2 "$LOG_NODES" -- ros2 run barc_translator barc_translator
    start_node barc_gui 3 "$LOG_GUI" -- "${GUI_COMMAND[@]}"
    if is_up barc_gui; then
        echo "interface open on $DISPLAY (log in $LOG_GUI)"
        exit 0
    fi
    echo "the interface did NOT start (see $LOG_GUI)"
    exit 1 ;;

pad)
    [ $# -eq 2 ] || { usage; exit 2; }
    case "$2" in
        on)     exec "$SCRIPT_DIR/gamepad.sh" start ;;
        off)    exec "$SCRIPT_DIR/gamepad.sh" stop ;;
        status) exec "$SCRIPT_DIR/gamepad.sh" status ;;
        *)      usage; exit 2 ;;
    esac ;;
esac

# ----------------------------------------------------------------------
# One of input_router's actions
# ----------------------------------------------------------------------
# Everything after the action is its argument, joined by spaces, so
# `connect sim cube_stacking.sdf` reaches the door as the interface sends it.
action=$1
shift
ros_helper call "$action" "$*"
