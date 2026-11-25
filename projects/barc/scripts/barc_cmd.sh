#!/bin/bash
# barc_cmd.sh -- Orders to a running BARC from a terminal.
#
#   barc_cmd.sh <action> [argument...]   one of input_router's actions
#   barc_cmd.sh status                   mode, port and phase, routine in progress
#   barc_cmd.sh gui [on|off]             open the interface on the running system,
#                                        or close it and leave the system up
#   barc_cmd.sh pad on|off|status        switch the pad (gamepad.sh)
#   barc_cmd.sh help                     all of it, with input_router's vocabulary
#
# THROUGH THE SAME DOOR AS THE INTERFACE
# An action goes to /input_router/ui_action, exactly what a button of the
# interface or of the pad sends: a terminal is one more peripheral, with no
# privilege they lack, and whatever input_router refuses to them it refuses
# here, saying why. So the vocabulary is input_router's, not this script's:
# `help` reads it from input_router's code (its _act_* methods), and an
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
# The whole guide, with an example of every order: TERMINAL.md.
#
# EXIT CODES
#   0  accepted, or done
#   1  refused (the reason is printed), or it did not start
#   2  bad arguments
#   3  input_router is not answering: BARC is not up

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
WS="$REPO_ROOT/projects/barc/ros2_ws"

# Where the vocabulary is read from. With --symlink-install the source is
# what runs, so this is the vocabulary of the node that is up.
ROUTER_SOURCE="$WS/src/barc_input_router/barc_input_router/input_router_node.py"

# How an action is written and what it does, for `help`. The list of names
# comes from ROUTER_SOURCE; this only describes them, and a name missing here
# is still listed, pointing at the code.
describe() {   # describe <action>   -> prints "<usage>|<what it does>", split at the LAST '|'
    case "$1" in
        estop)          echo "estop|latch the emergency stop; with it latched, rearm (refused while the physical button is pressed)" ;;
        estop_button)   echo "estop_button [on|off]|press or release the simulated physical button, SIM or no port only; no argument toggles it" ;;
        clear_alarm)    echo "clear_alarm|clear the alarm; if its cause is still there it is raised again" ;;
        set_zero)       echo "set_zero [x|y|z|xy...][;rot][;space:N] | at:x,y,z[;rpy:r,p,y][;space:N]|mark a work zero where the TCP is (axes given, all three with none; rot: with the TCP's orientation), or from BPos numbers in mm and degrees" ;;
        set_work_space) echo "set_work_space tcp|1|2|3|mpos|bpos|choose the space coordinates are read and written in: the TCP origin, WPos1..3, MPos (goals place the flange) or BPos" ;;
        clear_zero)     echo "clear_zero|forget the zero of the active work space" ;;
        frame_next)     echo "frame_next|switch the reference frame between base_link and tcp" ;;
        set_frame)      echo "set_frame <frame>|choose the reference frame by name" ;;
        teach_start)    echo "teach_start [routine or file.yaml]|open a teaching session: a new routine, or a copy of a routine of the library or of a file; what is taught goes into a draft" ;;
        teach_resume)   echo "teach_resume|go on with the teaching session: after a stop, or over a draft left on disk" ;;
        teach_finish)   echo "teach_finish name[|folder[|overwrite[|description]]]|close the session and keep the draft as routine <name>, in the library unless a folder is given" ;;
        teach_discard)  echo "teach_discard|close the teaching session and throw the draft away" ;;
        teach_save)     echo "teach_save [name]|save where the arm is as a new point, after the cursor" ;;
        teach_reteach)  echo "teach_reteach|put where the arm is into the point under the cursor" ;;
        teach_tool)     echo "teach_tool [action[:value]]|work the tool and write the step after the cursor, with the value it ran with; no action: the tool's own" ;;
        teach_delete)   echo "teach_delete|delete the step under the cursor" ;;
        teach_move)     echo "teach_move up|down|move the step under the cursor one place" ;;
        teach_cursor)   echo "teach_cursor <n>|put the cursor on step n, counted from 1" ;;
        teach_cursor_next) echo "teach_cursor_next|move the cursor to the next step" ;;
        teach_cursor_prev) echo "teach_cursor_prev|move the cursor to the previous step" ;;
        teach_goto)     echo "teach_goto|send the arm to the point under the cursor" ;;
        teach_update)   echo "teach_update motion=PTP|LIN;speed=0..1;dwell=s;blend=mm;name=x;desc=text|set what the point under the cursor is; every part is optional" ;;
        teach_blend)    echo "teach_blend first:last:percent|join the points from step first to step last into one movement: the two ends are reached exactly, the corners in between rounded with a radius of that percentage of the way to the nearer point (45 at most); 0 splits them" ;;
        teach_step_next) echo "teach_step_next|rehearse: move the cursor on and do that step (go to the point, or work the tool)" ;;
        teach_step_prev) echo "teach_step_prev|rehearse backwards: move the cursor back and go to that point" ;;
        work_space_next) echo "work_space_next|switch to the next work space: absolute, 1, 2, 3 and round" ;;
        work_space_prev) echo "work_space_prev|switch to the previous work space" ;;
        teach_toggle)   echo "teach_toggle [routine]|the old way: enter TEACH writing straight into <routine>, or leave it. Prefer teach_start" ;;
        save_point)     echo "save_point [routine[:point]]|the old way: in TEACH, save into the routine itself. Prefer teach_save" ;;
        run_routine)      echo "run_routine routine[:loop[:from[:speed[:accel]]]]|run a stored routine; loop is loop or once, from the step index (0 first), speed and accel 0..1 (0: the routine's own)" ;;
        routine_edit)     echo "routine_edit op:routine[:point[:extra]]|edit a stored routine; op is delete, move, rename, clear, delete_routine or rename_routine" ;;
        set_library)    echo "set_library <folder>|point routine_manager at another routine library (created if missing)" ;;
        play)           echo "play|resume the routine or goal that is paused" ;;
        pause)          echo "pause|pause the routine or goal in progress" ;;
        stop)           echo "stop|stop the routine or goal in progress (not BARC: that is stop.sh)" ;;
        joint)          echo "joint jN:<degrees>|take one joint to an angle, checked against its limits" ;;
        jog)            echo "jog <+|-><axis>[:<amount>]|one increment: x y z in mm, rx ry rz or j1..j6 in degrees; +x+y for two axes" ;;
        set_jog_step)   echo "set_jog_step <mm>|deg:<degrees>|what one jog is worth when no amount is given" ;;
        home)           echo "home|go to the rest pose, or to the zero of the active work space" ;;
        goto)           echo "goto routine/point|go to a taught point" ;;
        move)           echo "move cart:x,y,z[;rpy:r,p,y][;lin|ptp]|go to a point written in mm (and degrees), in the active frame and work space" ;;
        tool)           echo "tool [action[:value]]|work the fitted tool by hand, e.g. open, or close_to:22 for an action that takes a value (its unit; none: its default); no action: the tool's own, chosen by tool_manager" ;;
        reset_world)    echo "reset_world|simulator: put the world's loose objects (the cubes) back where its file has them" ;;
        set_tool)       echo "set_tool [name]|fit a tool from the library; no name removes the fitted one" ;;
        tool_set)       echo "tool_set channel=value|one channel of the fitted tool by hand, in its unit: an output (true/false for a digital one), or, simulated, an input forced" ;;
        tool_save)      echo "tool_save name[|previous]<newline>yaml|save a sheet of the tool library (what the Tool tab editor sends)" ;;
        tool_delete)    echo "tool_delete name|delete a sheet of the tool library; not the fitted one" ;;
        tool_save_action) echo "tool_save_action name|add an action to the fitted tool: its outputs as they are now" ;;
        connect)        echo "connect sim|usb|wifi [option]|open a port; the option is a world, a serial device or the arm's network" ;;
        disconnect)     echo "disconnect|close the port that is open" ;;
        rescan)         echo "rescan [sim|usb|wifi]|look again at what a port offers (sim by default)" ;;
        *)              echo "$1|see _act_$1 in $ROUTER_SOURCE" ;;
    esac
}

vocabulary() {   # vocabulary   -> prints input_router's action names, in the order of its code
    sed -n 's/^ *def _act_\([a-z_0-9]*\)(.*/\1/p' "$ROUTER_SOURCE" 2>/dev/null
}

usage() {   # usage   -> prints every command this script takes
    local name line
    echo "usage: $(basename "$0") <command> [argument...]"
    echo ""
    echo "This script's own commands:"
    echo "  status               mode, port and phase, the routine in progress, the peripherals"
    echo "  gui [on|off]         open the interface on the system that is running, or"
    echo "                       close it (off) and leave the rest of the system up"
    echo "  pad on|off|status    switch the pad on or off, or say whether it is on"
    echo "  help                 this list"
    echo ""
    echo "input_router's actions, read from $ROUTER_SOURCE:"
    if [ -z "$(vocabulary)" ]; then
        echo "  (could not be read: is the source tree there?)"
    fi
    for name in $(vocabulary); do
        line=$(describe "$name")
        printf '  %s\n      %s\n' "${line%|*}" "${line##*|}"
    done
    echo ""
    echo "Examples:"
    echo "  $(basename "$0") run_routine demo:once:0:0.5"
    echo "  $(basename "$0") jog +z:5"
    echo "  $(basename "$0") connect sim arm_world_cubo.sdf"
    echo ""
    echo "Start without a screen: $SCRIPT_DIR/barc_headless.sh sim"
    echo "Bring BARC down:        $SCRIPT_DIR/stop.sh"
    echo "The whole guide:        $SCRIPT_DIR/TERMINAL.md"
}

case "${1:-help}" in
    help|-h|--help) usage; exit 0 ;;
esac

# ROS's setup.bash files read unset variables, so `set -u` would kill them on
# their first line. It is loosened for that alone and tightened again.
set +u
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
set -u

source "$SCRIPT_DIR/nodes_common.sh"

# ----------------------------------------------------------------------
# Talking to the system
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
                        ("/playback_state", PlaybackState)):
        node.create_subscription(kind, topic,
                                 lambda m, t=topic: got.__setitem__(t, m),
                                 LATCHED)
    end = time.monotonic() + 4.0
    while len(got) < 3 and time.monotonic() < end:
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
# This script's own commands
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
# `connect sim arm_world_cubo.sdf` reaches the door as the interface sends it.
action=$1
shift
ros_helper call "$action" "$*"
