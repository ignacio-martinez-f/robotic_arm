#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# launch_barc.sh -- Brings up the arm's application layer and the peripherals
# asked for. With --port, it also asks link_manager to open that port.
#
# IT CONNECTS TO NOTHING ON ITS OWN
# The whole layer comes up on the wall clock with NO PORT, and connecting is
# always a later act -- the interface's port selector, `connect` through the
# door, or --port here, which is a shortcut for that same act right after
# start-up. One way to connect, not two: link_manager opens and closes the
# port, with sim_stack.sh, and this script only tells it which one through
# initial_port. Without --port, nothing: neither Gazebo nor the agent.
#
# That is why motion_controller and tool_manager start without use_sim_time:
# with nobody publishing /clock the simulated clock stays at zero, their
# timers never fire and they are born mute. They are born on the wall clock,
# and link_manager restarts them on the port's clock when it opens it
# (restart_clock_nodes.sh).
#
# The peripherals ARE optional: the whole system works with none of them.
# Choosing them follows from input_router being a door -- an installation with
# no screen that takes orders over HTTP, or a remote machine over ssh, wants
# neither GUI nor pad.
#
# WITH NO PERIPHERAL OPTION, THE INTERFACE ALONE, WITHOUT ASKING
# That is what a double click on the desktop icon wants, and a question on a
# terminal is one more step between the click and the arm. The pad is switched
# on later from the interface's Extras menu (gamepad.sh), the day it is
# wanted; with no screen at all, barc_headless.sh starts this with --none.
#
# IT STARTS NOTHING THAT IS ALREADY UP
# A launcher that starts blind leaves two GUIs talking to the same arm, or two
# motion_controller commanding at once, and the second one does not fail: it
# fights the first. Here every node is checked first, and whatever is already
# running is left as it is and named.
#
# So restarting something means bringing it DOWN first. This script kills
# nothing on its own: that is stop.sh, also when the launcher is closed
# (below). There is no way to relaunch on top of something still alive
# without noticing.
#
# CTRL+C CLOSES THE WHOLE PROGRAM
# This terminal is the program's console: Ctrl+C in it, or closing its window,
# brings EVERYTHING down -- nodes, Gazebo, move_group --, during start-up and
# after. Whoever closes a program's console expects the program to close. The
# close is not a SIGINT handed to everyone (the nodes run under setsid, and
# Gazebo and move_group would not fall with it anyway): the launcher TURNS
# INTO stop.sh, which brings each thing down in its order and checks that
# nothing is left (close_all(), right before start-up).
#
# NOR DOES IT CALL UP WHAT IT HAS NOT SEEN UP
# Launching is not starting: whatever fails at start-up dies in the first
# second and the `&` is none the wiser. So every node is also checked AFTER,
# and the closing count names whatever did not make it -- optional ones
# included -- and says which file holds the reason.
#
# Seeing it up ONCE is not enough either. Each node is noted when its own
# margin runs out, two or three seconds, and ahead of it lies the start-up of
# everything after it, time enough to die with nobody watching. So the
# closing count does not only look again at the slow ones: it rebuilds the
# list of started nodes from what is up NOW.
#
# THREE LOGS, ONE PER WRITER (LOG_* in nodes_common.sh)
#   /tmp/arm_launch.log        the nodes: those this script starts and those
#                              the scripts start (Gazebo, move_group, the two
#                              clock nodes)
#   /tmp/arm_link_manager.log  what the scripts link_manager runs say
#                              (sim_stack.sh, restart_clock_nodes.sh), each
#                              under a header with its time
#   /tmp/barc_gui.log          the interface, the only one that writes
#                              hundreds of lines of its toolkit, which would
#                              bury everyone else's
# The three are emptied at start: each holds this launch and nothing else,
# and link_manager's errors name the one that applies. The watchdog writes on
# this terminal.

set -u

# Paths relative to the script itself: the launcher moves with the repo and
# nothing has to be edited to take it to another machine.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
WS="$REPO_ROOT/projects/barc/ros2_ws"

if [ ! -f "$WS/install/setup.bash" ]; then
    echo "No built workspace found in:"
    echo "   $WS/install"
    echo "Build it first:  cd $WS && colcon build --symlink-install"
    exit 1
fi

# What is wanted up. Of these, the pad is on-demand to the watchdog and the
# rest optional. PERIPHERALS_CHOSEN is whether an option said which
# peripherals; without one, the interface alone.
WANT_GUI=""
WANT_PAD=""
WANT_ROUTINES=1
WANT_TOOL=1
STATUS_ONLY=""
PERIPHERALS_CHOSEN=""
# The port link_manager opens right after start-up, and its option (for SIM,
# the world). Empty: none, the layer stays with NO PORT. usb and wifi are
# accepted here without looking any further: if this machine cannot offer
# them, link_manager says so with its reason, the same one it gives when they
# are asked for from the interface.
INITIAL_PORT=""
INITIAL_OPTION=""

usage() {   # usage   -> prints the options
    echo "usage: $(basename "$0") [options]"
    echo ""
    echo "  --gui | --pad | --both | --none      which peripherals to start"
    echo "  --port sim[:world] | usb | wifi      open that port right after start-up"
    echo "                                       (without it, nothing is connected)"
    echo "  --no-routines                          do not start routine_manager"
    echo "  --no-tool                            do not start tool_manager"
    echo "  --status                             only say what is up"
    echo "  --help, -h"
    echo ""
    echo "With no peripheral option, the interface alone. The pad is switched on"
    echo "later from the interface's Extras menu, or with:  $SCRIPT_DIR/barc_cmd.sh pad on"
    echo "Without any screen, from a terminal:  $SCRIPT_DIR/barc_headless.sh sim"
    echo ""
    echo "Without --port the layer comes up on the wall clock with NO PORT:"
    echo "neither Gazebo nor the agent. Connect later from the interface's port"
    echo "selector or through the door:  {action: connect, argument: 'sim'}"
    echo "The world goes after the colon:  --port sim:arm_world_cubo.sdf"
    echo ""
    echo "Gazebo always starts without its window. The window opens later from"
    echo "the interface's Extras menu (gazebo_gui.sh), or with the stack by hand:"
    echo "   $SCRIPT_DIR/sim_stack.sh up --window"
    echo ""
    echo "Whatever is already running is NOT touched or duplicated. To restart"
    echo "something, bring it down first:  $SCRIPT_DIR/stop.sh"
    echo "Ctrl+C in the launcher's terminal, or closing it, brings it all down too."
    echo ""
    echo "BARC_LANG=es|en   language the interface opens in (es by default)"
}

while [ $# -gt 0 ]; do
    case "$1" in
        --gui)       WANT_GUI=1; PERIPHERALS_CHOSEN=1 ;;
        --pad)       WANT_PAD=1; PERIPHERALS_CHOSEN=1 ;;
        --both)      WANT_GUI=1; WANT_PAD=1; PERIPHERALS_CHOSEN=1 ;;
        --none)      PERIPHERALS_CHOSEN=1 ;;
        --port)
            if [ $# -lt 2 ]; then
                echo "--port needs a port: sim[:world], usb or wifi"; exit 1
            fi
            # sim:world is split at the first ':'. Without ':' the option is
            # empty, which link_manager reads as "the default one".
            INITIAL_PORT="${2%%:*}"
            INITIAL_OPTION=""
            case "$2" in *:*) INITIAL_OPTION="${2#*:}" ;; esac
            case "$INITIAL_PORT" in
                sim|usb|wifi) ;;
                *) echo "unknown port: $INITIAL_PORT  (sim, usb or wifi)"; exit 1 ;;
            esac
            shift ;;
        --no-routines) WANT_ROUTINES="" ;;
        --no-tool)   WANT_TOOL="" ;;
        --status)    STATUS_ONLY=1 ;;
        --help|-h)   usage; exit 0 ;;
        *) echo "unknown argument: $1  (try --help)"; exit 1 ;;
    esac
    shift
done

[ -z "$PERIPHERALS_CHOSEN" ] && WANT_GUI=1

# ROS's setup.bash files read unset variables, so `set -u` would kill them on
# their first line. It is loosened for that alone and tightened again.
set +u
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
set -u

source "$SCRIPT_DIR/nodes_common.sh"

# The name, the version and the branch, first thing on screen (not for
# --status, which only reports).
[ -z "$STATUS_ONLY" ] && barc_banner "$REPO_ROOT"

display_env

# ----------------------------------------------------------------------
# Status
# ----------------------------------------------------------------------
# link_manager is core: without it nobody opens a port. The pad is on-demand:
# switched on and off from the interface while the rest runs (gamepad.sh).
APP_NODES='mode_manager link_manager motion_controller input_router'
OPTIONAL_NODES="routine_manager tool_manager barc_gui barc_translator"
ON_DEMAND_NODES="gamepad_driver"

status() {   # status   -> prints what is up, one line per node, and the link
    local n count
    echo ""
    echo "Up right now:"
    if is_sim_up; then
        echo "   [yes] simulator (Gazebo + MoveIt2)"
    else
        echo "   [no] simulator (Gazebo + MoveIt2)"
    fi
    for n in $APP_NODES $OPTIONAL_NODES $ON_DEMAND_NODES system_watchdog; do
        count=$(count_up "$n")
        if [ "$count" -eq 0 ]; then
            echo "   [no] $n"
        elif [ "$count" -eq 1 ]; then
            echo "   [yes] $n"
        else
            echo "   [!!] $n  -- $count instances, there should be one"
        fi
    done
    # The link in one line: port, phase and detail, as link_manager publishes
    # them (read_link, nodes_common.sh). Without link_manager nobody is asked:
    # there would be no one to answer.
    if ! is_up link_manager; then
        echo "   link: no link_manager, nobody publishes /link_state"
    elif read_link; then
        echo "   link: ${LINK_PORT:-no port}, phase $LINK_PHASE${LINK_DETAIL:+, \"$LINK_DETAIL\"}"
    else
        echo "   link: /link_state does not answer"
    fi
    echo ""
}


warn_duplicates() {   # warn_duplicates   -> names every node with more than one instance
    # One node per kind, or none. Two motion_controller do not fail: they
    # fight, and the symptom looks nothing like the cause. This does not fix
    # it -- it kills nothing, ever -- but it says so before anyone spends an
    # afternoon looking for it.
    local n count found=""
    for n in $APP_NODES $OPTIONAL_NODES $ON_DEMAND_NODES system_watchdog; do
        count=$(count_up "$n")
        [ "$count" -gt 1 ] && found="$found $n($count)"
    done
    [ -z "$found" ] && return 0
    echo ""
    echo "   WARNING: more than one instance of:$found"
    echo "   There should be one of each. Bring it all down and launch again:"
    echo "      $SCRIPT_DIR/stop.sh"
    echo ""
}

if [ -n "$STATUS_ONLY" ]; then
    status
    warn_duplicates
    echo "To bring it all down:  $SCRIPT_DIR/stop.sh"
    exit 0
fi

# ----------------------------------------------------------------------
# Start-up
# ----------------------------------------------------------------------
SKIPPED=""
STARTED=""
# What was launched and was still not visible when its margin ran out; what
# never showed up; what was up at the start and is gone; and what was seen up
# and fell afterwards. The closing count reports the four apart, because
# each has its own cure.
PENDING=""
FAILED=""
LOST=""
DIED=""

start_and_count() {   # start_and_count <package> <text> <seconds> [log] -- <command...>
    # start_node() (nodes_common.sh) plus this launcher's bookkeeping: what
    # was already up, what came up, what is still missing. Without [log], to
    # LOG_NODES.
    local package=$1 text=$2 margin=$3 log="$LOG_NODES"
    shift 3
    if [ "$1" != "--" ]; then
        log=$1
        shift
    fi
    shift                         # the --
    if is_up "$package"; then
        echo "   already up, left alone: $text"
        SKIPPED="$SKIPPED $package"
        return 0
    fi
    echo "== $text"
    start_node "$package" "$margin" "$log" -- "$@"
    # A launched node is NOT a node that is up. Whatever fails at start-up --
    # a missing dependency, a mistyped parameter, a display that does not
    # exist -- dies in the first second, and the `&` learns nothing. Noting
    # the package here without looking would announce "Started: ...
    # barc_gui" for an interface that died a second earlier.
    #
    # The margin is not a diagnosis deadline: it was chosen for what the NEXT
    # node needs this one to have been running. What is not visible yet is not
    # declared dead here; it is noted and looked at again at the end, once the
    # margins of everything launched after it have gone by too.
    if is_up "$package"; then
        STARTED="$STARTED $package"
    else
        PENDING="$PENDING $package"
    fi
}

# ----------------------------------------------------------------------
# Closing
# ----------------------------------------------------------------------
# Ctrl+C (INT), closing the window (HUP) or a TERM close the whole program
# (see the header). The trap is armed here, before the first node and not at
# the end: a Ctrl+C half-way through start-up must leave everything down too,
# and without a trap the launcher would die leaving up whatever it had
# started, and link_manager raising the stack. Before this point there is
# nothing to bring down, and Ctrl+C just ends the launcher.
#
# With exec and not by calling stop.sh: if the launcher stayed alive waiting
# for it, stop.sh would catch it as "a launcher half-way" (PATTERN_LAUNCHERS)
# and the close would kill whoever asked for it, leaving stop.sh orphaned on a
# terminal that has stopped waiting for it. After exec there is no launcher: the
# process is "bash .../stop.sh", which the launcher pattern does not match.
# And the terminal sees the close's output and exit code, as if stop.sh had
# been run by hand. If the launcher came from the icon, the wrapper's
# `read -p 'Press Enter to close...'` waits afterwards (it does not die with
# the Ctrl+C: bash only follows a child that died of the SIGINT, and stop.sh
# ends on its own).
#
# INT and HUP are ignored in stop.sh (what is ignored survives exec): a
# second, impatient Ctrl+C, or the HUP that follows when the icon's wrapper
# dies, would cut it half-way, which is exactly leaving things up. Not TERM,
# so there is still a way to stop it.
#
# If a stop.sh is already running, the TERM is its own: stop.sh takes the
# launchers down first, whether it was run by hand, from the interface's
# close dialog or from the icon's Stop BARC action. Then the launcher just exits;
# another stop.sh on top would make two closes at once. PATTERN_STOP matches
# the process of that script, not this launcher.
close_all() {   # close_all   -> never returns: exits, or becomes stop.sh
    if pgrep -f -- "$PATTERN_STOP" >/dev/null 2>&1; then
        exit 0
    fi
    trap '' INT HUP
    echo ""
    echo "== closing the whole program (stop.sh)"
    exec "$SCRIPT_DIR/stop.sh"
}
trap close_all INT TERM HUP

: > "$LOG_NODES"
: > "$LOG_LINK"
[ -f "$LOG_GUI" ] && : > "$LOG_GUI"
warn_duplicates
echo ""

# A system that was not up is a new session: whatever the pad of an earlier
# one left -- a session that died without stop.sh -- is not this one's
# (PAD_STATE, nodes_common.sh). With mode_manager already up the session is
# the one running, and its file is left alone.
is_up mode_manager || rm -f "$PAD_STATE"

# Order: whoever publishes the state first, whoever reads it after.
start_and_count mode_manager "mode_manager" 2 -- ros2 run barc_mode_manager mode_manager

# ----------------------------------------------------------------------
# Watchdog
# ----------------------------------------------------------------------
# The watchdog goes SECOND: after mode_manager and before link_manager. It is
# the only publisher of /link_ok and the one that answers expect_restart, and
# with --port link_manager does not move on to the clock restart without
# /link_ok. Started last, behind about 21 s of fixed margins, it kept a ready
# stack with /joint_states flowing waiting 9-15 s on every start from the icon
# (measured: 9.2 and 15.2 s).
#
# Not judging a half-started system is the watchdog's own job: during its
# start-up grace (startup_grace, 20 s) it publishes /link_ok and judges
# nobody, and the core nodes after it -- link_manager, input_router,
# motion_controller -- are launched within the next 12 s and beat before it
# ends.
#
# Its list of optional nodes cannot come from LOOKING at what is up, because
# nothing is up yet: it comes from what was asked for, plus whatever was
# already running. And an optional node that was asked for and does not start
# raises no alarm: the watchdog only misses a CORE node that never beat, and
# of an optional one it speaks only if it beat and went quiet (nodes_alarm in
# the watchdog's alarm_rules.py). The closing count still names what did not start.
#
# The pad is not in that list whether it was asked for or not: it is
# ON-DEMAND, switched on and off while the rest runs (gamepad.sh), so the
# watchdog is always told so. Switching it off announces the stop first and
# raises nothing; a pad that dies on its own is a NOTICE.
#
# It runs in the background, with its output on this terminal, and the
# launcher waits on it at the end. It is the ONLY node that stays in the
# terminal's process group (the others go with setsid, start_node()), so the
# SIGINT of Ctrl+C reaches it as well as the launcher; that does not get in
# the way of the close, which starts with it anyway (stop.sh takes it down
# first of the nodes).
requested() {   # requested <package>   -> 0 if this launch starts it
    case "$1" in
        routine_manager)            [ -n "$WANT_ROUTINES" ] ;;
        tool_manager)             [ -n "$WANT_TOOL" ] ;;
        barc_gui|barc_translator) [ -n "$WANT_GUI" ] ;;
        *)                        return 1 ;;
    esac
}
WATCHDOG_OPTIONAL=""
for n in $OPTIONAL_NODES; do
    if requested "$n" || is_up "$n"; then
        if [ -z "$WATCHDOG_OPTIONAL" ]; then WATCHDOG_OPTIONAL="$n"; else WATCHDOG_OPTIONAL="$WATCHDOG_OPTIONAL,$n"; fi
    fi
done
# The core and on-demand nodes come from the same lists as --status,
# comma-separated.
CORE=$(echo $APP_NODES | tr ' ' ',')
ON_DEMAND=$(echo $ON_DEMAND_NODES | tr ' ' ',')

WATCHDOG_PID=""
if is_up system_watchdog; then
    echo "   already up, left alone: watchdog"
    SKIPPED="$SKIPPED system_watchdog"
else
    echo "== watchdog"
    ros2 run barc_system_watchdog system_watchdog --ros-args -p core_nodes:="[$CORE]" -p optional_nodes:="[$WATCHDOG_OPTIONAL]" -p on_demand_nodes:="[$ON_DEMAND]" &
    WATCHDOG_PID=$!
    # One second: link_manager does not need it until its stack is ready,
    # more than ten seconds from here. It is checked like the rest.
    sleep 1
    if is_up system_watchdog; then
        STARTED="$STARTED system_watchdog"
    else
        PENDING="$PENDING system_watchdog"
    fi
fi

# link_manager right after the watchdog: with --port it opens the stack as
# soon as it is born, and Gazebo, which takes what it takes, loads in parallel
# with the rest of the layer. The clock restart waits by itself for the two
# nodes it restarts to exist, and by then the watchdog has been up for more
# than ten seconds. The parameters are only passed with --port: an empty
# `-p initial_port:=` is not an empty string to ROS, it is a null value.
LINK_ARGS=()
if [ -n "$INITIAL_PORT" ]; then
    LINK_ARGS=(--ros-args -p "initial_port:=$INITIAL_PORT")
    [ -n "$INITIAL_OPTION" ] && LINK_ARGS+=(-p "initial_option:=$INITIAL_OPTION")
fi
start_and_count link_manager "link_manager${INITIAL_PORT:+ (opens $INITIAL_PORT)}" 2 -- ros2 run barc_link_manager link_manager "${LINK_ARGS[@]}"

# tool_manager and motion_controller are born on the wall clock: with no port
# there is no /clock, and with use_sim_time and no /clock they would be born
# mute. link_manager moves them onto the port's clock when it opens it.
if [ -n "$WANT_TOOL" ]; then
    # The tool on the arm is the one tool_manager wrote down last time
    # (fitted_tool.yaml, barc_utils/fitted.py): it is still bolted on. Only a
    # machine that never ran BARC starts with the gripper.
    FITTED_FILE="${BARC_DATA_DIR:-${XDG_DATA_HOME:-$HOME/.local/share}/barc}/fitted_tool.yaml"
    TOOL_ARGS=()
    [ -e "$FITTED_FILE" ] || TOOL_ARGS=(fitted_tool:=ar4_gripper)
    start_and_count tool_manager "tool_manager" 3 -- ros2 launch barc_tool_manager tool_manager.launch.py "${TOOL_ARGS[@]}"
fi

if [ -n "$WANT_ROUTINES" ]; then
    start_and_count routine_manager "routine_manager" 3 -- ros2 launch barc_routine_manager routine_manager.launch.py
fi

start_and_count input_router "input_router" 3 -- ros2 run barc_input_router input_router
start_and_count motion_controller "motion_controller" 3 -- ros2 run barc_motion_controller motion_controller

if [ -n "$WANT_PAD" ]; then
    start_and_count gamepad_driver "pad" 3 -- "${PAD_COMMAND[@]}"
fi

if [ -n "$WANT_GUI" ]; then
    # It goes with the interface because it belongs to the interface: it
    # translates what the other nodes say for whoever shows it. Without it the
    # GUI shows the original text and nothing breaks, so it is launched first
    # and not waited for.
    start_and_count barc_translator "translator" 2 -- ros2 run barc_translator barc_translator

    # The interface's buttons run the scripts of this folder, handed over as
    # parameters; the language comes from BARC_LANG (gui_command,
    # nodes_common.sh). To its own log: sharing the nodes' log, its lines
    # would bury everyone else's.
    gui_command "$SCRIPT_DIR"
    start_and_count barc_gui "interface" 3 "$LOG_GUI" -- "${GUI_COMMAND[@]}"
fi

# ----------------------------------------------------------------------
# Roll call
# ----------------------------------------------------------------------
# A second look at EVERYTHING that was launched, not only at what was not
# visible when its margin ran out. By now everything launched after it has gone
# by, so a slow node has had its chance and whatever is still missing is not
# there.
if [ -n "$PENDING" ]; then
    # The last one launched has had nobody's margin run after it. These two
    # seconds are its own and do not delay the chain: they hang off the end,
    # and are only paid when something is missing. On a clean start the list
    # is empty and nothing is waited for here. restart_app.sh closes the same
    # way, with its own margin before the roll call.
    sleep 2
fi
# The nodes already noted as started were noted when THEIR margin ran out,
# and would stay noted for good. mode_manager is the first, with a margin of
# 2: on a full start it has the twenty seconds of everybody else's margins to
# die in with nobody looking again, and the screen would announce "Started:
# mode_manager ..." and close with "All up" with it dead. So the list is
# emptied and rebuilt from whoever is up now. It costs no time -- these are
# process checks, not waits.
SEEN="$STARTED"
STARTED=""
for n in $SEEN; do
    if is_up "$n"; then
        STARTED="$STARTED $n"
    else
        DIED="$DIED $n"
    fi
done
for n in $PENDING; do
    if is_up "$n"; then
        STARTED="$STARTED $n"
    else
        FAILED="$FAILED $n"
    fi
done
# What was already up is not taken for granted either. If something fell while
# the rest was coming up, whoever reads "Already up" will believe it.
for n in $SKIPPED; do
    is_up "$n" || LOST="$LOST $n"
done

summary() {   # summary   -> prints the closing count
    # Both ways out -- with a watchdog to wait on and without -- print it, so
    # it is written once: duplicated, one of the two ends up not saying what
    # was missing.
    echo "Started: ${STARTED:-nothing}"
    echo "Already up:${SKIPPED:- nothing}"
    # Which nodes the watchdog was told to watch, and how, as a note of its
    # own: on the line that starts it, among the nodes coming up, it made the
    # start-up hard to read. Only when this launch started it: one that was
    # already up keeps the lists it started with, and the NOTE below says so.
    if [ -n "$WATCHDOG_PID" ]; then
        echo ""
        echo "The watchdog watches:"
        echo "   core       ${CORE//,/, }"
        echo "   optional   ${WATCHDOG_OPTIONAL//,/, }"
        echo "   on demand  ${ON_DEMAND//,/, }"
    fi
    if [ -n "$FAILED" ]; then
        echo ""
        echo "   DID NOT START:$FAILED"
        echo "   They were launched and never showed up, not even with everyone"
        echo "   else's margins ahead of them. The reason is in this launch's log:"
        echo "      $LOG_NODES   (the interface: $LOG_GUI)"
    fi
    if [ -n "$DIED" ]; then
        echo ""
        echo "   STARTED AND DIED:$DIED"
        echo "   They were seen up when their margin ran out and are gone: they"
        echo "   died while the rest was coming up. This launch started them, so"
        echo "   what they said when they died IS in the log:"
        echo "      $LOG_NODES   (the interface: $LOG_GUI)"
    fi
    if [ -n "$LOST" ]; then
        echo ""
        echo "   FELL ON THE WAY:$LOST"
        echo "   They were up when this launch began, so this launcher neither"
        echo "   touched nor restarted them. Their trace is not in $LOG_NODES or"
        echo "   $LOG_GUI, which only hold this launch: whoever started them wrote it."
        echo "   To have them back, bring it all down and launch again:"
        echo "      $SCRIPT_DIR/stop.sh"
    fi
    if [ -n "$NOT_OPENED" ]; then
        echo ""
        echo "   link_manager did NOT open $INITIAL_PORT: still no port. The reason"
        echo "   is in $LOG_NODES and on /ui/event_log."
    fi
    return 0
}


where_logs() {   # where_logs   -> prints where each log is (see the header)
    echo "Logs:  nodes $LOG_NODES"
    echo "       link_manager's scripts (sim_stack.sh, clock) $LOG_LINK"
    [ -n "$WANT_GUI" ] && echo "       interface $LOG_GUI"
    return 0
}

# What --port came to, told from what link_manager publishes and not from
# what was asked: a port this machine cannot offer is refused with its reason
# and the layer stays with no port, and a port that is already up is connected,
# not connecting.
PORT_STATE="no port"
NOT_OPENED=""
if [ -n "$INITIAL_PORT" ]; then
    if read_link && [ "$LINK_PHASE" = "NO_PORT" ]; then
        NOT_OPENED=1
    elif [ "$LINK_PHASE" = "CONNECTED" ]; then
        PORT_STATE="connected via $INITIAL_PORT"
    else
        PORT_STATE="connecting via $INITIAL_PORT"
    fi
fi

# ----------------------------------------------------------------------
# End
# ----------------------------------------------------------------------
echo ""

if [ -z "$WATCHDOG_PID" ]; then
    # This launch did not start it: it was already up, and there is nobody to
    # wait on.
    echo "   NOTE: the watchdog was already up and keeps the list of optional"
    echo "   nodes it started with, which may not be the current one"
    echo "   ($WATCHDOG_OPTIONAL). If you changed the selection, bring it all down"
    echo "   and launch again:  $SCRIPT_DIR/stop.sh"
    echo ""
    summary
    echo ""
    where_logs
    exit 0
fi

summary
echo ""
# "All up" only when it is: said with something down, it hides the warning a
# few lines above, which is the only thing that needs reading.
if [ -n "$FAILED$LOST$DIED" ]; then
    echo "Up is what the count says, NOT everything; $PORT_STATE."
else
    echo "All up; $PORT_STATE."
fi
echo "Ctrl+C closes the whole program (stop.sh)."
echo "To stop everything:  $SCRIPT_DIR/stop.sh"
where_logs
echo ""

anything_up() {   # anything_up   -> 0 if a program node, Gazebo or move_group is still up
    local n
    pgrep -f -- "$PATTERN_GZ_SERVER" >/dev/null 2>&1 && return 0
    pgrep -f -- "$PATTERN_MOVEIT" >/dev/null 2>&1 && return 0
    for n in $APP_NODES $OPTIONAL_NODES $ON_DEMAND_NODES system_watchdog; do
        is_up "$n" && return 0
    done
    return 1
}

# The launcher waits on the watchdog, so this terminal stays the program's
# console. Ctrl+C, or closing the window, interrupts the wait and close_all()
# turns the launcher into stop.sh; a stop.sh from elsewhere makes it just leave
# (see close_all()).
#
# The wait can also return with the trap never run: a launcher that inherited
# SIGINT as ignored (started from a script with `&`) cannot trap it, and the
# Ctrl+C then kills only the watchdog, whose rclpy sets its own handler. Or the
# watchdog just dies. Either way, whatever is left up is a program with no
# console and nobody watching it, so it is closed exactly as Ctrl+C closes it.
wait "$WATCHDOG_PID"
if anything_up; then
    close_all
fi
exit 0
