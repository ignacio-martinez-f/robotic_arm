#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# restart_clock_nodes.sh -- Relaunches the two clock nodes on the clock asked for.
#
#   restart_clock_nodes.sh sim     use_sim_time:=true, Gazebo's clock
#   restart_clock_nodes.sh real    use_sim_time:=false, the wall clock
#
#   and after it, optional, what the caller already knows (link_manager
#   passes them):
#     --warned         the watchdog already has its expect_restart
#     --clock-heard    a /clock message was already heard (only with `sim`)
#     --tool=NAME      the tool tool_manager has on; empty, none
#
# It takes motion_controller and tool_manager down and up, and NOTHING ELSE.
#
# WHY IT IS NEEDED
# Those two nodes live on the executor's clock: with the simulator, on the
# simulated time Gazebo publishes on /clock; with no port or with the real
# arm, on the wall clock. With use_sim_time and nobody publishing /clock the
# ROS clock stays at zero and their timers never fire: the node is alive and
# does nothing (measured). And switching use_sim_time live leaves TF buffers
# with stamps from two clocks. So the clock is not changed: the node is
# restarted with the new one. Every time a /clock is born or dies -- opening
# the SIM port, closing it, relaunching Gazebo -- someone calls this with the
# right clock. Relaunching move_group or the agent does not touch the clock
# and does not come through here.
#
# WHY IT IS NOT A FLAG OF restart_app.sh
# restart_app.sh's contract is "the five of the layer", and this is the
# opposite: only the two of the clock. mode_manager is never touched by a
# connection -- the virtual e-stop and the base mode live in its memory, and an
# e-stop pressed with no port has to stay latched after connecting --, and
# input_router and routine_manager run on the wall clock and keep state (the
# peripheral holding the arm, the routine library) there is no reason to lose.
#
# WHAT IT PROMISES
# - With `sim`, before touching anything, it demands to hear /clock: it waits
#   for a message, with a deadline (CLOCK_TRIES x CLOCK_TIMEOUT s, 30 s at
#   most). If none arrives it exits 3 without having taken anybody down:
#   starting on simulated time with no clock is starting mute, and the
#   watchdog would end up raising a STOP for a healthy node. The 3 can be
#   retried: the caller may ask again (link_manager does, see its README).
# - It warns the watchdog (expect_restart) before killing, like
#   restart_app.sh, unless the caller already did (--warned): one warning per
#   restart.
# - It brings back what was there: tool_manager only if it was up, and with
#   the tool it had on (the one in --tool=, or read from /tool_state before
#   killing; if it cannot be read, ar4_gripper, the one the launcher fits).
#   motion_controller always: it is a node of the base layer and nothing moves
#   without it.
# - If something survives TERM and KILL it does not start another on top: two
#   motion_controller do not fail, they fight.
#
# WHAT IT DOES NOT REPEAT IF THE CALLER ALREADY KNOWS
# This step is on the path of every connection -- the start from the icon goes
# through it exactly like Open in the selector -- and alone it costs about
# 20 s, almost all of it waiting:
#   - checking /clock through the CLI, cold: about 6 s. sim_stack.sh stops the
#     ros2 daemon, so every `ros2 ...` here discovers the graph from scratch;
#   - expect_restart through the CLI, and reading /tool_state with
#     `echo --once`: about 7.6 s between the two;
#   - the wait for both nodes to go after the TERM.
# link_manager has had a participant alive since start-up, with the graph
# already discovered: it hears /clock and /tool_state at once and has already
# warned the watchdog. So it says so with the flags above and this script
# skips its own part. Without flags -- by hand, or if link_manager did not
# manage to hear something -- it does all of it, CLI included: the flags save
# time, they do not change the outcome. And the close does not sleep blind: it
# looks every 0.2 s for anyone left, with 3 s and 2 s as the upper bounds.
#
# EXIT CODES, for a caller that is a program (link_manager)
#   0  both (or motion_controller, if there was no tool_manager) up
#   1  one did not start; the log is /tmp/arm_launch.log
#   2  unknown argument
#   3  `sim` and no /clock message within the deadline; nothing touched
#
# THE ARM DOES NOT MOVE BECAUSE OF THIS, for the same reason as in
# restart_app.sh: neither of the two commands the hardware on its own.

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
WS="$REPO_ROOT/projects/barc/ros2_ws"
# How long each node gets to show in `ps` after being launched.
START_MAX=20
# The fallback when /tool_state cannot be read: none named, so tool_manager
# takes the one it wrote down last (fitted_tool.yaml, barc_utils/fitted.py).
FALLBACK_TOOL=""

usage() {   # usage   -> prints the arguments
    echo "usage: $(basename "$0") sim | real  [--warned] [--clock-heard] [--tool=NAME]"
    echo ""
    echo "  sim   relaunches motion_controller and tool_manager with use_sim_time:=true"
    echo "        (waits to hear /clock, up to 30 s; otherwise exits 3 touching nothing)"
    echo "  real  relaunches them with use_sim_time:=false, on the wall clock"
    echo ""
    echo "  --warned       does not call expect_restart: the caller already did"
    echo "  --clock-heard  does not wait for /clock: the caller already heard a message"
    echo "  --tool=NAME    does not read /tool_state: puts this one back (empty, none)"
    echo ""
    echo "Exit: 0 up, 1 one did not start, 2 bad argument, 3 sim with no /clock."
}

case "${1:-}" in
    sim)        SIM_CLOCK=true ;;
    real)       SIM_CLOCK=false ;;
    --help|-h)  usage; exit 0 ;;
    *)          usage; exit 2 ;;
esac
shift

# What the caller already knows. Empty: found out here.
WARNED=""
CLOCK_HEARD=""
TOOL_GIVEN=""
TOOL_PASSED=""
while [ $# -gt 0 ]; do
    case "$1" in
        --warned)       WARNED=1 ;;
        --clock-heard)  CLOCK_HEARD=1 ;;
        # With '=' and not as a separate argument: "no tool" is an empty
        # name, and an empty argument after --tool cannot be told from having
        # forgotten it.
        --tool=*)       TOOL_GIVEN=1; TOOL_PASSED="${1#*=}" ;;
        *)              usage; exit 2 ;;
    esac
    shift
done

# ROS's setup.bash files read unset variables, so `set -u` would kill them on
# their first line. It is loosened for that alone and tightened again.
set +u
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
set -u

source "$SCRIPT_DIR/nodes_common.sh"

# ----------------------------------------------------------------------
# /clock
# ----------------------------------------------------------------------
# A /clock MESSAGE is waited for, with a deadline, and publishers are not
# counted. Counting them (`ros2 topic info /clock --no-daemon --spin-time 3`)
# gives false negatives: with /clock published for 24 s, 2 checks out of 12
# said 0 publishers, because a new participant does not always discover the
# whole graph in 3 s. And a false 0 here is a FAILED with no retry on a healthy
# stack. A received message cannot be false, and the wait lasts as long as
# discovery takes: 10 out of 10 right.
#
# Without the ros2 daemon and with the type given: the daemon remembers what
# it saw even after it is gone (the /clock bridge of a dead Gazebo),
# the trap sim_stack.sh avoids when waiting for its actions. With a message in
# between it cannot fool anyone either, but this way it needs no thought.
#
# Up to CLOCK_TRIES waits of CLOCK_TIMEOUT s each, each with a new process:
# only when none of them heard anything does it exit 3. What counts as heard
# is the line that is ONLY a number (the clock's seconds), not the first one:
# Fast DDS writes its errors on standard output ("RTPS_TRANSPORT_SHM Error ...
# open_and_lock_file failed", seen after killing nodes with KILL), and taking
# the first line would count as heard a /clock that never came.
CLOCK_TIMEOUT=10
CLOCK_TRIES=3

hear_clock() {   # hear_clock   -> prints the clock's seconds, or nothing
    timeout "$CLOCK_TIMEOUT" ros2 topic echo /clock rosgraph_msgs/msg/Clock \
        --once --no-daemon --field clock.sec 2>/dev/null | grep -m1 -E '^[0-9]+$'
}

# With --clock-heard nothing is waited for: the caller heard a /clock message
# from a participant that has been alive the whole start-up, and a received
# message cannot be false (above). That is what saves these seconds on every
# connection; without the flag it waits, retry with exit 3 included.
if [ "$SIM_CLOCK" = true ] && [ -n "$CLOCK_HEARD" ]; then
    echo "   /clock heard by the caller; not waiting for it again"
elif [ "$SIM_CLOCK" = true ]; then
    SEC=""
    for try in $(seq 1 "$CLOCK_TRIES"); do
        SEC=$(hear_clock)
        [ -n "$SEC" ] && break
        echo "   no /clock message in ${CLOCK_TIMEOUT} s (try $try of $CLOCK_TRIES)"
    done
    if [ -z "$SEC" ]; then
        echo "   nobody publishes /clock: relaunching nothing on simulated time"
        echo "   (bring the simulator up first: $SCRIPT_DIR/sim_stack.sh up)"
        exit 3
    fi
    echo "   /clock published (t=$SEC s)"
fi

# ----------------------------------------------------------------------
# Warning the watchdog
# ----------------------------------------------------------------------
# The watchdog is warned BEFORE killing: the reason is in restart_app.sh. If it
# is not there, this fails and nothing happens: there would be nobody to raise
# an alarm. ONCE per restart: with --warned the caller already did it
# (link_manager, the same instant it runs this), and asking again would only
# cost a few seconds of CLI and a second "restart announced" in the log.
if [ -n "$WARNED" ]; then
    echo "   watchdog already warned by the caller"
else
    timeout 10 ros2 service call /system_watchdog/expect_restart std_srvs/srv/Trigger {} >/dev/null 2>&1 || true
fi

# ----------------------------------------------------------------------
# Noting what is there
# ----------------------------------------------------------------------
# Everything that has to be brought back is noted BEFORE killing.
HAD_TOOL=""; is_up tool_manager && HAD_TOOL=1
TOOL=""
if [ -n "$HAD_TOOL" ] && [ -n "$TOOL_GIVEN" ]; then
    # The caller read it from /tool_state by subscription, the same source as
    # read_tool's `echo --once` without its seconds of discovery.
    TOOL=$TOOL_PASSED
    echo "   tool fitted (told by the caller): ${TOOL:-none}"
elif [ -n "$HAD_TOOL" ]; then
    read_tool "$FALLBACK_TOOL"
fi

# ----------------------------------------------------------------------
# Down
# ----------------------------------------------------------------------
# Only these two. kill_node catches by install path, which does not appear on
# any other node's line: the reason is in nodes_common.sh.
stop_clock_nodes() {   # stop_clock_nodes <signal>
    local signal=$1
    kill_node "$signal" motion_controller run
    kill_node "$signal" tool_manager launch
}

stop_clock_nodes -TERM
if ! wait_down 30 motion_controller tool_manager; then
    echo "   one of them is still up 3 s after the TERM; KILL"
    stop_clock_nodes -KILL
    wait_down 20 motion_controller tool_manager
fi

# ----------------------------------------------------------------------
# Up
# ----------------------------------------------------------------------
# start_node() (nodes_common.sh) starts nothing over a survivor; it is named
# here.
for n in motion_controller tool_manager; do
    is_up "$n" && echo "   $n survived the stop; not starting another on top"
done

echo "== motion_controller and tool_manager with use_sim_time=$SIM_CLOCK"
if [ -n "$HAD_TOOL" ]; then
    # With no tool, fitted_tool is not passed: the launch leaves it empty.
    if [ -n "$TOOL" ]; then
        start_node tool_manager 0 "$LOG_NODES" --same-session -- ros2 launch barc_tool_manager tool_manager.launch.py \
            fitted_tool:="$TOOL" use_sim_time:=$SIM_CLOCK
    else
        start_node tool_manager 0 "$LOG_NODES" --same-session -- ros2 launch barc_tool_manager tool_manager.launch.py \
            use_sim_time:=$SIM_CLOCK
    fi
fi
start_node motion_controller 0 "$LOG_NODES" --same-session -- ros2 run barc_motion_controller motion_controller \
    --ros-args -p use_sim_time:=$SIM_CLOCK

# ----------------------------------------------------------------------
# Check
# ----------------------------------------------------------------------
EXPECTED="motion_controller"
[ -n "$HAD_TOOL" ] && EXPECTED="tool_manager $EXPECTED"
since=$SECONDS
while :; do
    MISSING=""
    for n in $EXPECTED; do
        is_up "$n" || MISSING="$MISSING $n"
    done
    [ -z "$MISSING" ] && break
    if [ $((SECONDS - since)) -ge "$START_MAX" ]; then
        echo "did NOT start:$MISSING  (see $LOG_NODES)"
        exit 1
    fi
    # 0.2 s and not 1: they show in `ps` in little over a second, and every
    # extra round is connection time spent doing nothing.
    sleep 0.2
done
echo "clock nodes up ($EXPECTED), use_sim_time=$SIM_CLOCK"
exit 0
