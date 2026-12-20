#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# stop.sh -- Brings the whole of BARC down: peripherals, application layer,
# the port's stack.
#
# This lives in a script and not in an alias for one concrete reason: `pkill -f`
# matches against the WHOLE command line of each process, and the line of the
# shell that runs it contains the pattern itself. Typed by hand in an ssh
# session, it kills itself. Inside a script, the pattern is not on the parent
# shell's line.
#
# How the patterns are chosen, and why a bare name will not do: nodes_common.sh.
#
# It is the counterpart of launch_barc.sh, which never kills anything.
# Restarting something means coming through here, and that is the idea: so
# nothing is relaunched on top of what was still alive.
#
# REACH -- READ THIS IF YOU HAVE ANOTHER WORKSPACE UP
# The nodes of this repo are caught by their install path, `/lib/<package>/`,
# which only appears on the line of a node of THIS workspace. Foreign
# processes have no such protection: robot_state_publisher, rviz2, joy_node
# and parameter_bridge are killed by bare name, because the simulator's
# robot_state_publisher carries no mark of its workspace on its command line
# to tell it apart from another one's. So if you have the test bench, or any
# other ROS workspace, running on the same machine, stopping BARC takes those
# with it, and the first thing you will see over there is an RViz with no TF
# without having touched anything.
#
# There is no reliable way to narrow it, so instead of hiding it the script
# prints every foreign process it finds, with its PID, right before bringing
# it down.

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

# The foreign processes that are not a port's stack. The simulator's (Gazebo,
# MoveIt, robot_state_publisher, the bridge, RViz) is brought down by
# sim_stack.sh and the real arm's (the micro-ROS agent, robot_state_publisher,
# move_group, arm_control) by arm_stack.sh, both at the end: each is a port's
# stack, and bringing it down is its script's job also when the port is
# closed with the rest of the system up.
FOREIGN="joy_node"

# The scripts that start nodes on their own, FIRST on every pass. They are not
# nodes, kill_node does not see them, and they do not die with whoever
# launched them:
#   - the two link_manager runs in their own session (processes.py): a
#     restart_clock_nodes.sh caught while the clock is being set would go on
#     waiting for /clock and relaunch motion_controller and tool_manager some
#     19 s later, with everything else already down; a `sim_stack.sh up` or
#     `arm_stack.sh up` half-way would go on raising its stack;
#   - the two launchers, launch_barc.sh and restart_app.sh, if half-way: a
#     stop during start-up (with --port, the stack comes up while the launcher
#     is still on its margins) would leave input_router and motion_controller
#     up, launched after the pass that was meant to bring them down.
# Before the nodes, because what they relaunch are nodes; and on both passes,
# because link_manager stays alive until half-way through the first and could
# launch another. Whatever they had already started falls with the nodes, and
# the stacks with their `down` at the end.
#
# The launchers are matched by PATTERN_LAUNCHERS (nodes_common.sh), which is
# also why a stop.sh started by a closing launcher does not take itself down.
stop_helpers() {   # stop_helpers <signal>
    local signal=$1
    pkill "$signal" -f -- "$PATTERN_LAUNCHERS" 2>/dev/null
    pkill "$signal" -f -- "$PATTERN_CLOCK_HELPER" 2>/dev/null
    pkill "$signal" -f -- "$PATTERN_STACK_HELPER" 2>/dev/null
    return 0
}


stop_pass() {   # stop_pass <signal>
    # Reverse start-up order: first those that ask, then those that obey. The
    # other way round, motion_controller takes orders from a pad that is dying.
    local signal=$1 pattern
    stop_helpers "$signal"
    kill_node "$signal" system_watchdog run
    kill_node "$signal" barc_gui run
    kill_node "$signal" barc_translator run
    kill_node "$signal" gamepad_driver launch
    sleep 1

    kill_node "$signal" input_router run
    kill_node "$signal" motion_controller run
    kill_node "$signal" routine_manager launch
    kill_node "$signal" tool_manager launch
    # link_manager before its stack (the stack scripts, at the end): if it saw
    # the stack fall while alive, it would start relaunching it.
    kill_node "$signal" link_manager run
    kill_node "$signal" mode_manager run
    sleep 1

    # Listed before they are killed, because this is where the script can
    # overreach: these patterns match any workspace on the machine, not only
    # ours. If a node goes missing in the test bench tomorrow, this list is
    # the only evidence that this stop took it and it did not just die. The
    # second pass, the -KILL one, also shows who did not obey the -TERM.
    pgrep -a -f -- "$FOREIGN" 2>/dev/null | while read -r pid command; do
        echo "  foreign ${signal#-} -> PID $pid: $command"
    done

    echo "$FOREIGN" | tr '|' '\n' | while read -r pattern; do
        [ -n "$pattern" ] && pkill "$signal" -f -- "$pattern" 2>/dev/null
    done
    sleep 2
    return 0
}

stop_pass -TERM
# Whatever is still up after a SIGTERM is not going to leave by itself.
stop_pass -KILL

# An external tool's node and driver (a sheet's driver.start): tool_manager
# brings them down when it closes, and writes their process groups down while
# they run (barc_tool_sdk.processes.GROUPS_FILE), so that what outlives a
# tool_manager killed half-way is brought down here. SIGINT first, as a
# Ctrl+C, then SIGKILL; each group is its own, so nothing else is touched.
TOOL_GROUPS_FILE="${TMPDIR:-/tmp}/barc_tool_groups_$(id -u)"
if [ -f "$TOOL_GROUPS_FILE" ]; then
    while read -r group; do
        [ -n "$group" ] && kill -INT -- "-$group" 2>/dev/null && echo "  tool group $group: SIGINT"
    done < "$TOOL_GROUPS_FILE"
    sleep 3
    while read -r group; do
        [ -n "$group" ] && kill -KILL -- "-$group" 2>/dev/null && echo "  tool group $group: SIGKILL"
    done < "$TOOL_GROUPS_FILE"
    rm -f "$TOOL_GROUPS_FILE"
fi

# The ports' stacks, last: whatever used them is already down. Each script
# does its own TERM and KILL and prints every process with its PID before
# bringing it down. Their exit codes are not looked at here: the check below
# asks for Gazebo, move_group and the agent itself.
"$SCRIPT_DIR/arm_stack.sh" down
"$SCRIPT_DIR/sim_stack.sh" down

# The daemon caches dead nodes and then `ros2 node list` lies for minutes.
# Dropping it here saves diagnosing a ghost on the next start.
ros2 daemon stop >/dev/null 2>&1

# Checked rather than assumed: a stop that says "stopped" with something still
# up is how things end up relaunched on top. link_manager too: one alive after
# the stop is exactly the one that raises the stack again.
LEFT=""
for n in mode_manager link_manager motion_controller input_router routine_manager tool_manager gamepad_driver barc_gui barc_translator system_watchdog arm_control; do
    is_up "$n" && LEFT="$LEFT $n"
done
pgrep -f -- "$PATTERN_CLOCK_HELPER" >/dev/null 2>&1 && LEFT="$LEFT restart_clock_nodes.sh"
pgrep -f -- "$PATTERN_STACK_HELPER" >/dev/null 2>&1 && LEFT="$LEFT stack_script(up)"
pgrep -f -- "$PATTERN_GAZEBO" >/dev/null 2>&1 && LEFT="$LEFT gazebo"
pgrep -f -- "$PATTERN_MOVEIT" >/dev/null 2>&1 && LEFT="$LEFT move_group"
pgrep -f -- "$PATTERN_AGENT" >/dev/null 2>&1 && LEFT="$LEFT micro-ROS_agent"

# The session is over: the pad's speed and jog space go with it (PAD_STATE,
# nodes_common.sh).
rm -f "$PAD_STATE"

if [ -n "$LEFT" ]; then
    echo "Could NOT bring everything down, still up:$LEFT"
    exit 1
fi
echo "BARC stopped"
