#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# sim_stack.sh -- The simulator port's stack: raise it, lower it, look at it.
#
#   sim_stack.sh up [--window] [world]
#   sim_stack.sh down
#   sim_stack.sh status
#
# The stack is what the simulator puts in the arm's place: Gazebo with its
# controllers, robot_state_publisher, the /clock bridge and move_group. All of
# it comes out of a single `sim_moveit.launch.py`.
#
# WHY THIS IS A SCRIPT OF ITS OWN
# The simulator is one of the three ports, and opening or closing it is done
# with the rest of the system up: link_manager calls this when it opens or
# closes the SIM port, and a person can call it from a console. Both run the
# same command and wait for the same thing, because it is this file and not a
# copy of it.
#
# The other two ports, USB and WiFi, have their counterpart, arm_stack.sh,
# with the same three verbs. Whoever calls them needs to know no more about
# the port than that.
#
# WHAT EACH VERB PROMISES
# up      Raises nothing on top of what is already up: if the simulator is up
#         it says "already up" and exits 0 without touching it, as the
#         launcher does with each node. Otherwise it launches and does NOT
#         take the stack as up until it sees SERVED the two actions movement
#         lives on: `move_action` (move_group) and
#         `arm_controller/follow_joint_trajectory` (the controllers loaded
#         inside Gazebo).
#         Exit codes, for a caller that is a program:
#           0  both with a server (or it was already up)
#           1  they did not appear in 120 s; what was launched is left as it
#              is, so the log and the processes can tell what happened.
#              Bringing it down is `down`.
#           2  the world asked for does not exist; nothing is launched
# down    TERM and then KILL on the simulator's processes, printing each one
#         with its PID before bringing it down. Exits 1 if anything survives
#         both.
# status  Says whether the simulator is up (the same question the launcher
#         asks: is_sim_up) and the PID of each process of the stack. Touches
#         nothing.
#
# THE WORLD
# A bare name is looked up in barc_gazebo/worlds and in
# ~/.local/share/barc/worlds, the two folders gazebo.launch.py puts on
# GZ_SIM_RESOURCE_PATH. It is checked HERE before launching because Gazebo
# with a world that does not exist does not fail fast: it exits with an error
# buried in the log and whoever waits for move_action eats the whole two
# minutes for nothing.
#
# THE CLOCK STARTS FROM THE WALL CLOCK
# `up` starts Gazebo with initial_sim_time:=$(date +%s), with window and
# without: the simulated clock starts at the wall second the port opens, not
# at zero. The nodes that are not restarted with the port (the GUI,
# mode_manager) keep a tf buffer from one connection to the next, and with a
# Gazebo born at zero every time, each new transform would carry a stamp
# OLDER than the last one they had: tf2 drops it (TF_OLD_DATA) and the arm
# stays drawn in the previous session's pose. Starting from the wall clock,
# each session stamps after the last one, and simulated and wall time stay
# together but for the drift of the real-time factor. The machine's wall
# clock is NOT touched: it belongs to everyone and is not the problem.
#
# REACH
# robot_state_publisher, rviz2 and parameter_bridge are killed by bare name,
# and that reaches those of OTHER workspaces on the machine. The reason is in
# stop.sh's header; that is why `down` lists every foreign process with its
# PID before killing it.
#
# WHAT IT DOES NOT DO
# It does not start the GUI, link_manager or the application nodes
# (launch_barc.sh does), and it does not touch the real arm's stack
# (arm_stack.sh). It never changes the machine's wall clock.

set -u

# ---- Paths and limits ----

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
WS="$REPO_ROOT/projects/barc/ros2_ws"
DEFAULT_WORLD=arm_world.sdf
UP_MAX=120

# Process patterns and the node log shared with the other stack scripts.
source "$SCRIPT_DIR/nodes_common.sh"

# The simulator's processes. Gazebo and MoveIt come out of no package of this
# repo, so they go by patterns of their own; the first two live in
# nodes_common.sh so the same string is not written in two places.
SIM_STACK="$PATTERN_GAZEBO|$PATTERN_MOVEIT|sim_moveit.launch.py|sim_respawn.launch.py|robot_state_publisher|ros_gz_bridge|parameter_bridge|gz-sim-server|gz-sim-gui|rviz2"

# ---- Usage ----
usage() {   # usage   -> prints the verbs
    echo "usage: $(basename "$0") up [--window] [world] | down | status"
    echo ""
    echo "  up      raises Gazebo + MoveIt2 and waits for move_action and the arm_controller (up to ${UP_MAX} s)"
    echo "          --window   with Gazebo's window (by default, without it)"
    echo "          world      a name in barc_gazebo/worlds or ~/.local/share/barc/worlds,"
    echo "                     or a path (by default $DEFAULT_WORLD)"
    echo "  down    brings down Gazebo, MoveIt2, robot_state_publisher, the bridge and RViz"
    echo "  status  says whether the simulator is up and with which PIDs"
    echo ""
    echo "Exit of up: 0 up, 1 not up in ${UP_MAX} s, 2 the world does not exist."
}


# ---- Loading ROS and the workspace ----
load_ros() {   # load_ros   -> ROS and the workspace sourced, or exit 1
    # ROS's setup.bash files read unset variables, so `set -u` would kill them
    # on their first line. It is loosened for that alone and tightened again.
    if [ ! -f "$WS/install/setup.bash" ]; then
        echo "No built workspace found in:"
        echo "   $WS/install"
        echo "Build it first:  cd $WS && colcon build --symlink-install"
        exit 1
    fi
    set +u
    source /opt/ros/jazzy/setup.bash
    source "$WS/install/setup.bash"
    set -u
}


list_stack() {   # list_stack <prefix>
    # Prints every process of the stack with its PID, behind a prefix that
    # says why it is listed. With no processes it prints nothing.
    pgrep -a -f -- "$SIM_STACK" 2>/dev/null | while read -r pid command; do
        echo "  $1 -> PID $pid: $command"
    done
}

# ----------------------------------------------------------------------
# The world: where a name is looked up
# ----------------------------------------------------------------------
world_exists() {   # world_exists <world>   -> 0 if the world exists
    # With a slash in it, it is a path and is looked at as it is; otherwise,
    # in the two world folders, in the same order as GZ_SIM_RESOURCE_PATH: the
    # package's first.
    local world=$1 share external
    case "$world" in
        */*) [ -f "$world" ]; return ;;
    esac
    share="$(ros2 pkg prefix barc_gazebo 2>/dev/null)/share/barc_gazebo/worlds"
    [ -f "$share/$world" ] && return 0
    # The external folder comes from barc_utils.paths, the same function
    # gazebo.launch.py resolves it with: BARC_DATA_DIR included. Writing it
    # here by hand would be a second copy of a path, and the first to drift.
    external="$(python3 -c 'from barc_utils.paths import data_path; print(data_path("worlds"))' 2>/dev/null)"
    [ -n "$external" ] && [ -f "$external/$world" ]
}

# ----------------------------------------------------------------------
# Raising the simulator (up)
# ----------------------------------------------------------------------
action_served() {   # action_served <action>   -> 0 if the action has a server
    # A client does not count: the reason is in stack_up(), beside the wait.
    ros2 action info "/$1" 2>/dev/null | grep -q "Action servers: [1-9]"
}


stack_up() {   # stack_up [--window] [world]   -> exits 1 or 2 on failure
    local window="" world="$DEFAULT_WORLD"
    while [ $# -gt 0 ]; do
        case "$1" in
            --window) window=1 ;;
            -*) echo "unknown argument: $1  (try --help)"; exit 1 ;;
            *)  world=$1 ;;
        esac
        shift
    done

    if is_sim_up; then
        echo "   already up, left alone: simulator (Gazebo + MoveIt2)"
        return 0
    fi

    load_ros
    if ! world_exists "$world"; then
        echo "   the world '$world' does not exist: neither in barc_gazebo/worlds nor in the"
        echo "   data folder's worlds (~/.local/share/barc/worlds). Launching nothing."
        exit 2
    fi

    echo "== Simulator (Gazebo + MoveIt2, world $world)"
    # Detached with setsid: whoever asks for it -- the launcher, link_manager,
    # a console -- can go away without taking the stack with it. It comes down
    # with `down`, never because a terminal was closed.
    #
    # Without the window gz_args is overridden to ask for the server alone
    # (-s). With the window gz_args is NOT passed: the launch's own brings the
    # window and its --gui-config, which is what leaves the scene framed;
    # writing it here would be a second copy of that path.
    #
    # The clock's start goes in both: the reason is in the header.
    local start
    start=$(date +%s)
    echo "   simulated clock from wall second $start"
    if [ -n "$window" ]; then
        setsid ros2 launch barc_gazebo sim_moveit.launch.py rviz:=false world:="$world" \
            initial_sim_time:="$start" >> "$LOG_NODES" 2>&1 < /dev/null &
    else
        setsid ros2 launch barc_gazebo sim_moveit.launch.py rviz:=false world:="$world" \
            gz_args:="-s -r -v1" initial_sim_time:="$start" >> "$LOG_NODES" 2>&1 < /dev/null &
    fi

    # It waits for the two actions movement lives on to have a SERVER. Three
    # traps would each make the wait return 0 with the stack not up:
    #
    # - move_action alone is not enough: move_group does not depend on Gazebo.
    #   With a broken world, Gazebo dies reading it, move_group comes up all
    #   the same and move_action appears after 3 s. The server of
    #   arm_controller/follow_joint_trajectory, instead, lives INSIDE Gazebo
    #   (gz_ros2_control) and only exists once the spawner has loaded the
    #   controllers: seeing it is seeing that the simulated arm exists.
    # - `ros2 action list` will not do for that: it also lists actions that
    #   only have a CLIENT. move_group is a client of the arm_controller, so
    #   with Gazebo dead the action would be listed all the same. And with the
    #   rest of the system up (link_manager opening the port) motion_controller
    #   is a client of move_action. Hence `ros2 action info` and its
    #   "Action servers".
    # - The ros2 daemon remembers what it saw even after it is gone: with the
    #   stack just brought down by `down` it kept answering for the
    #   arm_controller of a Gazebo killed with KILL. It is dropped here, and
    #   the next `ros2` starts it clean, seeing the network as it is.
    #
    # The deadline is counted on the wall clock (SECONDS) and not by adding up
    # the sleeps: each query takes its own time, the first after dropping the
    # daemon a few seconds, and adding up only the sleeps would announce less
    # time than went by.
    ros2 daemon stop >/dev/null 2>&1
    local since=$SECONDS
    until action_served move_action &&
          action_served arm_controller/follow_joint_trajectory; do
        sleep 2
        if [ $((SECONDS - since)) -ge "$UP_MAX" ]; then
            echo "   Gazebo/MoveIt did not come up in $((UP_MAX / 60)) minutes. The log:"
            tail -20 "$LOG_NODES"
            exit 1
        fi
    done
    echo "   simulator up: move_action and arm_controller served after $((SECONDS - since)) s"
    return 0
}


# ----------------------------------------------------------------------
# Bringing it down (down)
# ----------------------------------------------------------------------
stop_stack_pass() {   # stop_stack_pass <signal>
    local signal=$1 pattern
    # Listed before they are killed: these patterns match any workspace on the
    # machine, and this list is the only evidence that this script took them.
    # The -KILL pass also shows who did not obey the -TERM.
    list_stack "foreign ${signal#-}"
    echo "$SIM_STACK" | tr '|' '\n' | while read -r pattern; do
        [ -n "$pattern" ] && pkill "$signal" -f -- "$pattern" 2>/dev/null
    done
    sleep 2
    return 0
}


stack_down() {   # stack_down   -> exits 1 if anything survives
    stop_stack_pass -TERM
    # Whatever is still up after a SIGTERM is not going to leave by itself.
    stop_stack_pass -KILL
    # Checked rather than assumed, as in stop.sh.
    if pgrep -f -- "$SIM_STACK" >/dev/null 2>&1; then
        echo "Could NOT bring the simulator fully down, still up:"
        list_stack "left"
        exit 1
    fi
    echo "simulator down"
}


# ----------------------------------------------------------------------
# Looking at it (status)
# ----------------------------------------------------------------------
stack_status() {   # stack_status   -> prints whether it is up and its processes
    if is_sim_up; then
        echo "   [yes] simulator (Gazebo + MoveIt2)"
    else
        echo "   [no] simulator (Gazebo + MoveIt2)"
    fi
    # Also with [no]: a half stack (Gazebo without move_group, an orphaned
    # robot_state_publisher) is exactly what needs to be seen.
    list_stack "stack"
}

# ---- Entry point ----
case "${1:-}" in
    up)          shift; stack_up "$@" ;;
    down)        stack_down ;;
    status)      stack_status ;;
    --help|-h)   usage ;;
    *)           usage; exit 1 ;;
esac
