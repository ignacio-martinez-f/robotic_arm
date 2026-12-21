#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# arm_stack.sh -- The real arm's stack, for the USB and WiFi ports: raise it,
# lower it, look at it.
#
#   arm_stack.sh up usb <device>
#   arm_stack.sh up wifi
#   arm_stack.sh down
#   arm_stack.sh status
#
# The counterpart of sim_stack.sh. Where the simulator puts Gazebo, the real
# arm puts the micro-ROS agent: the bridge between the arm's firmware
# (XRCE-DDS, over a serial line or over UDP) and ROS 2. Beside it, the three
# pieces of this side that are the same whatever the arm is reached through:
# robot_state_publisher with the plain URDF, move_group, and arm_control, the
# server of /arm_controller/follow_joint_trajectory that feeds the planned
# trajectories to the firmware (the role of the controller inside Gazebo), all
# on the wall clock, from link_manager's real_stack.launch.py (its header says
# why each).
#
# WHAT EACH VERB PROMISES
# up      Starts only the pieces that are not up. Run again after one died, it
#         relaunches that one and leaves the rest alone; with the four up it
#         says "already up" and exits 0 without touching anything. It takes
#         the stack as up when the agent is still alive AGENT_SETTLE s after
#         starting (a device it cannot open, a port it cannot bind, and it is
#         gone by then), robot_state_publisher is running, and move_action and
#         arm_controller/follow_joint_trajectory have a SERVER. It does NOT
#         wait for the arm: an agent with no session is a stack that is up
#         and an arm that has not answered yet, and waiting for it
#         (/joint_states) is the caller's business.
#         Exit codes, for a caller that is a program:
#           0  up (or it already was)
#           1  not up: the agent died on starting, or robot_state_publisher
#              or one of the two actions was not there in UP_MAX s. What was
#              launched is left as it is, so the logs and the processes can
#              tell what happened; bringing it down is `down`. Also a bad
#              argument, or BARC's workspace not built.
#           2  usb: the device does not exist
#           3  the micro-ROS agent is not built (MICROROS_WS in
#              projects/barc/config/paths.env)
#           4  usb: the device's chip is not in projects/barc/config/link.env, so the
#              rate its firmware speaks is unknown
#           5  something else holds the place: another process has the
#              device open, the UDP port is bound by something that is not an
#              agent, an agent is up on the OTHER transport or device, or the
#              simulator's stack (Gazebo, or a robot_state_publisher or
#              move_group without this stack's mark) is up
#         Nothing is launched on 2 to 5.
# down    TERM and then KILL on the agent and the three pieces, printing each
#         with its PID before bringing it down. Exits 1 if anything survives
#         both. Any micro-ROS agent counts, whoever started it: two on one
#         device or one UDP port fight over it.
# status  Says, piece by piece, what is up, and with the agent up whether the
#         arm is publishing /joint_states. Touches nothing.
#
# THE SERIAL LINE
# The device is named by the caller -- a /dev/serial/by-id link is the one
# that survives replugging -- and its chip is looked up by the USB vendor and
# product ids udev reports for it, in the SERIAL_CHIPS table of
# projects/barc/config/link.env: the baud rate and any line flags come from there, and
# are applied with stty before the agent opens the device. The UDP port is
# AGENT_UDP_PORT from the same file.
#
# LOGS
# The agent writes to LOG_AGENT (/tmp/arm_agent.log), robot_state_publisher,
# move_group and arm_control to LOG_NODES with every other node. Each `up`
# opens the agent log with a header saying when and on what.
#
# REACH
# The agent is killed by bare name, like stop.sh does: that reaches an agent of
# another workspace too, which is why `down` lists every process with its PID
# first. robot_state_publisher and move_group are only taken when they carry
# this stack's mark; arm_control by its install path, which only this stack
# runs.
#
# WHAT IT DOES NOT DO
# It does not start the simulator (sim_stack.sh), the GUI or the application
# nodes (launch_barc.sh calls this script and starts those), and it does not
# flash or reset the firmware. It does not wait for the arm to answer.

set -u

# ---- Paths, limits and shared configuration ----

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
WS="$REPO_ROOT/projects/barc/ros2_ws"
CONFIG_DIR="$REPO_ROOT/projects/barc/config"
UP_MAX=60
AGENT_SETTLE=2
AGENT_VERBOSITY=4

# Process patterns and log files shared with the other stack scripts.
source "$SCRIPT_DIR/nodes_common.sh"
# MICROROS_WS, the agent's workspace.
source "$CONFIG_DIR/paths.env"
# SERIAL_CHIPS, AGENT_UDP_PORT, ARM_NETWORK (and AGENT_ADDRESS, which only
# link_manager reads).
source "$CONFIG_DIR/link.env"

# ---- Usage ----
# Every process of this stack, for listing and bringing down.
ARM_STACK="$PATTERN_AGENT|$PATTERN_REAL_LAUNCH|$PATTERN_REAL_RSP|$PATTERN_REAL_MOVEIT|$PATTERN_ARM_CONTROL"

usage() {   # usage   -> prints the verbs
    echo "usage: $(basename "$0") up usb <device> | up wifi | down | status"
    echo ""
    echo "  up usb <device>  the micro-ROS agent on the serial device (a /dev/serial/by-id"
    echo "                   link is best), at the rate link.env gives its chip, plus"
    echo "                   robot_state_publisher, move_group and arm_control on the"
    echo "                   wall clock; waits for move_action and the trajectory action"
    echo "                   (up to ${UP_MAX} s)"
    echo "  up wifi          the same with the agent on UDP port $AGENT_UDP_PORT"
    echo "  down             brings down the agent, robot_state_publisher, move_group and"
    echo "                   arm_control"
    echo "  status           says what is up, piece by piece"
    echo ""
    echo "Exit of up: 0 up, 1 not up, 2 no such device, 3 agent not built,"
    echo "4 chip not in link.env, 5 taken by something else."
}


# ---- Loading ROS and the agent's workspace ----
load_ros() {   # load_ros   -> ROS, the workspace and the agent's sourced, or exit 1 / 3
    # ROS's setup.bash files read unset variables, so `set -u` would kill them
    # on their first line. It is loosened for that alone and tightened again.
    if [ ! -f "$WS/install/setup.bash" ]; then
        echo "No built workspace found in:"
        echo "   $WS/install"
        echo "Build it first:  cd $WS && colcon build --symlink-install"
        exit 1
    fi
    if [ ! -f "$MICROROS_WS/install/local_setup.bash" ] ||
       [ ! -x "$MICROROS_WS/install/micro_ros_agent/lib/micro_ros_agent/micro_ros_agent" ]; then
        echo "   the micro-ROS agent is not built in $MICROROS_WS"
        echo "   (MICROROS_WS in projects/barc/config/paths.env). Launching nothing."
        exit 3
    fi
    set +u
    source /opt/ros/jazzy/setup.bash
    source "$WS/install/setup.bash"
    source "$MICROROS_WS/install/local_setup.bash"
    set -u
}


list_stack() {   # list_stack <prefix>
    # Prints every process of the stack with its PID, behind a prefix that
    # says why it is listed. With no processes it prints nothing.
    pgrep -a -f -- "$ARM_STACK" 2>/dev/null | while read -r pid command; do
        echo "  $1 -> PID $pid: $command"
    done
}

# ----------------------------------------------------------------------
# Listing and what is in the way
# ----------------------------------------------------------------------
agent_line() {   # agent_line   -> the running agent's command line, or nothing
    pgrep -a -f -- "$PATTERN_AGENT" 2>/dev/null | head -1 | cut -d' ' -f2-
}


agent_matches() {   # agent_matches <usb|wifi> [device]   -> 0 if the running agent is that one
    # Serial agents are compared by the device they opened, resolved: the
    # by-id link and /dev/ttyACM0 are the same line.
    local line dev
    line=$(agent_line)
    case "$1" in
        wifi) [[ "$line" == *" udp4 "* && "$line" == *"--port $AGENT_UDP_PORT"* ]] ;;
        usb)
            [[ "$line" == *" serial "* ]] || return 1
            dev=$(printf '%s\n' "$line" | sed -n 's/.*--dev \([^ ]*\).*/\1/p')
            [ -n "$dev" ] && [ "$(readlink -f "$dev")" = "$(readlink -f "$2")" ]
            ;;
    esac
}


foreign_stack() {   # foreign_stack   -> 0 (and says what) if the simulator's stack is up
    # Two move_group or two robot_state_publisher are two answers to one
    # question, and a Gazebo publishing /clock puts the planning on another
    # time. Those without this stack's mark are the simulator's, or another
    # workspace's.
    local found="" pid
    pgrep -f -- "$PATTERN_GZ_SERVER" >/dev/null 2>&1 && found=" Gazebo"
    for pid in $(pgrep -f -- "$PATTERN_MOVEIT" 2>/dev/null); do
        pgrep -f -- "$PATTERN_REAL_MOVEIT" | grep -qx "$pid" ||
            found="$found move_group (PID $pid)"
    done
    for pid in $(pgrep -f -- "$PATTERN_RSP" 2>/dev/null); do
        pgrep -f -- "$PATTERN_REAL_RSP" | grep -qx "$pid" ||
            found="$found robot_state_publisher (PID $pid)"
    done
    [ -z "$found" ] && return 1
    echo "   the simulator's stack, or another workspace's, is up:$found."
    echo "   Close that port first (sim_stack.sh down). Launching nothing."
    return 0
}

# ----------------------------------------------------------------------
# The serial line
# ----------------------------------------------------------------------
chip_of() {   # chip_of <device>   -> CHIP_ID, CHIP_NAME, CHIP_BAUD, CHIP_STTY set; 1 if not in link.env
    # The ids as udev has them for the device the link points at; the table
    # holds them in the same lower-case hex.
    local props vid pid id name baud flags
    props=$(udevadm info -q property -n "$(readlink -f "$1")" 2>/dev/null)
    vid=$(printf '%s\n' "$props" | sed -n 's/^ID_VENDOR_ID=//p')
    pid=$(printf '%s\n' "$props" | sed -n 's/^ID_MODEL_ID=//p')
    CHIP_ID="$vid:$pid"
    while read -r id name baud flags; do
        [ -z "$id" ] && continue
        if [ "$id" = "$CHIP_ID" ]; then
            CHIP_NAME=$name
            CHIP_BAUD=$baud
            CHIP_STTY=$flags
            [ "$CHIP_STTY" = "-" ] && CHIP_STTY=""
            return 0
        fi
    done <<< "$SERIAL_CHIPS"
    return 1
}

# ----------------------------------------------------------------------
# Raising the stack (up)
# ----------------------------------------------------------------------
action_served() {   # action_served <action>   -> 0 if the action has a server
    # A client does not count: with the rest of the system up,
    # motion_controller is a client of move_action, and `ros2 action list`
    # would list it with no move_group at all.
    ros2 action info "/$1" 2>/dev/null | grep -q "Action servers: [1-9]"
}


start_agent() {   # start_agent <usb|wifi> [device]   -> exits 1 if it does not stay up
    local what
    if [ "$1" = usb ]; then
        what="serial $2 at $CHIP_BAUD ($CHIP_NAME $CHIP_ID${CHIP_STTY:+, stty $CHIP_STTY})"
    else
        what="udp4 port $AGENT_UDP_PORT"
    fi
    echo "   micro-ROS agent: $what"
    echo "== arm_stack.sh $(date -Iseconds): agent on $what" >> "$LOG_AGENT"
    # Detached with setsid, as sim_stack.sh does with Gazebo: whoever asked
    # for it can go away without taking the arm's link with it.
    if [ "$1" = usb ]; then
        # $CHIP_STTY unquoted on purpose: it is a list of flags, or nothing.
        # shellcheck disable=SC2086
        if ! stty -F "$2" "$CHIP_BAUD" raw -echo $CHIP_STTY 2>> "$LOG_AGENT"; then
            echo "   could not set the line up with stty (see $LOG_AGENT)"
            exit 1
        fi
        setsid ros2 run micro_ros_agent micro_ros_agent serial --dev "$2" \
            -b "$CHIP_BAUD" -v"$AGENT_VERBOSITY" >> "$LOG_AGENT" 2>&1 < /dev/null &
    else
        setsid ros2 run micro_ros_agent micro_ros_agent udp4 --port "$AGENT_UDP_PORT" \
            -v"$AGENT_VERBOSITY" >> "$LOG_AGENT" 2>&1 < /dev/null &
    fi
    sleep "$AGENT_SETTLE"
    if ! pgrep -f -- "$PATTERN_AGENT" >/dev/null 2>&1; then
        echo "   the agent did not stay up. The end of $LOG_AGENT:"
        tail -5 "$LOG_AGENT"
        exit 1
    fi
}


warn_network() {   # warn_network   -> says so if this machine is not on ARM_NETWORK
    # Not a reason to refuse: the agent listens all the same, and the arm's
    # session arrives the moment this machine joins. It is said because
    # otherwise the only symptom is a session that never comes.
    local on
    command -v nmcli >/dev/null 2>&1 || return 0
    on=$(nmcli -t -f ACTIVE,SSID dev wifi 2>/dev/null | sed -n 's/^yes://p' | head -1)
    if [ "$on" != "$ARM_NETWORK" ]; then
        echo "   note: this machine is on '${on:-no WiFi network}', not on '$ARM_NETWORK':"
        echo "   the arm's session will not arrive until it joins."
    fi
}


stack_up() {   # stack_up usb <device> | wifi   -> exits 1 to 5 on failure
    local transport=${1:-} device=${2:-} agent="" rsp="" move_group="" control=""
    case "$transport" in
        usb)  [ -n "$device" ] || { usage; exit 1; } ;;
        wifi) [ -z "$device" ] || { usage; exit 1; } ;;
        *)    usage; exit 1 ;;
    esac

    if [ "$transport" = usb ] && [ ! -e "$device" ]; then
        echo "   the device $device does not exist. Launching nothing."
        exit 2
    fi
    load_ros
    foreign_stack && exit 5

    # The agent: left alone if it is the one asked for, refused if it is
    # another.
    if pgrep -f -- "$PATTERN_AGENT" >/dev/null 2>&1; then
        if ! agent_matches "$transport" "$device"; then
            echo "   an agent is already up on something else: $(agent_line)"
            echo "   Bring it down first (arm_stack.sh down). Launching nothing."
            exit 5
        fi
    else
        agent=1
        if [ "$transport" = usb ]; then
            if ! chip_of "$device"; then
                echo "   the chip of $device ($CHIP_ID) is not in $CONFIG_DIR/link.env:"
                echo "   its baud rate is unknown. Launching nothing."
                exit 4
            fi
            if fuser -s "$(readlink -f "$device")" 2>/dev/null; then
                # fuser prints the PIDs on stdout and the file on stderr.
                local holders
                holders=$(fuser "$(readlink -f "$device")" 2>/dev/null | xargs)
                echo "   $device is open in another process: PID $holders" \
                     "($(ps -o comm= -p "${holders%% *}" 2>/dev/null))"
                echo "   Only one process can hold a serial line. Launching nothing."
                exit 5
            fi
        elif [ -n "$(ss -Huln "sport = :$AGENT_UDP_PORT" 2>/dev/null)" ]; then
            echo "   UDP port $AGENT_UDP_PORT is bound by a process that is not an agent."
            echo "   Launching nothing."
            exit 5
        fi
    fi
    pgrep -f -- "$PATTERN_REAL_RSP" >/dev/null 2>&1 || rsp=1
    pgrep -f -- "$PATTERN_REAL_MOVEIT" >/dev/null 2>&1 || move_group=1
    pgrep -f -- "$PATTERN_ARM_CONTROL" >/dev/null 2>&1 || control=1

    if [ -z "$agent$rsp$move_group$control" ]; then
        echo "   already up, left alone: the arm's stack ($transport)"
        return 0
    fi

    echo "== The arm's stack ($transport)"
    [ "$transport" = wifi ] && warn_network
    if [ -n "$agent" ]; then
        start_agent "$transport" "$device"
    else
        echo "   micro-ROS agent: already up, left alone"
    fi
    if [ -n "$rsp$move_group$control" ]; then
        # The launch file's three switches: only the missing pieces start.
        local rsp_arg=false move_group_arg=false control_arg=false
        [ -n "$rsp" ] && rsp_arg=true
        [ -n "$move_group" ] && move_group_arg=true
        [ -n "$control" ] && control_arg=true
        echo "   starting on the wall clock:${rsp:+ robot_state_publisher}${move_group:+ move_group}${control:+ arm_control}"
        setsid ros2 launch barc_link_manager real_stack.launch.py \
            rsp:="$rsp_arg" move_group:="$move_group_arg" arm_control:="$control_arg" \
            >> "$LOG_NODES" 2>&1 < /dev/null &
    fi

    # The daemon remembers what it saw even after it is gone: a move_group
    # killed a moment ago would still read as served. Dropped here, and the
    # next `ros2` starts it clean. The deadline counts wall time, not sleeps.
    ros2 daemon stop >/dev/null 2>&1
    local since=$SECONDS
    until pgrep -f -- "$PATTERN_REAL_RSP" >/dev/null 2>&1 && action_served move_action &&
          action_served arm_controller/follow_joint_trajectory; do
        sleep 1
        if [ $((SECONDS - since)) -ge "$UP_MAX" ]; then
            if ! pgrep -f -- "$PATTERN_REAL_RSP" >/dev/null 2>&1; then
                echo "   robot_state_publisher did not stay up in $UP_MAX s. The log:"
            elif action_served move_action; then
                echo "   arm_controller/follow_joint_trajectory (arm_control) had no" \
                     "server in $UP_MAX s. The log:"
            else
                echo "   move_action had no server in $UP_MAX s. The log:"
            fi
            tail -20 "$LOG_NODES"
            exit 1
        fi
    done
    if ! pgrep -f -- "$PATTERN_AGENT" >/dev/null 2>&1; then
        echo "   the agent is gone. The end of $LOG_AGENT:"
        tail -5 "$LOG_AGENT"
        exit 1
    fi
    echo "   the arm's stack up: agent, robot_state_publisher, move_action and" \
         "arm_control after $((SECONDS - since)) s; the arm's session is the firmware's" \
         "to open"
    return 0
}


# ----------------------------------------------------------------------
# Bringing it down (down)
# ----------------------------------------------------------------------
stop_stack_pass() {   # stop_stack_pass <signal>
    local signal=$1 pattern
    # Listed before they are killed: the agent is matched by bare name, and
    # this list is the only evidence that this script took it.
    list_stack "stack ${signal#-}"
    echo "$ARM_STACK" | tr '|' '\n' | while read -r pattern; do
        [ -n "$pattern" ] && pkill "$signal" -f -- "$pattern" 2>/dev/null
    done
    sleep 2
    return 0
}


stack_down() {   # stack_down   -> exits 1 if anything survives
    stop_stack_pass -TERM
    # Whatever is still up after a SIGTERM is not going to leave by itself.
    pgrep -f -- "$ARM_STACK" >/dev/null 2>&1 && stop_stack_pass -KILL
    if pgrep -f -- "$ARM_STACK" >/dev/null 2>&1; then
        echo "Could NOT bring the arm's stack fully down, still up:"
        list_stack "left"
        exit 1
    fi
    echo "arm's stack down"
}


# ----------------------------------------------------------------------
# Looking at it (status)
# ----------------------------------------------------------------------
piece() {   # piece <pattern> <text>   -> [yes] or [no] and the text
    if pgrep -f -- "$1" >/dev/null 2>&1; then
        echo "   [yes] $2"
    else
        echo "   [no] $2"
    fi
}


stack_status() {   # stack_status   -> prints each piece, the arm and the processes
    local line publishers
    line=$(agent_line)
    case "$line" in
        *" udp4 "*)   piece "$PATTERN_AGENT" "micro-ROS agent: udp4 port $AGENT_UDP_PORT" ;;
        *" serial "*) piece "$PATTERN_AGENT" "micro-ROS agent: serial $(printf '%s\n' "$line" | sed -n 's/.*--dev \([^ ]*\).*/\1/p')" ;;
        *)            piece "$PATTERN_AGENT" "micro-ROS agent" ;;
    esac
    piece "$PATTERN_REAL_RSP" "robot_state_publisher (plain URDF, wall clock)"
    piece "$PATTERN_REAL_MOVEIT" "move_group (wall clock)"
    piece "$PATTERN_ARM_CONTROL" "arm_control (the trajectory server, wall clock)"
    # The arm itself, only with an agent to bring it: without one, whatever
    # publishes /joint_states is not the arm.
    if [ -n "$line" ]; then
        set +u
        source /opt/ros/jazzy/setup.bash
        set -u
        publishers=$(timeout 10 ros2 topic info /joint_states 2>/dev/null |
            sed -n 's/^Publisher count: //p')
        if [ "${publishers:-0}" -gt 0 ] 2>/dev/null; then
            echo "   [yes] the arm: /joint_states with $publishers publisher(s)"
        else
            echo "   [no] the arm: nobody publishes /joint_states (no session yet)"
        fi
    fi
    # Also with pieces missing: a half stack is exactly what needs to be seen.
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
