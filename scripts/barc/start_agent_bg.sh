#!/bin/bash
# start_agent_bg.sh -- Starts the micro-ROS agent over WiFi UDP in the
# background, surviving the ssh session.
#
#   start_agent_bg.sh [verbose_level]      (default 4)
#
# The counterpart of launch_agent.sh for when nobody stays at a terminal: the
# agent goes in a session of its own (setsid) with its output in
# /tmp/agent.log and the launcher's PID in /tmp/agent.pid. A previous agent,
# by that PID or by PATTERN_AGENT_UDP (nodes_common.sh), is killed first: two
# agents on one UDP port fight over it.
#
# The agent's workspace is external (MICROROS_WS in config/barc/paths.env);
# the UDP port comes from AGENT_PORT if the caller set it, else the standard
# micro-ROS agent port.

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/../../config/barc/paths.env"
source "$SCRIPT_DIR/nodes_common.sh"

VERBOSE=${1:-4}
AGENT_PORT=${AGENT_PORT:-8888}
AGENT_LOG=/tmp/agent.log
AGENT_PID=/tmp/agent.pid

# The previous instance, by its PID and by its pattern.
if [ -f "$AGENT_PID" ]; then
    OLD=$(cat "$AGENT_PID" 2>/dev/null)
    if [ -n "$OLD" ] && kill -0 "$OLD" 2>/dev/null; then
        kill -9 "$OLD" 2>/dev/null
        sleep 0.3
    fi
fi
pkill -9 -f -- "$PATTERN_AGENT_UDP" 2>/dev/null
sleep 0.3

rm -f "$AGENT_LOG"

setsid bash -c "
    source /opt/ros/jazzy/setup.bash
    source $MICROROS_WS/install/setup.bash
    exec ros2 run micro_ros_agent micro_ros_agent udp4 --port $AGENT_PORT -v$VERBOSE
" < /dev/null > "$AGENT_LOG" 2>&1 &

LAUNCHER_PID=$!
echo "$LAUNCHER_PID" > "$AGENT_PID"
disown

# A short wait so the agent binds the socket, then it is checked.
sleep 2
if pgrep -f -- "$PATTERN_AGENT_UDP" >/dev/null 2>&1; then
    echo "agent OK (launcher PID $LAUNCHER_PID, log $AGENT_LOG)"
    pgrep -a -f -- "$PATTERN_AGENT_UDP"
else
    echo "ERROR: the agent did not start. See $AGENT_LOG"
    tail -5 "$AGENT_LOG"
    exit 1
fi
