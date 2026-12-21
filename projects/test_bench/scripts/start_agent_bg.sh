#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# start_agent_bg.sh — Brings up micro_ros_agent in the background, surviving SSH.
# Usage: ./start_agent_bg.sh [verbose_level]
# Default verbose=4. Log in /tmp/agent.log. PID in /tmp/agent.pid.

VERB=${1:-4}

# ---- Configuration ----
# Agent workspace path from this project's config (projects/test_bench/config/paths.env); UDP port from the
# environment if a caller set it, else the standard micro-ROS agent port.
source "$(cd "$(dirname "${BASH_SOURCE[0]}")/../config" && pwd)/paths.env"
AGENT_PORT=${AGENT_PORT:-8888}

# ---- Stop any previous instance ----
if [ -f /tmp/agent.pid ]; then
    OLD=$(cat /tmp/agent.pid 2>/dev/null)
    if [ -n "$OLD" ] && kill -0 "$OLD" 2>/dev/null; then
        kill -9 "$OLD" 2>/dev/null
        sleep 0.3
    fi
fi
pkill -9 -f 'micro_ros_agent udp4' 2>/dev/null
sleep 0.3

rm -f /tmp/agent.log

# ---- Start detached (setsid) so it survives the SSH session ----
setsid bash -c "
    source /opt/ros/jazzy/setup.bash
    source $MICROROS_WS/install/setup.bash
    exec ros2 run micro_ros_agent micro_ros_agent udp4 --port $AGENT_PORT -v$VERB
" < /dev/null > /tmp/agent.log 2>&1 &

AGENT_LAUNCHER_PID=$!
echo "$AGENT_LAUNCHER_PID" > /tmp/agent.pid
disown

# Short wait so the agent binds the socket
sleep 2

# ---- Confirm it is running ----
if pgrep -fa 'micro_ros_agent udp4' >/dev/null 2>&1; then
    echo "agent OK (launcher PID $AGENT_LAUNCHER_PID, log /tmp/agent.log)"
    pgrep -fa 'micro_ros_agent udp4' | grep -v pgrep
else
    echo "ERROR: agent did not start. See /tmp/agent.log"
    tail -5 /tmp/agent.log
    exit 1
fi
