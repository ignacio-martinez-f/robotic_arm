#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# launch_nema_bench.sh — Starts the full NEMA bench: micro-ROS agent + control nodes.
# Asks for the transport mode before starting.
#
# This launcher does not reset the firmware at startup: it only starts the agent
# and the nodes. The firmware reconnects on its own (it rebuilds its micro-ROS
# session when the agent appears, and re-creates it at boot). reset_p4.sh runs
# only when the system_watchdog calls it as a last resort, after the link stays
# down; the launcher gives the watchdog the transport and the reset-script path
# (and exports the reset network values) for that purpose.

# Resolve this script's own directory so the launcher is self-contained: it uses
# the repo's built ros2_ws regardless of the cwd.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
REPO_WS="$REPO_ROOT/projects/test_bench/ros2_ws"

# Central config: this bench's paths (repo root, agent ws, reset script,
# runtime config dir, esp_components) + its network.
source "$REPO_ROOT/projects/test_bench/config/paths.env"
source "$REPO_ROOT/projects/test_bench/config/network.env"
# Export the network values so the bench's reset_p4.sh — invoked by the watchdog
# (a child process) as a last resort — targets this bench's P4.
export P4_IPS="$P4_RESET_IPS" P4_UDP_PORT="$P4_RESET_PORT" MAGIC="$RESET_MAGIC"

# ---- 1. Base ROS2 environment (system ROS + external micro-ROS agent workspace) ----
source /opt/ros/jazzy/setup.bash
source "$MICROROS_WS/install/local_setup.bash"

# ---- 2. Transport selection ----
echo ""
echo "Select the micro-ROS transport:"
echo "  1) Serial USB S3   (/dev/ttyUSB0 @ 921600 — CP210x)"
echo "  2) WiFi UDP        (port $AGENT_PORT)"
echo "  3) Serial USB P4   (/dev/ttyACM1 @ 115200 — CH343P, with stty -hupcl)"
echo ""
read -rp "Option [1/2/3]: " option

case "$option" in
    1)
        TRANSPORT=usb
        AGENT_CMD="ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 921600"
        ;;
    2)
        TRANSPORT=wifi
        AGENT_CMD="ros2 run micro_ros_agent micro_ros_agent udp4 --port $AGENT_PORT"
        ;;
    3)
        if [ ! -e /dev/ttyACM1 ]; then
            echo "ERROR: /dev/ttyACM1 does not exist. Is the P4 connected?"
            exit 1
        fi
        TRANSPORT=usb
        # stty -hupcl is MANDATORY on the CH343P (otherwise opening the port
        # resets the P4 and the XRCE handshake never completes).
        echo "Configuring CH343P termios (stty -hupcl)..."
        stty -F /dev/ttyACM1 115200 cs8 -cstopb -parenb -crtscts -ixon -ixoff -hupcl raw -echo
        AGENT_CMD="ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM1 -b 115200"
        ;;
    *)
        echo "Invalid option. Exiting."
        exit 1
        ;;
esac

# ---- 3. micro-ROS agent ----
# First clear any previous instance to avoid EADDRINUSE
# (errno 98) when binding :8888/udp or the serial port. Covers: background
# agents (start_agent_bg.sh), previous runs not closed, or processes left
# hanging from an earlier session.
pkill -f 'micro_ros_agent ' 2>/dev/null
rm -f /tmp/agent.pid
sleep 0.3

echo "[1/3] Starting micro-ROS agent ($TRANSPORT)..."
$AGENT_CMD &
AGENT_PID=$!
sleep 0.5

# ---- 4. Project workspace (the repo's own built ros2_ws) ----
if [ ! -f "$REPO_WS/install/setup.bash" ]; then
    echo "ERROR: workspace not built. Run: (cd \"$REPO_WS\" && colcon build)"
    kill $AGENT_PID 2>/dev/null
    exit 1
fi
source "$REPO_WS/install/setup.bash"

# ---- 5. Project launch ----
# Transport and reset-script path go to the watchdog for last-resort recovery
# if the P4 hangs.
echo "[2/3] Launching NEMA bench (transport=$TRANSPORT)..."
ros2 launch nema_bench nema_twin.launch.py \
    transport:=$TRANSPORT \
    reset_script:="$RESET_SCRIPT" \
    config_dir:="$NEMA_RUNTIME_DIR"

# ---- 6. Cleanup on exit ----
echo "[3/3] Stopping micro-ROS agent..."
kill $AGENT_PID 2>/dev/null
echo "System shut down."
