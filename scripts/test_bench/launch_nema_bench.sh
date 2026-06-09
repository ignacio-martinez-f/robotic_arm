#!/bin/bash
# launch_nema_bench.sh — Starts the full NEMA bench: micro-ROS agent + control nodes.
# Asks for the transport mode before starting.
#
# Firmware reset at boot: the shared reset_p4.sh runs BEFORE the agent, using the
# mode matching the chosen transport. This guarantees a clean state on every
# launch — uniform across USB and WiFi, and robust to firmware XRCE state left
# hanging from previous runs.
#
# Opt-out: if the P4 is already running fine and you only want to connect the
# agent and the nodes without losing ~5-15s to a reboot, export NO_RESET=1:
#     NO_RESET=1 ./launch_nema_bench.sh
#
# The system_watchdog receives the transport and the reset-script path as
# parameters and uses them for auto-recovery (reset_p4.sh $transport when the
# link is DOWN >5s).

# Resolve this script's own directory so the launcher is self-contained: it uses
# the repo's built ros2_ws regardless of the cwd.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
REPO_WS="$REPO_ROOT/projects/test_bench/ros2_ws"

# Central config: common paths (agent ws, reset script) + this bench's network.
source "$REPO_ROOT/config/common/paths.env"
source "$REPO_ROOT/config/test_bench/network.env"
# Export the network values so the shared reset_p4.sh (called here and by the
# watchdog as a child process) targets this bench's P4/agent.
export P4_IPS="$P4_RESET_IPS" P4_UDP_PORT="$P4_RESET_PORT" MAGIC="$RESET_MAGIC"

# 1. Base ROS2 environment (system ROS + external micro-ROS agent workspace)
source /opt/ros/jazzy/setup.bash
source "$MICROROS_WS/install/local_setup.bash"

# 2. Transport selection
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
        echo "[0/3] Configuring CH343P termios (stty -hupcl)..."
        stty -F /dev/ttyACM1 115200 cs8 -cstopb -parenb -crtscts -ixon -ixoff -hupcl raw -echo
        AGENT_CMD="ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM1 -b 115200"
        ;;
    *)
        echo "Invalid option. Exiting."
        exit 1
        ;;
esac

# 3. Reset firmware BEFORE bringing up the agent (skippable with NO_RESET=1)
if [ "${NO_RESET:-0}" = "1" ]; then
    echo "[1/4] Firmware reset SKIP (NO_RESET=1)"
else
    echo "[1/4] Firmware reset ($RESET_SCRIPT $TRANSPORT)..."
    "$RESET_SCRIPT" "$TRANSPORT" || {
        echo "WARNING: reset_p4.sh failed — continuing anyway"
    }
fi

# 4. micro-ROS agent — first clear any previous instance to avoid EADDRINUSE
# (errno 98) when binding :8888/udp or the serial port. Covers: background
# agents (start_agent_bg.sh), previous runs not closed, or processes left
# hanging from an earlier session.
pkill -f 'micro_ros_agent ' 2>/dev/null
rm -f /tmp/agent.pid
sleep 0.3

echo "[2/4] Starting micro-ROS agent ($TRANSPORT)..."
$AGENT_CMD &
AGENT_PID=$!
sleep 0.5

# 5. Project workspace (the repo's own built ros2_ws)
if [ ! -f "$REPO_WS/install/setup.bash" ]; then
    echo "ERROR: workspace not built. Run: (cd \"$REPO_WS\" && colcon build)"
    kill $AGENT_PID 2>/dev/null
    exit 1
fi
source "$REPO_WS/install/setup.bash"

# 6. Project launch (transport + repo reset script propagated to the watchdog
# for self-contained auto-recovery)
echo "[3/4] Launching NEMA bench (transport=$TRANSPORT)..."
ros2 launch nema_bench nema_twin.launch.py \
    transport:=$TRANSPORT \
    reset_script:="$RESET_SCRIPT"

# 7. Cleanup on exit
echo "[4/4] Stopping micro-ROS agent..."
kill $AGENT_PID 2>/dev/null
echo "System shut down."
