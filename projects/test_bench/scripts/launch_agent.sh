#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# launch_agent.sh — Starts the micro-ROS agent.
# Asks for the transport mode: Serial S3 (CP210x), Serial P4 (CH343P), or WiFi (UDP).
# Runs only the agent, in the foreground; launch_nema_bench.sh also starts the nodes.

# ---- Environment ----
# External micro-ROS agent workspace path comes from the central config.
source "$(cd "$(dirname "${BASH_SOURCE[0]}")/../config" && pwd)/paths.env"

source /opt/ros/jazzy/setup.bash
source "$MICROROS_WS/install/local_setup.bash"

# ---- Transport selection ----
echo ""
echo "Select the micro-ROS transport:"
echo "  1) Serial USB S3   (/dev/ttyUSB0 @ 921600 — CP210x)"
echo "  2) WiFi UDP        (port 8888)"
echo "  3) Serial USB P4   (/dev/ttyACM1 @ 115200 — CH343P, with stty -hupcl)"
echo ""
read -rp "Option [1/2/3]: " option

# ---- Agent start (the agent runs in the foreground) ----
case "$option" in
    1)
        echo "[micro-ROS Agent] Starting on Serial USB S3 (/dev/ttyUSB0 @ 921600)..."
        ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyUSB0 -b 921600
        ;;
    2)
        echo "[micro-ROS Agent] Starting on WiFi UDP (port 8888)..."
        ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
        ;;
    3)
        # P4 + CH343P: opening the port toggles DTR and resets the P4 in a loop.
        # Pre-applying stty -hupcl prevents the reset and lets the XRCE handshake
        # complete.
        if [ ! -e /dev/ttyACM1 ]; then
            echo "ERROR: /dev/ttyACM1 does not exist. Is the P4 connected?"
            exit 1
        fi
        echo "[micro-ROS Agent] Configuring CH343P termios (stty -hupcl)..."
        stty -F /dev/ttyACM1 115200 cs8 -cstopb -parenb -crtscts -ixon -ixoff -hupcl raw -echo
        echo "[micro-ROS Agent] Starting on Serial USB P4 (/dev/ttyACM1 @ 115200)..."
        ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM1 -b 115200
        ;;
    *)
        echo "Invalid option. Exiting."
        exit 1
        ;;
esac
