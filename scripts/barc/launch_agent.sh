#!/bin/bash
# launch_agent.sh -- Starts the micro-ROS agent in the foreground, asking for
# the transport.
#
# The agent is what stands behind the USB and WiFi ports: the bridge between
# the arm's firmware (XRCE-DDS) and ROS 2. It is interactive on purpose, so
# it is run by hand in a terminal of its own; nothing in BARC starts it. For
# an agent that outlives an ssh session, start_agent_bg.sh.
#
# TRANSPORTS
#   1  Serial USB S3   /dev/ttyUSB0 @ 921600 (CP210x)
#   2  WiFi UDP        port 8888
#   3  Serial USB P4   /dev/ttyACM1 @ 115200 (CH343P, with stty -hupcl)
#
# The agent's workspace is external (MICROROS_WS in config/barc/paths.env).

set -u

source "$(cd "$(dirname "${BASH_SOURCE[0]}")/../../config/barc" && pwd)/paths.env"

# ROS's setup.bash files read unset variables, so `set -u` would kill them on
# their first line. It is loosened for that alone and tightened again.
set +u
source /opt/ros/jazzy/setup.bash
source "$MICROROS_WS/install/local_setup.bash"
set -u

echo ""
echo "Select the micro-ROS transport:"
echo "  1) Serial USB S3   (/dev/ttyUSB0 @ 921600, CP210x)"
echo "  2) WiFi UDP        (port 8888)"
echo "  3) Serial USB P4   (/dev/ttyACM1 @ 115200, CH343P, with stty -hupcl)"
echo ""
read -rp "Option [1/2/3]: " option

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
        # P4 + CH343P: opening the port toggles DTR and resets the P4 in a
        # loop. Applying stty -hupcl first prevents the reset and lets the
        # XRCE handshake complete.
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
