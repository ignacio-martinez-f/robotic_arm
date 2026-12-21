#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# gamepad.sh -- The pad, switched on and off while the rest of BARC runs.
#
# USAGE
#   gamepad.sh start | stop | status
#   The pad is a peripheral like the interface: the system works with none,
#   and it is wanted on some days and not on others. So it is not chosen when
#   BARC starts but switched from the interface's Utilities menu ("Pad"), or from
#   a terminal with `barc_cmd.sh pad on|off`, both of which run this script.
#
# WHAT IT STARTS AND STOPS
#   start launches gamepad_driver with its joy_node (PAD_COMMAND in
#   nodes_common.sh); stop brings both down (stop_pad); status says on or off
#   and whether a pad is plugged in. It touches nothing else of the system.
#
# SWITCHING IT OFF IS NOT AN ALARM
#   To system_watchdog the pad is an ON-DEMAND node (on_demand_nodes, passed by
#   launch_barc.sh): never having started is not missing, and a stop is
#   announced BEFORE killing, through
#   /system_watchdog/expect_stop/gamepad_driver, so its silence is forgotten
#   instead of reported. A pad that dies on its own gets no such notice and is
#   reported as a NOTICE, which blocks nothing.
#
# NO PAD PLUGGED IN IS NOT A REFUSAL
#   joy_node waits for a device and takes it when it appears, so the driver
#   starts all the same; this script says there is none, and writes the line
#   in the nodes' log, where whoever wonders why the pad does nothing will
#   look.
#
# EXIT CODES
#   0  done: started, stopped, or already so
#   1  it did not start, or did not stop
#   2  bad argument

# ---- Paths and arguments ----
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
WS="$REPO_ROOT/projects/barc/ros2_ws"

usage() {   # usage   -> prints how it is called
    echo "usage: $(basename "$0") start | stop | status"
}

[ $# -eq 1 ] || { usage; exit 2; }
case "$1" in
    start|stop|status) ;;
    -h|--help) usage; exit 0 ;;
    *) usage; exit 2 ;;
esac

# ---- Environment ----
# ROS's setup.bash files read unset variables, so `set -u` would kill them on
# their first line. It is loosened for that alone and tightened again.
set +u
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
set -u

source "$SCRIPT_DIR/nodes_common.sh"

# ---- Commands ----
# A pad by USB or Bluetooth shows up as a joystick device. None is not an
# error (see the header), only something to say.
has_device() {   # has_device   -> 0 if a joystick device exists
    compgen -G "/dev/input/js*" >/dev/null
}

case "$1" in
status)
    if is_up gamepad_driver; then
        echo "pad: on"
    else
        echo "pad: off"
    fi
    has_device || echo "   no pad plugged in (no /dev/input/js*)"
    exit 0 ;;

start)
    if is_up gamepad_driver; then
        echo "the pad is already on"
        exit 0
    fi
    # A driver that died leaves its launch and joy_node behind; another pad
    # on top would be a second joy_node on /joy. What is left goes first.
    pad_present && stop_pad
    if ! has_device; then
        echo "no pad plugged in (no /dev/input/js*): the driver starts and takes one when it appears"
        echo "== gamepad.sh $(date -Iseconds): no pad plugged in (no /dev/input/js*); the driver starts and waits for one" >> "$LOG_NODES"
    fi
    # Detached from whoever asked, like every node (start_node): the
    # interface that runs this must be able to close without taking the pad
    # with it. Three seconds, the launcher's margin for it.
    start_node gamepad_driver 3 "$LOG_NODES" -- "${PAD_COMMAND[@]}"
    if is_up gamepad_driver; then
        echo "pad on"
        exit 0
    fi
    echo "the pad did NOT start (see $LOG_NODES)"
    exit 1 ;;

stop)
    # The notice first, then the kill: the other way round, the watchdog
    # could see the silence before it knows it was asked for. Sent also when
    # the driver is already gone: a pad that died on its own is listed as a
    # NOTICE, and switching it off is the operator saying it is not wanted,
    # so the watchdog forgets it. Without a watchdog the call fails and
    # nothing is lost: there is nobody to alarm.
    timeout 10 ros2 service call /system_watchdog/expect_stop/gamepad_driver std_srvs/srv/Trigger {} >/dev/null 2>&1 || true
    if ! pad_present; then
        echo "the pad is already off"
        exit 0
    fi
    # The driver and its own joy_node (stop_pad, nodes_common.sh).
    if ! stop_pad; then
        echo "the pad did NOT stop"
        exit 1
    fi
    echo "pad off"
    exit 0 ;;
esac
