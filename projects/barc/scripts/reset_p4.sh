#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# reset_p4.sh -- Firmware reset of last resort for the ESP32-P4.
#
#   reset_p4.sh usb | wifi | both
#
# The firmware heals the normal cases on its own: it rebuilds its micro-ROS
# session when the agent or the ROS 2 nodes restart, and creates the session
# again at boot. So a reset is NOT part of the normal start-up path. It is
# needed only when the P4 is genuinely hung and cannot reconnect by itself,
# and it is run by hand: nothing in BARC calls it.
#
# MODES
# The mode is explicit (no auto-detection); pick the one that matches how the
# P4 is reachable.
#   usb     toggle DTR/RTS on /dev/ttyACM0|ACM1 (P4, CH343P) or /dev/ttyUSB0
#           (S3, CP210x)
#   wifi    UDP magic packet to the P4's candidate IPs (port 9999)
#   both    try both (extreme diagnostics or recovery)
#
# WIFI
# The firmware comes in two variants:
#   - firmware_espidf_p4_softap: the P4 IS the AP, fixed IP 192.168.4.1
#   - firmware_espidf_p4_wifi  : the P4 is a STA of the XIAO ArmNet, DHCP
#                                -> 192.168.4.3
# The magic packet goes to ALL candidates: only the active firmware receives
# it and resets, the rest is dropped silently (UDP fire-and-forget). So the
# same script serves both firmwares without auto-detection.
#
# A generic firmware-reset utility; each project keeps its own copy. Network
# values are read from the environment if the caller exported them (the test
# bench's launcher does, from projects/test_bench/config/network.env); otherwise the
# defaults below apply.

set -u

# CSV list of the P4's candidate IPs. Override with: P4_IPS="1.2.3.4" reset_p4.sh wifi
P4_IPS=${P4_IPS:-192.168.4.1,192.168.4.3}

P4_UDP_PORT=${P4_UDP_PORT:-9999}
MAGIC=${MAGIC:-RESET_NEMA_P4}
BOOT_WAIT=${BOOT_WAIT:-5}
WIFI_RETRIES=${WIFI_RETRIES:-5}

usage() {   # usage   -> exits 1
    echo "usage: $0 [usb|wifi|both]" >&2
    exit 1
}


reset_usb() {   # reset_usb   -> 1 if no serial port is enumerated
    # The port is picked by what is enumerated: ACM0 or ACM1 for the P4,
    # depending on the CH343P's enumeration order, and ttyUSB0 for the S3.
    local port=""
    if   [ -e /dev/ttyACM0 ]; then port=/dev/ttyACM0
    elif [ -e /dev/ttyACM1 ]; then port=/dev/ttyACM1
    elif [ -e /dev/ttyUSB0 ]; then port=/dev/ttyUSB0
    fi
    if [ -z "$port" ]; then
        echo "[reset_p4] USB: no port enumerated (ACM0/ACM1/USB0). Skip." >&2
        return 1
    fi
    echo "[reset_p4] USB: DTR/RTS toggle on $port..."
    python3 - <<PY
import serial, time
s = serial.Serial('$port', 115200)
s.setDTR(False); s.setRTS(True);  time.sleep(0.1)
s.setRTS(False); time.sleep(0.05)
s.close()
PY
}


reset_wifi() {   # reset_wifi
    # UDP magic packet: the firmware's wifi_reset_listener task receives it
    # and triggers esp_restart() with a delay. Independent of micro-ROS, so it
    # works even with the XRCE session hung.
    # Python rather than nc: openbsd-netcat with -u/-w1 does not send the
    # payload reliably (it waits for a reply and drops the send).
    # N redundant packets 100 ms apart to each candidate IP: a P4 in a
    # degraded state (uros in a reconnect loop, the WiFi coprocessor
    # saturated) may drop UDP; the candidate IPs that are not active fail
    # silently.
    echo "[reset_p4] WiFi: $WIFI_RETRIES magic packets to {$P4_IPS}:$P4_UDP_PORT..."
    python3 - <<PY
import socket, time
ips = [ip.strip() for ip in "$P4_IPS".split(',') if ip.strip()]
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
for _ in range($WIFI_RETRIES):
    for ip in ips:
        try:
            s.sendto(b'$MAGIC', (ip, $P4_UDP_PORT))
        except OSError:
            pass
    time.sleep(0.1)
PY
}

case "${1:-}" in
    usb)   reset_usb || exit $? ;;
    wifi)  reset_wifi          ;;
    both)  reset_usb || true ; sleep 0.2 ; reset_wifi ;;
    *)     usage ;;
esac

echo "[reset_p4] waiting $BOOT_WAIT s for boot + WiFi + uros..."
sleep "$BOOT_WAIT"
echo "[reset_p4] done."
