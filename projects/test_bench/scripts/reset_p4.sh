#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# reset_p4.sh — Firmware reset of last resort for the ESP32-P4.
#
# The firmware self-heals the normal cases on its own: it rebuilds its micro-ROS
# session when the agent/ROS 2 nodes restart, and re-creates the session at boot.
# So a reset is NOT part of the normal startup path. It is needed only when the
# P4 is genuinely hung and cannot reconnect by itself:
#   - system_watchdog: invokes it after the link stays DOWN past its grace period
#   - manual: run it by hand to force a reset while debugging
#
# The 'usb' and 'wifi' modes are explicit (no auto-detection); pick the one that
# matches how the P4 is reachable.
#
# Modes:
#   usb     toggle DTR/RTS on /dev/ttyACM0|ACM1 (P4 CH343P) or /dev/ttyUSB0 (S3 CP210x)
#   wifi    UDP magic packet to the P4 candidate IP(s) (port 9999)
#   both    try both (extreme diagnostics/recovery)
#
# WiFi: the P4 can be reachable at two addresses, depending on the firmware
#   - SoftAP firmware (this bench): the P4 IS the AP, fixed IP 192.168.4.1
#   - STA firmware: the P4 is a STA of the XIAO ArmNet, DHCP -> 192.168.4.3
# We fire the magic packet to ALL candidates — only the active firmware receives
# it and resets, the rest is silently dropped (UDP fire-and-forget). This way the
# same script serves both without auto-detection.

set -u

# Generic, reusable firmware-reset utility (each project keeps its own copy).
# Network values are read from the environment if the caller exported them (the
# test-bench launcher does, from projects/test_bench/config/network.env);
# otherwise the defaults below apply.

# CSV list of P4 candidate IPs. Override with: P4_IPS="1.2.3.4" reset_p4.sh wifi
P4_IPS=${P4_IPS:-192.168.4.1,192.168.4.3}

P4_UDP_PORT=${P4_UDP_PORT:-9999}          # UDP port of the firmware's reset listener
MAGIC=${MAGIC:-RESET_NEMA_P4}             # payload the listener compares against
BOOT_WAIT=${BOOT_WAIT:-5}                 # seconds to wait for boot + WiFi + uros
WIFI_RETRIES=${WIFI_RETRIES:-5}           # redundant packets per candidate IP

usage() {
    echo "usage: $0 [usb|wifi|both]" >&2
    exit 1
}

reset_usb() {
    # Auto-pick the port. ACM0 is the usual one; the P4's CH343P can also
    # enumerate as ACM1, depending on the order devices are plugged in.
    # ttyUSB0 = S3 fallback.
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

reset_wifi() {
    # UDP magic packet — the wifi_reset_listener task in the firmware receives it
    # and triggers esp_restart() with a delay. Independent of micro-ROS, so it
    # keeps working even if the XRCE session is hung.
    # We use Python instead of nc because openbsd-netcat with -u/-w1 does not send
    # the payload reliably (it waits for a reply and drops the send).
    # We send N redundant packets with 100ms gaps to each candidate IP: a P4 in a
    # degraded state (uros in a reconnect loop, C6 saturated) may drop UDP; the
    # candidate IPs that are not active fail silently.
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
