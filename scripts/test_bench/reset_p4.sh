#!/bin/bash
# reset_p4.sh — Single point of reset for the P4 firmware.
#
# Authorized callers:
#   1. launch_nema_v2.sh   — reset at system boot, transport per the menu
#   2. system_watchdog     — auto-recovery when it detects link DOWN >5s
#
# The user should NOT invoke this script manually — reconnection attempts are
# automated. The 'usb' and 'wifi' modes are explicit (no auto-detection) because
# the active mode is set by the launcher according to the operator's choice.
#
# Modes:
#   usb     toggle DTR/RTS on /dev/ttyACM0|ACM1 (P4 CH343P) or /dev/ttyUSB0 (S3 CP210x)
#   wifi    UDP magic packet to the P4 candidate IP(s) (port 9999)
#   both    try both (extreme diagnostics/recovery)
#
# WiFi: the firmware has two possible variants
#   - firmware_espidf_p4_softap: the P4 IS the AP, fixed IP 192.168.4.1
#   - firmware_espidf_p4_wifi  : the P4 is a STA of the XIAO BrazoNet, DHCP -> 192.168.4.3
# We fire the magic packet to ALL candidates — only the active firmware receives
# it and resets, the rest is silently dropped (UDP fire-and-forget). This way the
# same script serves both firmwares without auto-detection.

set -u

# Network values come from the central config; an explicit env var still wins,
# then config/network.env, then a hard-coded fallback.
CONFIG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../config" && pwd)"
[ -f "$CONFIG_DIR/network.env" ] && source "$CONFIG_DIR/network.env"

# CSV list of P4 candidate IPs. Override with: P4_IPS="1.2.3.4" reset_p4.sh wifi
P4_IPS=${P4_IPS:-${P4_RESET_IPS:-192.168.4.1,192.168.4.3}}
# Back-compat: if someone still sets P4_IP (singular), it is prepended to the list.
if [ -n "${P4_IP:-}" ]; then
    P4_IPS="$P4_IP,$P4_IPS"
fi

P4_UDP_PORT=${P4_UDP_PORT:-${P4_RESET_PORT:-9999}}
MAGIC=${MAGIC:-${RESET_MAGIC:-RESET_NEMA_P4}}
BOOT_WAIT=${BOOT_WAIT:-5}
WIFI_RETRIES=${WIFI_RETRIES:-5}

usage() {
    echo "usage: $0 [usb|wifi|both]" >&2
    exit 1
}

reset_usb() {
    # Auto-pick the port. ACM0 is the common one; ACM1 was used before
    # (depends on the CH343P enumeration order). ttyUSB0 = S3 fallback.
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
