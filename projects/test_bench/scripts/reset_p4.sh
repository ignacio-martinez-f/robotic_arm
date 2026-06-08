#!/bin/bash
# reset_p4.sh — Punto único de reset del firmware del P4.
#
# Invocadores autorizados:
#   1. lanzar_nema_v2.sh   — reset al boot del sistema, transporte según menú
#   2. system_watchdog     — auto-recovery cuando detecta link DOWN >5s
#
# El usuario NO debería invocar este script manualmente — los intentos de
# reconexión están automatizados. Los modos 'usb' y 'wifi' son explícitos
# (no hay auto-detección) porque el modo activo lo establece el launcher
# según la elección del operario.
#
# Modos:
#   usb     toggle DTR/RTS sobre /dev/ttyACM0|ACM1 (P4 CH343P) o /dev/ttyUSB0 (S3 CP210x)
#   wifi    UDP magic packet a la(s) IP(s) candidata(s) del P4 (puerto 9999)
#   both    intenta ambos (diagnóstico/recovery extremo)
#
# WiFi: el firmware tiene dos variantes posibles
#   - firmware_espidf_p4_softap: el P4 ES el AP, IP fija 192.168.4.1
#   - firmware_espidf_p4_wifi  : el P4 es STA del XIAO BrazoNet, DHCP -> 192.168.4.3
# Disparamos el magic a TODAS las candidatas — solo el firmware activo lo
# recibe y resetea, el resto se descarta silenciosamente (UDP fire-and-forget).
# Así el mismo script sirve para los dos firmwares sin auto-detección.

set -u

# Lista CSV de IPs candidatas del P4. Override con: P4_IPS="1.2.3.4" reset_p4.sh wifi
P4_IPS=${P4_IPS:-192.168.4.1,192.168.4.3}
# Retrocompat: si alguien aún setea P4_IP (singular), se antepone a la lista.
if [ -n "${P4_IP:-}" ]; then
    P4_IPS="$P4_IP,$P4_IPS"
fi

P4_UDP_PORT=${P4_UDP_PORT:-9999}
MAGIC=${MAGIC:-RESET_NEMA_P4}
BOOT_WAIT=${BOOT_WAIT:-5}
WIFI_RETRIES=${WIFI_RETRIES:-5}

usage() {
    echo "uso: $0 [usb|wifi|both]" >&2
    exit 1
}

reset_usb() {
    # Auto-pick del puerto. ACM0 es lo común post-2026-05; ACM1 lo era antes
    # (depende del orden de enumeración del CH343P). ttyUSB0 = fallback S3.
    local port=""
    if   [ -e /dev/ttyACM0 ]; then port=/dev/ttyACM0
    elif [ -e /dev/ttyACM1 ]; then port=/dev/ttyACM1
    elif [ -e /dev/ttyUSB0 ]; then port=/dev/ttyUSB0
    fi
    if [ -z "$port" ]; then
        echo "[reset_p4] USB: ningún puerto enumerado (ACM0/ACM1/USB0). Skip." >&2
        return 1
    fi
    echo "[reset_p4] USB: DTR/RTS toggle sobre $port..."
    python3 - <<PY
import serial, time
s = serial.Serial('$port', 115200)
s.setDTR(False); s.setRTS(True);  time.sleep(0.1)
s.setRTS(False); time.sleep(0.05)
s.close()
PY
}

reset_wifi() {
    # Magic packet UDP — la task wifi_reset_listener en el firmware lo recibe
    # y dispara esp_restart() con delay. Independiente de micro-ROS, sigue
    # funcionando aunque la sesión XRCE esté colgada.
    # Usamos Python en vez de nc porque openbsd-netcat con -u/-w1 no envía
    # el payload de forma confiable (queda esperando reply y descarta el envío).
    # Enviamos N paquetes redundantes con gaps de 100ms a cada IP candidata:
    # el P4 en estado degradado (uros en reconnect loop, C6 saturado) puede
    # dropear UDP; las IPs candidatas que no estén activas fallan silenciosas.
    echo "[reset_p4] WiFi: $WIFI_RETRIES magic packets a {$P4_IPS}:$P4_UDP_PORT..."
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

echo "[reset_p4] esperando $BOOT_WAIT s para boot + WiFi + uros..."
sleep "$BOOT_WAIT"
echo "[reset_p4] done."
