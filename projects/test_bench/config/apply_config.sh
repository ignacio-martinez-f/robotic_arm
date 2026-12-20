#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# apply_config.sh — Push projects/test_bench/config/network.env values into the firmware build config.
#
# The ESP32-P4 firmware reads its SoftAP/agent settings from sdkconfig (compile
# time), so they cannot be sourced at runtime. This script makes projects/test_bench/config/network.env
# the single source of truth: run it after editing network.env to sync the
# relevant CONFIG_* lines into the firmware's sdkconfig and sdkconfig.defaults.
# Idempotent — only the managed lines are rewritten.
set -euo pipefail

CONFIG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$CONFIG_DIR/network.env"
FW="$CONFIG_DIR/../firmware/motor_controller_esp32p4"

set_kv() {  # file key value quote
    local file="$1" key="$2" val="$3" q="$4"
    [ -f "$file" ] || return 0
    if grep -qE "^${key}=" "$file"; then
        sed -i -E "s|^${key}=.*|${key}=${q}${val}${q}|" "$file"
    fi
}

# El Kconfig lleva los MISMOS valores como `default`, y no se sincronizaba: al
# seguir el procedimiento de config/README.md al pie de la letra, la contrasena
# se quedaba ahi, versionada, con los otros tres ficheros ya en marcadores. Un
# hueco asi es peor que no tener el procedimiento, porque se cree cumplido.
# Aqui la clave no encabeza la linea -- va dentro del bloque `config <NOMBRE>`,
# en una linea `default "..."` sangrada -- asi que no vale set_kv.
set_kconfig_default() {  # file config_name value quote
    local file="$1" nombre="$2" val="$3" q="$4"
    [ -f "$file" ] || return 0
    awk -v n="$nombre" -v v="$val" -v q="$q" '
        $0 ~ "^config[ 	]+" n "[ 	]*$" { dentro = 1; print; next }
        dentro && /^config[ 	]/          { dentro = 0 }
        dentro && /^[ 	]*default[ 	]/  { sub(/default.*/, "default " q v q); dentro = 0 }
        { print }
    ' "$file" > "$file.tmp" && mv "$file.tmp" "$file"
}

set_kconfig_default "$FW/main/Kconfig.projbuild" ESP_WIFI_SSID     "$SOFTAP_SSID"     '"'
set_kconfig_default "$FW/main/Kconfig.projbuild" ESP_WIFI_PASSWORD "$SOFTAP_PASSWORD" '"'
echo "synced Kconfig.projbuild"

for f in "$FW/sdkconfig" "$FW/sdkconfig.defaults"; do
    [ -f "$f" ] || continue
    set_kv "$f" CONFIG_ESP_WIFI_SSID     "$SOFTAP_SSID"     '"'
    set_kv "$f" CONFIG_ESP_WIFI_PASSWORD "$SOFTAP_PASSWORD" '"'
    set_kv "$f" CONFIG_ESP_WIFI_CHANNEL  "$SOFTAP_CHANNEL"  ''
    set_kv "$f" CONFIG_UROS_AGENT_IP     "$AGENT_IP"        '"'
    set_kv "$f" CONFIG_UROS_AGENT_PORT   "$AGENT_PORT"      '"'
    echo "synced $(basename "$f")"
done
echo "Firmware network config synced from projects/test_bench/config/network.env."
