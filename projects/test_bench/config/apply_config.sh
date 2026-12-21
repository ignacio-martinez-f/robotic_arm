#!/bin/bash
# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

# apply_config.sh — Push projects/test_bench/config/network.env values into the firmware build config.
#
# The ESP32-P4 firmware reads its SoftAP/agent settings from sdkconfig (compile
# time), so they cannot be sourced at runtime. This script makes projects/test_bench/config/network.env
# the single source of truth: run it after editing network.env to sync the
# relevant CONFIG_* lines into the firmware's sdkconfig and sdkconfig.defaults,
# and the `default` of the two SoftAP symbols into main/Kconfig.projbuild.
# Idempotent — only the managed lines are rewritten.
set -euo pipefail

CONFIG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$CONFIG_DIR/network.env"
FW="$CONFIG_DIR/../firmware/motor_controller_esp32p4"

# ---- Helpers ----
# Rewrites the value of an existing `key=` line; a missing key is left alone.
set_kv() {  # file key value quote
    local file="$1" key="$2" val="$3" q="$4"
    [ -f "$file" ] || return 0
    if grep -qE "^${key}=" "$file"; then
        sed -i -E "s|^${key}=.*|${key}=${q}${val}${q}|" "$file"
    fi
}

# Kconfig.projbuild carries the SAME values as `default`, so it must be synced
# too: otherwise the SSID and password would stay there, under version control,
# while the other files hold the placeholders. Here the key does not
# start the line; it sits inside the `config <NAME>` block, on an indented
# `default "..."` line, so set_kv does not apply.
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

# ---- Sync ----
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
