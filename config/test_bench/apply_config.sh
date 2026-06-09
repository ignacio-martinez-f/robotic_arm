#!/bin/bash
# apply_config.sh — Push config/test_bench/network.env values into the firmware build config.
#
# The ESP32-P4 firmware reads its SoftAP/agent settings from sdkconfig (compile
# time), so they cannot be sourced at runtime. This script makes config/test_bench/network.env
# the single source of truth: run it after editing network.env to sync the
# relevant CONFIG_* lines into the firmware's sdkconfig and sdkconfig.defaults.
# Idempotent — only the managed lines are rewritten.
set -euo pipefail

CONFIG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$CONFIG_DIR/network.env"
FW="$CONFIG_DIR/../../projects/test_bench/firmware/motor_controller_esp32p4"

set_kv() {  # file key value quote
    local file="$1" key="$2" val="$3" q="$4"
    [ -f "$file" ] || return 0
    if grep -qE "^${key}=" "$file"; then
        sed -i -E "s|^${key}=.*|${key}=${q}${val}${q}|" "$file"
    fi
}

for f in "$FW/sdkconfig" "$FW/sdkconfig.defaults"; do
    [ -f "$f" ] || continue
    set_kv "$f" CONFIG_ESP_WIFI_SSID     "$SOFTAP_SSID"     '"'
    set_kv "$f" CONFIG_ESP_WIFI_PASSWORD "$SOFTAP_PASSWORD" '"'
    set_kv "$f" CONFIG_ESP_WIFI_CHANNEL  "$SOFTAP_CHANNEL"  ''
    set_kv "$f" CONFIG_UROS_AGENT_IP     "$AGENT_IP"        '"'
    set_kv "$f" CONFIG_UROS_AGENT_PORT   "$AGENT_PORT"      '"'
    echo "synced $(basename "$f")"
done
echo "Firmware network config synced from config/test_bench/network.env."
