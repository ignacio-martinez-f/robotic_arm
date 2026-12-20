// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#pragma once

#include <stdbool.h>

/* Bring up a SoftAP using the SSID/password/channel from menuconfig
 * (CONFIG_ESP_WIFI_SSID / CONFIG_ESP_WIFI_PASSWORD / CONFIG_ESP_WIFI_CHANNEL).
 * Blocks until WIFI_EVENT_AP_START (typically <500 ms) with a 5 s timeout.
 * Returns true if the AP started, false on timeout.
 *
 * The P4 sits at 192.168.4.1 (esp_netif AP default). The DHCP server hands
 * out leases starting at .2. */
bool wifi_init_ap(void);
