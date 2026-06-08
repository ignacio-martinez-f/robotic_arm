#pragma once

#include <stdbool.h>

/* Levanta un SoftAP con SSID/password/canal de menuconfig
 * (CONFIG_ESP_WIFI_SSID / CONFIG_ESP_WIFI_PASSWORD / CONFIG_ESP_WIFI_CHANNEL).
 * Bloquea hasta WIFI_EVENT_AP_START (típicamente <500 ms) con timeout de 5 s.
 * Devuelve true si el AP arrancó, false en timeout.
 *
 * El P4 queda en 192.168.4.1 (default esp_netif AP). El servidor DHCP
 * entrega leases a partir de .2. */
bool wifi_init_ap(void);
