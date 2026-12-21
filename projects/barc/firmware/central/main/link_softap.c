// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * link_softap.c - WiFi mode: the board is the access point. The network
 * (name, password, channel, agent address) comes from config/network.*
 * through barc_network.h.
 *
 * WHY
 *   The host joins the arm's own network instead of both sitting on a third
 *   one: one radio hop, and no discovery, because the addresses are fixed.
 *   The board is 192.168.4.1 and its DHCP server leases from .2, so the
 *   first host that joins is the agent (BARC_AGENT_ADDRESS, BARC's
 *   AGENT_ADDRESS in config/link.env).
 *
 * WHAT IT OWNS
 *   NVS (the WiFi driver keeps calibration there), the default event loop,
 *   the AP netif and the WiFi driver (esp_wifi_remote over esp_hosted to the
 *   on-board ESP32-C6). Raised only when the boot chose WiFi (link.c).
 *
 * WHAT IT DOES NOT DO
 *   No station mode, no reconnection logic: the AP stays up for as long as
 *   the chip runs, and the micro-ROS session retries on its own.
 */
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

#include "barc_network.h"
#include "link_transports.h"

#define TAG "link_wifi"

#define AP_STARTED_BIT      BIT0
/* AP_START arrives well under a second after esp_wifi_start(). */
#define AP_START_TIMEOUT_MS 5000
/* A handful of stations is plenty: the host, maybe a phone to look. */
#define AP_MAX_STATIONS     4

static EventGroupHandle_t s_events;

/* WiFi event handler: logs the access point's start and the stations that
 * join and leave, and signals the start to link_softap_start. */
static void on_wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    switch (id) {
    case WIFI_EVENT_AP_START:
        ESP_LOGI(TAG, "access point '%s' up on channel %d",
                 BARC_NETWORK_SSID, BARC_NETWORK_CHANNEL);
        xEventGroupSetBits(s_events, AP_STARTED_BIT);
        break;
    case WIFI_EVENT_AP_STACONNECTED: {
        const wifi_event_ap_staconnected_t *e = data;
        ESP_LOGI(TAG, "station " MACSTR " joined (aid=%d)", MAC2STR(e->mac), e->aid);
        break;
    }
    case WIFI_EVENT_AP_STADISCONNECTED: {
        const wifi_event_ap_stadisconnected_t *e = data;
        ESP_LOGI(TAG, "station " MACSTR " left (aid=%d)", MAC2STR(e->mac), e->aid);
        break;
    }
    default:
        break;
    }
}

/* Brings the access point up: NVS, netif, event loop, the WiFi driver and the
 * AP configuration (WPA2, or open if the password is empty), then waits for
 * AP_START. Returns false, after logging why, at the first step that fails. */
bool link_softap_start(void)
{
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        if (nvs_flash_erase() != ESP_OK) {
            return false;
        }
        r = nvs_flash_init();
    }
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "NVS init failed (%s)", esp_err_to_name(r));
        return false;
    }

    s_events = xEventGroupCreate();
    if (esp_netif_init() != ESP_OK || esp_event_loop_create_default() != ESP_OK) {
        ESP_LOGE(TAG, "netif or event loop failed");
        return false;
    }
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&init) != ESP_OK ||
        esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                            &on_wifi_event, NULL, NULL) != ESP_OK) {
        ESP_LOGE(TAG, "WiFi init failed (is the ESP32-C6 answering?)");
        return false;
    }

    wifi_config_t cfg = {0};
    strncpy((char *)cfg.ap.ssid, BARC_NETWORK_SSID, sizeof(cfg.ap.ssid) - 1);
    strncpy((char *)cfg.ap.password, BARC_NETWORK_PASSWORD, sizeof(cfg.ap.password) - 1);
    cfg.ap.ssid_len         = strlen(BARC_NETWORK_SSID);
    cfg.ap.channel          = BARC_NETWORK_CHANNEL;
    cfg.ap.max_connection   = AP_MAX_STATIONS;
    cfg.ap.authmode         = strlen(BARC_NETWORK_PASSWORD) == 0
                              ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;
    cfg.ap.pmf_cfg.required = false;

    if (esp_wifi_set_mode(WIFI_MODE_AP) != ESP_OK ||
        esp_wifi_set_config(WIFI_IF_AP, &cfg) != ESP_OK ||
        esp_wifi_start() != ESP_OK) {
        ESP_LOGE(TAG, "the access point could not be configured");
        return false;
    }
    /* No power save: keeps the XRCE round trips short. */
    (void)esp_wifi_set_ps(WIFI_PS_NONE);

    const EventBits_t bits = xEventGroupWaitBits(
        s_events, AP_STARTED_BIT, pdFALSE, pdFALSE, pdMS_TO_TICKS(AP_START_TIMEOUT_MS));
    if (!(bits & AP_STARTED_BIT)) {
        ESP_LOGE(TAG, "access point did not start within %d ms", AP_START_TIMEOUT_MS);
        return false;
    }
    return true;
}
