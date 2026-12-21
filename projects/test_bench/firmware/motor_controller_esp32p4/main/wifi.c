// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * wifi.c — WiFi SoftAP via esp-hosted (P4 = AP, host = STA client).
 *
 * The P4 runs its own SoftAP; the host (arthos-ix) connects to it as a STA,
 * so there is a single radio hop to the controller.
 *
 * Credentials and channel come from menuconfig (Kconfig.projbuild →
 * CONFIG_ESP_WIFI_SSID / _PASSWORD / _CHANNEL).
 *
 * SoftAP default subnet: 192.168.4.0/24, AP at .1. The DHCP server runs on the
 * P4 (esp_netif) and hands out leases starting at .2. The host should take .2
 * (or a static address so the agent matches CONFIG_UROS_AGENT_IP).
 */
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "nvs_flash.h"
#include "esp_netif.h"

#include "wifi.h"

static const char *TAG = "wifi_ap";

static EventGroupHandle_t s_wifi_event_group;
#define WIFI_AP_STARTED_BIT BIT0

/* WiFi event callback: logs station join/leave and sets WIFI_AP_STARTED_BIT
 * when the SoftAP is up. Registered by wifi_init_ap for every WIFI_EVENT. */
static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data) {
    if (event_base != WIFI_EVENT) return;

    switch (event_id) {
        case WIFI_EVENT_AP_START:
            ESP_LOGI(TAG, "SoftAP up — SSID '%s' channel %d",
                     CONFIG_ESP_WIFI_SSID, CONFIG_ESP_WIFI_CHANNEL);
            xEventGroupSetBits(s_wifi_event_group, WIFI_AP_STARTED_BIT);
            break;
        case WIFI_EVENT_AP_STACONNECTED: {
            wifi_event_ap_staconnected_t *e =
                (wifi_event_ap_staconnected_t *)event_data;
            ESP_LOGI(TAG, "STA connected " MACSTR " (aid=%d)",
                     MAC2STR(e->mac), e->aid);
            break;
        }
        case WIFI_EVENT_AP_STADISCONNECTED: {
            wifi_event_ap_stadisconnected_t *e =
                (wifi_event_ap_stadisconnected_t *)event_data;
            ESP_LOGI(TAG, "STA disconnected " MACSTR " (aid=%d)",
                     MAC2STR(e->mac), e->aid);
            break;
        }
        default:
            break;
    }
}

bool wifi_init_ap(void) {
    /* NVS for the WiFi driver's internal parameters. */
    esp_err_t r = nvs_flash_init();
    if (r == ESP_ERR_NVS_NO_FREE_PAGES || r == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        r = nvs_flash_init();
    }
    ESP_ERROR_CHECK(r);

    s_wifi_event_group = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = {0};
    strncpy((char *)wifi_config.ap.ssid,     CONFIG_ESP_WIFI_SSID,
            sizeof(wifi_config.ap.ssid) - 1);
    strncpy((char *)wifi_config.ap.password, CONFIG_ESP_WIFI_PASSWORD,
            sizeof(wifi_config.ap.password) - 1);
    wifi_config.ap.ssid_len       = strlen(CONFIG_ESP_WIFI_SSID);
    wifi_config.ap.channel        = CONFIG_ESP_WIFI_CHANNEL;
    wifi_config.ap.max_connection = 4;
    wifi_config.ap.authmode       = (strlen(CONFIG_ESP_WIFI_PASSWORD) == 0)
                                    ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;
    wifi_config.ap.pmf_cfg.required = false;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());

    /* No power save: keeps latency low for the XRCE handshake and the
       micro-ROS keepalives. */
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    /* Wait for AP_START (synchronous after esp_wifi_start). 5 s margin. */
    EventBits_t bits = xEventGroupWaitBits(
        s_wifi_event_group, WIFI_AP_STARTED_BIT,
        pdFALSE, pdFALSE, pdMS_TO_TICKS(5000));

    if (!(bits & WIFI_AP_STARTED_BIT)) {
        ESP_LOGE(TAG, "AP_START did not arrive after 5 s");
        return false;
    }
    return true;
}
