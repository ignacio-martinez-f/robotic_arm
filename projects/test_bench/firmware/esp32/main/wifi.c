/*
 * wifi.c — WiFi SoftAP via esp-hosted (P4 = AP, arthos-ix = STA cliente).
 *
 * El P4 levanta su propio SoftAP en lugar de asociarse a uno externo.
 * Elimina el XIAO C6 standalone como intermediario: arthos-ix se conecta
 * directo al SSID del P4 → 1 salto de radio en vez de 2.
 *
 * Credenciales y canal vienen de menuconfig (Kconfig.projbuild →
 * CONFIG_ESP_WIFI_SSID / _PASSWORD / _CHANNEL).
 *
 * Subnet por defecto del esp_netif SoftAP: 192.168.4.0/24, AP en .1.
 * El servidor DHCP corre en el host (P4) vía esp_netif y entrega leases
 * a partir de .2. arthos-ix debería tomar .2 (o estática para asegurar
 * que el agente coincida con CONFIG_UROS_AGENT_IP).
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

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data) {
    if (event_base != WIFI_EVENT) return;

    switch (event_id) {
        case WIFI_EVENT_AP_START:
            ESP_LOGI(TAG, "SoftAP arriba — SSID '%s' canal %d",
                     CONFIG_ESP_WIFI_SSID, CONFIG_ESP_WIFI_CHANNEL);
            xEventGroupSetBits(s_wifi_event_group, WIFI_AP_STARTED_BIT);
            break;
        case WIFI_EVENT_AP_STACONNECTED: {
            wifi_event_ap_staconnected_t *e =
                (wifi_event_ap_staconnected_t *)event_data;
            ESP_LOGI(TAG, "STA conectada " MACSTR " (aid=%d)",
                     MAC2STR(e->mac), e->aid);
            break;
        }
        case WIFI_EVENT_AP_STADISCONNECTED: {
            wifi_event_ap_stadisconnected_t *e =
                (wifi_event_ap_stadisconnected_t *)event_data;
            ESP_LOGI(TAG, "STA desconectada " MACSTR " (aid=%d)",
                     MAC2STR(e->mac), e->aid);
            break;
        }
        default:
            break;
    }
}

bool wifi_init_ap(void) {
    /* NVS para parámetros WiFi internos del driver. */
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

    /* Sin power save (igual que la variante STA). Mantiene latencia
       baja para handshake XRCE y keepalives micro-ROS. */
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    /* Esperar AP_START (sincrónico tras esp_wifi_start). 5s de margen. */
    EventBits_t bits = xEventGroupWaitBits(
        s_wifi_event_group, WIFI_AP_STARTED_BIT,
        pdFALSE, pdFALSE, pdMS_TO_TICKS(5000));

    if (!(bits & WIFI_AP_STARTED_BIT)) {
        ESP_LOGE(TAG, "AP_START no llegó tras 5s");
        return false;
    }
    return true;
}
