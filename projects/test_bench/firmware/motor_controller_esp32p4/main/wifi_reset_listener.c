// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * wifi_reset_listener.c — UDP magic-packet listener for remote reset.
 *
 * See wifi_reset_listener.h for the description and usage.
 */
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"

#include "wifi_reset_listener.h"

#define TAG                  "reset_lis"
#define RESET_LISTENER_PORT  9999   /* UDP port; same value in reset_p4.sh and network.env */
#define MAGIC                "RESET_NEMA_P4"   /* payload prefix that triggers the restart */
#define RECV_BUF_SIZE        64     /* receive buffer [bytes] */
#define RESET_DELAY_MS       200    /* wait before esp_restart [ms] */

/* Listener task: binds a UDP socket on RESET_LISTENER_PORT and waits forever.
 * A datagram that starts with MAGIC restarts the chip after RESET_DELAY_MS;
 * any other datagram is ignored. Ends only if socket() or bind() fails. */
static void reset_listener_task(void *arg) {
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGE(TAG, "socket() fail errno=%d", errno);
        vTaskDelete(NULL);
        return;
    }

    struct sockaddr_in addr = {
        .sin_family      = AF_INET,
        .sin_port        = htons(RESET_LISTENER_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        ESP_LOGE(TAG, "bind(%d) fail errno=%d", RESET_LISTENER_PORT, errno);
        close(sock);
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "listening UDP :%d for '%s'", RESET_LISTENER_PORT, MAGIC);

    char buf[RECV_BUF_SIZE];
    struct sockaddr_in src;
    socklen_t src_len = sizeof(src);

    while (1) {
        int len = recvfrom(sock, buf, sizeof(buf) - 1, 0,
                           (struct sockaddr *)&src, &src_len);
        if (len <= 0) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        buf[len] = '\0';
        if (strncmp(buf, MAGIC, sizeof(MAGIC) - 1) == 0) {
            ESP_LOGW(TAG, "MAGIC received from %s — esp_restart in %d ms",
                     inet_ntoa(src.sin_addr), RESET_DELAY_MS);
            vTaskDelay(pdMS_TO_TICKS(RESET_DELAY_MS));
            esp_restart();  /* does not return */
        } else {
            ESP_LOGD(TAG, "datagram ignored (%d bytes, no magic)", len);
        }
    }
}

/* Creates the listener task. Called once by app_main after wifi_init_ap(). */
void wifi_reset_listener_start(void) {
    xTaskCreate(reset_listener_task, "ResetLis", 4096, NULL, 5, NULL);
}
