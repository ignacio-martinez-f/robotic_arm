// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * reset_listener.c - restarts the chip when a UDP packet with a magic word
 * arrives (WiFi mode).
 *
 * WHAT IT IS
 *   One task with one UDP socket, bound to RESET_PORT on every interface,
 *   that restarts the chip when a packet starting with RESET_MAGIC arrives.
 *   BARC's scripts/reset_p4.sh wifi sends this packet:
 *
 *     echo -n RESET_NEMA_P4 | nc -u -w1 192.168.4.1 9999
 *
 * WHY IT EXISTS
 *   Over WiFi there is no DTR/RTS line to pulse, and a stuck session cannot
 *   carry a reset request. A plain UDP socket on its own task can, and it
 *   does not depend on micro-ROS. It is also how a board married to WiFi is
 *   reset so that the next boot looks for the agent on USB again
 *   (docs/en/firmware/central.md).
 *
 * WHAT IT RECEIVES
 *   UDP datagrams on port RESET_PORT. Anything else than the magic word is
 *   ignored.
 *
 * WHAT IT SENDS
 *   Nothing; it logs the sender and restarts RESET_DELAY_MS later.
 *
 * WHAT IT DOES NOT DO
 *   It does not authenticate the sender: whoever is on the access point can
 *   reset the board. It runs only in WiFi mode (started by link.c once the
 *   access point is up).
 */
#include <errno.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"
#include "lwip/sockets.h"

#include "link_transports.h"

#define TAG "reset_listener"

#define RESET_PORT        9999
#define RESET_MAGIC       "RESET_NEMA_P4"
#define RECV_BUF_SIZE     64
/* Lets the log line leave before the chip goes down. */
#define RESET_DELAY_MS    200
#define TASK_STACK        4096
#define TASK_PRIO         5

/* The task: opens and binds the socket (and ends if it cannot), then waits
 * for datagrams for ever. */
static void reset_listener_task(void *arg)
{
    (void)arg;
    const int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGE(TAG, "socket() failed (errno=%d)", errno);
        vTaskDelete(NULL);
        return;
    }
    const struct sockaddr_in addr = {
        .sin_family      = AF_INET,
        .sin_port        = htons(RESET_PORT),
        .sin_addr.s_addr = htonl(INADDR_ANY),
    };
    if (bind(sock, (const struct sockaddr *)&addr, sizeof(addr)) < 0) {
        ESP_LOGE(TAG, "bind(:%d) failed (errno=%d)", RESET_PORT, errno);
        close(sock);
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "listening on UDP :%d", RESET_PORT);

    char buf[RECV_BUF_SIZE];
    for (;;) {
        struct sockaddr_in src;
        socklen_t src_len = sizeof(src);
        const int len = recvfrom(sock, buf, sizeof(buf) - 1, 0,
                                 (struct sockaddr *)&src, &src_len);
        if (len <= 0) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        buf[len] = '\0';
        if (strncmp(buf, RESET_MAGIC, sizeof(RESET_MAGIC) - 1) == 0) {
            ESP_LOGW(TAG, "reset requested by %s: restarting in %d ms",
                     inet_ntoa(src.sin_addr), RESET_DELAY_MS);
            vTaskDelay(pdMS_TO_TICKS(RESET_DELAY_MS));
            esp_restart();
        }
    }
}

/* Starts the listener task. Once, when the access point is up. */
void reset_listener_start(void)
{
    xTaskCreate(reset_listener_task, "reset_listener", TASK_STACK, NULL, TASK_PRIO, NULL);
}
