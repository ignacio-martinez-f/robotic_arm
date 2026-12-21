// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * link.c - the choice of transport at boot, and the marriage to it.
 *
 * WHY
 *   The board has one USB (the CH343 on UART0) and a radio (the ESP32-C6),
 *   and the host may reach it through either. One firmware carries both:
 *   micro-ROS is built with a custom transport (central/micro_ros/
 *   colcon.meta), so the firmware supplies the bytes' way itself and can
 *   pick it at run time.
 *
 * THE PROTOCOL (docs/en/firmware/central.md, "The connection protocol")
 *   1. At boot the agent is looked for on USB for CONFIG_BARC_USB_WINDOW_MS
 *      (10 s): a ping every AGENT_PING_TIMEOUT_MS on UART0.
 *   2. An answer marries the session to USB: no access point is raised.
 *   3. No answer: the access point is raised (config/network.*) and the
 *      session is married to UDP towards the agent's address.
 *   4. The marriage holds until the board resets. A lost session is looked
 *      for again on the same transport only (uros.c's loop never calls
 *      this again).
 *   If the access point cannot start, the board stays on USB, looking for
 *   the agent there: a board with no way to the host is no better.
 */
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

#include <rmw_microros/rmw_microros.h>

#include "barc_network.h"
#include "link.h"
#include "link_transports.h"

#define TAG "link"

/* One ping on UART0: short, so the window is many tries. */
#define AGENT_PING_TIMEOUT_MS 500
#define AGENT_RETRY_MS        100

static link_transport_t s_transport = LINK_NONE;
static char s_describe[64];

/* Pings the agent on UART0 until it answers or `window_us` runs out. Returns
 * whether it answered. */
static bool usb_agent_answers(int64_t window_us)
{
    const int64_t until = esp_timer_get_time() + window_us;
    uint32_t tries = 0;
    while (esp_timer_get_time() < until) {
        tries++;
        if (rmw_uros_ping_agent(AGENT_PING_TIMEOUT_MS, 1) == RMW_RET_OK) {
            ESP_LOGI(TAG, "agent answered on USB (try %lu)", (unsigned long)tries);
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(AGENT_RETRY_MS));
    }
    ESP_LOGI(TAG, "no agent on USB after %lu tries in %d ms", (unsigned long)tries,
             CONFIG_BARC_USB_WINDOW_MS);
    return false;
}

/* Fixes the transport as USB and records its description for the logs. */
static void marry_usb(const char *why)
{
    s_transport = LINK_USB;
    snprintf(s_describe, sizeof(s_describe), "USB, UART0 at %d baud", CONFIG_BARC_USB_BAUD);
    ESP_LOGI(TAG, "married to USB (%s) until the board resets", why);
}

/* The boot-time choice (see THE PROTOCOL): USB if the agent answers within
 * the window, else WiFi, else USB again if WiFi cannot start. Starts the
 * reset listener when WiFi is chosen. */
link_transport_t link_marry(void)
{
    if (s_transport != LINK_NONE) {
        return s_transport;
    }
    if (!link_uart_install()) {
        ESP_LOGE(TAG, "the UART transport was refused; no session can start");
        return LINK_NONE;
    }
    ESP_LOGI(TAG, "looking for the agent on USB for %d ms", CONFIG_BARC_USB_WINDOW_MS);
    if (usb_agent_answers((int64_t)CONFIG_BARC_USB_WINDOW_MS * 1000)) {
        marry_usb("the agent answered");
        return s_transport;
    }

    if (BARC_NETWORK_IS_GENERIC) {
        ESP_LOGW(TAG, "access point '%s' with the GENERIC password of "
                 "config/network.defaults: change it (config/network.local)", BARC_NETWORK_SSID);
    }
    if (!link_softap_start()) {
        ESP_LOGE(TAG, "the access point did not start; staying on USB");
        marry_usb("no WiFi");
        return s_transport;
    }
    if (!link_udp_install()) {
        ESP_LOGE(TAG, "the UDP transport was refused; staying on USB");
        (void)link_uart_install();
        marry_usb("no UDP");
        return s_transport;
    }
    /* Independent of micro-ROS: resets the board even when the session is
     * stuck, as long as the access point is up. */
    reset_listener_start();
    s_transport = LINK_WIFI;
    snprintf(s_describe, sizeof(s_describe), "WiFi, UDP to %s:%s",
             BARC_AGENT_ADDRESS, BARC_AGENT_UDP_PORT);
    ESP_LOGI(TAG, "married to WiFi ('%s') until the board resets", BARC_NETWORK_SSID);
    return s_transport;
}

/* The transport chosen so far. */
link_transport_t link_transport(void)
{
    return s_transport;
}

/* A text for the logs: the transport and where the agent is expected. */
const char *link_describe(void)
{
    return s_transport == LINK_NONE ? "no transport yet" : s_describe;
}
