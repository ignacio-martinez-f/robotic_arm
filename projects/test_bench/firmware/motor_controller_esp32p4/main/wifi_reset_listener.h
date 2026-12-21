// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#pragma once

/* UDP magic-packet listener for remote firmware reset.
 *
 * Starts a FreeRTOS task, independent of micro-ROS, that listens on UDP
 * RESET_LISTENER_PORT. If it receives a datagram whose payload starts with
 * MAGIC ("RESET_NEMA_P4"), it calls esp_restart() after a 200 ms delay.
 *
 * Independence: it does not depend on the XRCE agent or the micro-ROS session.
 * It keeps working even if uros is in a reconnect loop or lost the agent — the
 * only requirement is that WiFi + lwIP are up.
 *
 * Call wifi_reset_listener_start() in app_main AFTER wifi_init_ap()
 * (once the SoftAP is active).
 *
 * External trigger: `scripts/reset_p4.sh wifi`, run by hand or by the
 * system_watchdog. It sends the magic datagram from Python, because
 * openbsd-netcat with -u -w1 does not send the payload reliably.
 *
 * The P4 is the SoftAP, so its IP is fixed at 192.168.4.1 (esp_netif AP
 * default). The port and the magic string are the same in reset_p4.sh and in
 * config/network.env.
 */
void wifi_reset_listener_start(void);
