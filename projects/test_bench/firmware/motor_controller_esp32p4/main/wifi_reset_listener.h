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
 * External trigger (CLI or the system_watchdog via reset_p4.sh):
 *   echo -n "RESET_NEMA_P4" | nc -u -w1 192.168.4.1 9999
 *
 * In SoftAP mode the P4 IP is fixed at 192.168.4.1 (esp_netif AP default).
 */
void wifi_reset_listener_start(void);
