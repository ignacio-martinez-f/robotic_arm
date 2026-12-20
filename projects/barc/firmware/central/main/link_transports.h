// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * link_transports.h - the two micro-ROS custom transports and the access
 * point, as link.c uses them. Internal to the link.
 */
#ifndef BARC_LINK_TRANSPORTS_H
#define BARC_LINK_TRANSPORTS_H

#include <stdbool.h>

/* Make UART0 the session's transport (framed). False if rmw refused it. */
bool link_uart_install(void);

/* Make UDP to the agent the session's transport (unframed). */
bool link_udp_install(void);

/* Raise the access point (NVS, netif, WiFi through the ESP32-C6). False if
 * it did not start. */
bool link_softap_start(void);

/* The UDP reset listener: restarts the chip on a magic datagram, without
 * micro-ROS (reset_listener.c). Once the access point is up. */
void reset_listener_start(void);

#endif /* BARC_LINK_TRANSPORTS_H */
