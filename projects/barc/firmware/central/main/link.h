// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * link.h - how the micro-ROS session reaches the agent: USB or WiFi, chosen
 * once at boot and kept until the board resets (docs/en/firmware/central.md,
 * "The connection protocol").
 */
#ifndef BARC_LINK_H
#define BARC_LINK_H

/* The transport the session runs on. */
typedef enum {
    LINK_NONE = 0,  /* not chosen yet */
    LINK_USB,       /* XRCE framed on UART0, the CH343 to the host */
    LINK_WIFI,      /* XRCE over UDP, the board's own access point */
} link_transport_t;

/* Choose the transport and marry the session to it. Looks for the agent on
 * USB for CONFIG_BARC_USB_WINDOW_MS; if nobody answers, raises the access
 * point and moves to UDP. Blocks until chosen (the USB window, or the
 * window plus the access point's start). Once, at boot, before any session. */
link_transport_t link_marry(void);

/* The transport chosen (LINK_NONE before link_marry). */
link_transport_t link_transport(void);

/* Where the agent is expected, for log lines. */
const char *link_describe(void);

#endif /* BARC_LINK_H */
