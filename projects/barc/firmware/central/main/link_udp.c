// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * link_udp.c - micro-ROS over UDP to the agent (WiFi mode), as a custom
 * transport.
 *
 * WHY
 *   micro-ROS's own UDP transport is chosen when libmicroros is built. One
 *   firmware for both ports needs the custom transport (link.c), so the UDP
 *   socket is written here: datagrams to the agent's address, unframed, one
 *   XRCE message each.
 *
 * WHAT IT OWNS
 *   One UDP socket, connected to BARC_AGENT_ADDRESS:BARC_AGENT_UDP_PORT
 *   (config/network.*), opened when rmw opens the transport and closed when
 *   it closes it.
 */
#include <errno.h>
#include <stdlib.h>
#include <string.h>

#include <rmw_microros/rmw_microros.h>
#include <uxr/client/transport.h>

#include "esp_log.h"
#include "lwip/sockets.h"

#include "barc_network.h"
#include "link_transports.h"

#define TAG "link_wifi"

static int s_sock = -1;

/* Transport open callback: opens one UDP socket connected to the agent's
 * address and port, unless it is already open. */
static bool udp_open(struct uxrCustomTransport *transport)
{
    (void)transport;
    if (s_sock >= 0) {
        return true;
    }
    struct sockaddr_in agent = {
        .sin_family = AF_INET,
        .sin_port   = htons((uint16_t)atoi(BARC_AGENT_UDP_PORT)),
    };
    if (inet_aton(BARC_AGENT_ADDRESS, &agent.sin_addr) == 0) {
        ESP_LOGE(TAG, "bad agent address '%s'", BARC_AGENT_ADDRESS);
        return false;
    }
    const int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGE(TAG, "socket() failed (errno=%d)", errno);
        return false;
    }
    /* connect() on UDP only fixes the peer: send() goes there and recv()
     * takes only what comes from there. */
    if (connect(sock, (const struct sockaddr *)&agent, sizeof(agent)) < 0) {
        ESP_LOGE(TAG, "connect(%s:%s) failed (errno=%d)",
                 BARC_AGENT_ADDRESS, BARC_AGENT_UDP_PORT, errno);
        close(sock);
        return false;
    }
    s_sock = sock;
    return true;
}

/* Transport close callback: closes the socket. */
static bool udp_close(struct uxrCustomTransport *transport)
{
    (void)transport;
    if (s_sock >= 0) {
        close(s_sock);
        s_sock = -1;
    }
    return true;
}

/* Transport write callback: sends one datagram; a failed send counts as a
 * lost datagram, not an error. */
static size_t udp_write(struct uxrCustomTransport *transport,
                        const uint8_t *buf, size_t len, uint8_t *err)
{
    (void)transport;
    const ssize_t n = send(s_sock, buf, len, 0);
    if (n < 0) {
        /* No station yet, or the host left: the datagram is lost, which the
         * reliable streams already cope with. Not an error of the
         * transport. */
        return 0;
    }
    (void)err;
    return (size_t)n;
}

/* Transport read callback: waits up to `timeout_ms` for one datagram from the
 * agent; sets *err only when the wait itself fails. */
static size_t udp_read(struct uxrCustomTransport *transport,
                       uint8_t *buf, size_t len, int timeout_ms, uint8_t *err)
{
    (void)transport;
    fd_set readable;
    FD_ZERO(&readable);
    FD_SET(s_sock, &readable);
    struct timeval tv = {
        .tv_sec  = timeout_ms / 1000,
        .tv_usec = (timeout_ms % 1000) * 1000,
    };
    const int ready = select(s_sock + 1, &readable, NULL, NULL, &tv);
    if (ready < 0) {
        *err = 1;
        return 0;
    }
    if (ready == 0) {
        return 0;
    }
    const ssize_t n = recv(s_sock, buf, len, 0);
    if (n < 0) {
        /* ICMP "port unreachable" from a host with no agent yet comes back
         * as an error on a connected socket: nothing arrived. */
        return 0;
    }
    return (size_t)n;
}

/* Registers the UDP callbacks as micro-ROS's custom transport (unframed). */
bool link_udp_install(void)
{
    const rmw_ret_t rc = rmw_uros_set_custom_transport(
        false, NULL, udp_open, udp_close, udp_write, udp_read);
    if (rc != RMW_RET_OK) {
        ESP_LOGE(TAG, "custom transport rejected (rc=%d)", (int)rc);
        return false;
    }
    ESP_LOGI(TAG, "micro-ROS over UDP to %s:%s", BARC_AGENT_ADDRESS, BARC_AGENT_UDP_PORT);
    return true;
}
