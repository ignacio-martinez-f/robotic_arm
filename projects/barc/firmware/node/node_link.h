// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_link.h - the node's side of the link with the central: the boards'
 * own contract (can_protocol.h). Pure logic: the host tests compile it
 * (test/test_node_link.c).
 *
 * The node ACCEPTS the central while its heartbeats arrive with this
 * CAN_PROTOCOL_VERSION, the last one within CAN_LINK_TIMEOUT_MS. The link
 * is UP while the node accepts the central and the central's last
 * heartbeat says it accepts the node. Down, the node puts the tool in its
 * CAN-loss state (each output's on_can_loss) and keeps listening (the
 * hardware layer also re-initialises the MCP2515 while nothing arrives);
 * up again, it says so (CAN_EV_LINK_UP).
 */
#ifndef BARC_NODE_LINK_H
#define BARC_NODE_LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "can_protocol.h"

/* What a pass of node_link_step found. */
typedef enum {
    NODE_LINK_NO_CHANGE,
    NODE_LINK_WENT_UP,
    NODE_LINK_WENT_DOWN,
} node_link_change_t;

/* Start with no central heard; the silence counts from now_ms [ms]. */
void node_link_reset(uint32_t now_ms);

/* A central heartbeat arrived. */
void node_link_heartbeat(const can_heartbeat_t *hb, uint32_t now_ms);

/* Once a pass: the link's state now, and what changed since the last pass. */
node_link_change_t node_link_step(uint32_t now_ms);

/* A heartbeat with this protocol version arrived within the timeout. */
bool node_link_accepts_central(void);
/* The link as the last node_link_step saw it: accepted both ways. */
bool node_link_up(void);
/* The arm's state as the central last said it (false while the link is down). */
bool node_link_armed(void);
/* The central says the arm's stop holds (false while the link is down). */
bool node_link_stop(void);
/* The central says the arm moves (false while the link is down). */
bool node_link_moving(void);
/* Milliseconds since the central was last heard [ms]. */
uint32_t node_link_silence_ms(uint32_t now_ms);

#endif /* BARC_NODE_LINK_H */
