// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_link.h - the node's side of the link with the central: the boards'
 * own contract (can_protocol.h; the owner, 2026-11-30). Pure logic: the
 * host tests compile it (test/test_node_link.c).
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

typedef enum {
    NODE_LINK_NO_CHANGE,
    NODE_LINK_WENT_UP,
    NODE_LINK_WENT_DOWN,
} node_link_change_t;

void node_link_reset(uint32_t now_ms);

/* A central heartbeat arrived. */
void node_link_heartbeat(const can_heartbeat_t *hb, uint32_t now_ms);

/* Once a pass: the link's state now, and what changed since the last pass. */
node_link_change_t node_link_step(uint32_t now_ms);

bool node_link_accepts_central(void);
bool node_link_up(void);
/* The arm's state as the central last said it (false while the link is down). */
bool node_link_armed(void);
bool node_link_stop(void);
bool node_link_moving(void);    /* the central says the arm moves */
/* Milliseconds since the central was last heard. */
uint32_t node_link_silence_ms(uint32_t now_ms);

#endif /* BARC_NODE_LINK_H */
