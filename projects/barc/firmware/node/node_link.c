// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_link.c - the node's side of the link (node_link.h).
 */
#include "node_link.h"

static struct {
    bool     heard;            /* any good heartbeat since boot */
    uint32_t heard_ms;         /* the last good one */
    uint8_t  flags;            /* its flags */
    bool     up;               /* the link as the last step saw it */
} L;

void node_link_reset(uint32_t now_ms)
{
    L.heard = false;
    L.heard_ms = now_ms;
    L.flags = 0;
    L.up = false;
}

void node_link_heartbeat(const can_heartbeat_t *hb, uint32_t now_ms)
{
    /* A central of another protocol is not heard at all: the node does not
     * accept it, and the silence runs on until one it understands speaks. */
    if (hb->version != CAN_PROTOCOL_VERSION) {
        return;
    }
    L.heard = true;
    L.heard_ms = now_ms;
    L.flags = hb->flags;
}

bool node_link_accepts_central(void)
{
    return L.heard;
}

/* A good heartbeat arrived less than CAN_LINK_TIMEOUT_MS ago. */
static bool fresh(uint32_t now_ms)
{
    return L.heard && now_ms - L.heard_ms < CAN_LINK_TIMEOUT_MS;
}

node_link_change_t node_link_step(uint32_t now_ms)
{
    if (L.heard && !fresh(now_ms)) {
        /* Silent too long: the central is no longer accepted. */
        L.heard = false;
        L.flags = 0;
    }
    const bool up = fresh(now_ms) && (L.flags & CAN_HB_ACCEPT_NODE);
    if (up == L.up) {
        return NODE_LINK_NO_CHANGE;
    }
    L.up = up;
    return up ? NODE_LINK_WENT_UP : NODE_LINK_WENT_DOWN;
}

bool node_link_up(void)
{
    return L.up;
}

bool node_link_armed(void)
{
    return L.up && (L.flags & CAN_HB_ARMED);
}

bool node_link_stop(void)
{
    return L.up && (L.flags & CAN_HB_STOP);
}

bool node_link_moving(void)
{
    return L.up && (L.flags & CAN_HB_MOVING);
}

uint32_t node_link_silence_ms(uint32_t now_ms)
{
    return now_ms - L.heard_ms;
}
