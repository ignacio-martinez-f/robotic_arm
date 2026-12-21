// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * central_link.c - the central's side of the link (central_link.h).
 */
#include "central_link.h"

/* The link's state: the node's last status and when it came. */
static struct {
    bool              heard;
    uint32_t          heard_ms;
    can_node_status_t node;
    uint16_t          other;
    bool              up;
} C;

/* Clears the state and starts the silence timer. */
void central_link_reset(uint32_t now_ms)
{
    memset(&C, 0, sizeof C);
    C.heard_ms = now_ms;
}

/* Takes a status of our protocol version; one of another version is only
 * noted. */
void central_link_status(const can_node_status_t *s, uint32_t now_ms)
{
    if (s->version != CAN_PROTOCOL_VERSION) {
        /* Not understood: not accepted, the silence runs on. */
        C.other = s->version;
        return;
    }
    C.other = 0;
    C.heard = true;
    C.heard_ms = now_ms;
    C.node = *s;
}

/* Whether the node was heard within CAN_LINK_TIMEOUT_MS. */
static bool fresh(uint32_t now_ms)
{
    return C.heard && now_ms - C.heard_ms < CAN_LINK_TIMEOUT_MS;
}

/* Recomputes whether the link is up and returns the change, if any. */
central_link_change_t central_link_step(uint32_t now_ms)
{
    if (C.heard && !fresh(now_ms)) {
        C.heard = false;
        C.node.flags = 0;
    }
    const bool up = fresh(now_ms) && (C.node.flags & CAN_NS_ACCEPT_CENTRAL);
    if (up == C.up) {
        return CENTRAL_LINK_NO_CHANGE;
    }
    C.up = up;
    return up ? CENTRAL_LINK_WENT_UP : CENTRAL_LINK_WENT_DOWN;
}

/* Whether the node is heard on our protocol (CAN_HB_ACCEPT_NODE). */
bool central_link_accepts_node(void)
{
    return C.heard;
}

/* Whether the link is up. */
bool central_link_up(void)
{
    return C.up;
}

/* The version of a node heard on another protocol, else 0. */
uint16_t central_link_other_version(void)
{
    return C.other;
}

/* The node's last good status. */
const can_node_status_t *central_link_node(void)
{
    return &C.node;
}

/* Builds the heartbeat's flags byte. */
uint8_t central_link_hb_flags(bool armed, bool stop, bool moving)
{
    uint8_t f = 0;
    if (moving) {
        f |= CAN_HB_MOVING;
    }
    if (armed) {
        f |= CAN_HB_ARMED;
    }
    if (stop) {
        f |= CAN_HB_STOP;
    }
    if (C.heard) {
        f |= CAN_HB_ACCEPT_NODE;
    }
    return f;
}
