// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * central_link.c - the central's side of the link (central_link.h).
 */
#include "central_link.h"

static struct {
    bool              heard;
    uint32_t          heard_ms;
    can_node_status_t node;
    uint16_t          other;
    bool              up;
} C;

void central_link_reset(uint32_t now_ms)
{
    memset(&C, 0, sizeof C);
    C.heard_ms = now_ms;
}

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

static bool fresh(uint32_t now_ms)
{
    return C.heard && now_ms - C.heard_ms < CAN_LINK_TIMEOUT_MS;
}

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

bool central_link_accepts_node(void)
{
    return C.heard;
}

bool central_link_up(void)
{
    return C.up;
}

uint16_t central_link_other_version(void)
{
    return C.other;
}

const can_node_status_t *central_link_node(void)
{
    return &C.node;
}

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
