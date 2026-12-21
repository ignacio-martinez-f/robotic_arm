// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_buttons.c - the node's buttons (node_buttons.h).
 */
#include "node_buttons.h"

#include "can_protocol.h"

static struct {
    uint8_t  pressed;          /* the set held now */
    uint32_t since_ms;         /* since when this exact set is held */
    bool     multi;            /* two or more were held in this episode */
    bool     fired;            /* this set already did its action */
} B;

/* How many of the six buttons are in the set `m` (bit 0 = E1). */
static int popcount6(uint8_t m)
{
    int n = 0;
    for (int j = 0; j < 6; j++) {
        n += (m >> j) & 1;
    }
    return n;
}

/* The joint (1..6) when `m` holds exactly one button, else 0. */
static int single_joint(uint8_t m)
{
    for (int j = 0; j < 6; j++) {
        if (m == (1u << j)) {
            return j + 1;
        }
    }
    return 0;
}

void node_buttons_reset(void)
{
    B.pressed = 0;
    B.since_ms = 0;
    B.multi = false;
    B.fired = false;
}

node_btn_action_t node_buttons_step(uint8_t pressed, uint32_t now_ms, bool armed, bool moving,
                                    bool link_up)
{
    node_btn_action_t a = {NODE_BTN_NONE, 0, 0, 0};
    pressed &= 0x3Fu;
    if (pressed == 0) {
        node_buttons_reset();
        return a;
    }
    if (pressed != B.pressed) {
        /* Another set: its own timer, its own action. */
        B.pressed = pressed;
        B.since_ms = now_ms;
        B.fired = false;
        if (popcount6(pressed) >= 2) {
            B.multi = true;
        }
    }
    if (B.fired) {
        return a;
    }
    const uint32_t held = now_ms - B.since_ms;
    const int count = popcount6(pressed);

    if (count == 1) {
        if (B.multi || held < NODE_HOLD_ZERO_MS) {
            return a;
        }
        B.fired = true;
        a.joint = (uint8_t)single_joint(pressed);
        if (!link_up) {
            a.kind = NODE_BTN_ZERO_REFUSED;
            a.reason = CAN_ZREF_NO_LINK;
        } else if (moving) {
            /* Armed and still is fine: the arm holds the posture it was
             * jogged to. Only a moving arm refuses the zero. */
            a.kind = NODE_BTN_ZERO_REFUSED;
            a.reason = CAN_ZREF_MOVING;
        } else {
            a.kind = NODE_BTN_ZERO;
        }
        return a;
    }

    if (held < NODE_HOLD_SAFE_MS) {
        return a;
    }
    B.fired = true;
    a.mask = pressed;
    if (pressed == NODE_SAFE_COMBO) {
        a.kind = (armed && link_up) ? NODE_BTN_SAFE_REFUSED : NODE_BTN_SAFE_MODE;
    } else {
        a.kind = NODE_BTN_INVALID_COMBO;
    }
    return a;
}

uint8_t node_buttons_holding(uint8_t *percent, uint32_t now_ms)
{
    const int joint = single_joint(B.pressed);
    if (joint == 0 || B.multi) {
        *percent = 0;
        return 0;
    }
    const uint32_t held = now_ms - B.since_ms;
    *percent = B.fired ? 100u
               : (uint8_t)(held >= NODE_HOLD_ZERO_MS ? 100u : held * 100u / NODE_HOLD_ZERO_MS);
    return (uint8_t)joint;
}
