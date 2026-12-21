// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_led.c - what the node's LED shows (node_led.h).
 */
#include "node_led.h"

static bool     s_action;      /* an action since boot */
static uint32_t s_action_ms;   /* when the last one was taken */

void node_led_reset(void)
{
    s_action = false;
    s_action_ms = 0;
}

void node_led_action(uint32_t now_ms)
{
    s_action = true;
    s_action_ms = now_ms;
}

/* A square wave: on during the even half-periods of half_ms [ms]. */
static bool blink(uint32_t now_ms, uint32_t half_ms)
{
    return ((now_ms / half_ms) & 1u) == 0u;
}

bool node_led_on(uint32_t now_ms, bool link_up, bool sensors_ok, bool button_held)
{
    if (!link_up) {
        return blink(now_ms, NODE_LED_LINK_HALF_MS);
    }
    if (!sensors_ok) {
        return blink(now_ms, NODE_LED_SENSOR_HALF_MS);
    }
    if (s_action && (uint32_t)(now_ms - s_action_ms) < NODE_LED_ACTION_MS) {
        return blink(now_ms, NODE_LED_ACTION_HALF_MS);
    }
    if (button_held) {
        return blink(now_ms, NODE_LED_HELD_HALF_MS);
    }
    return false;
}
