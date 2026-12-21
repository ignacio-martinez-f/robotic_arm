// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_led.h - what the node's LED shows. Pure logic, no board header:
 * test/test_node_led.c compiles it.
 *
 * Healthy -- the link to the central up, the six encoders and the MPU
 * answering, no button held -- the LED is OFF: the board has its own power
 * LED, two would say the same. It lights, blinking, only when there is
 * something to see, the first that applies:
 *   - the link to the central down:              5 Hz (NODE_LED_LINK_HALF_MS)
 *   - an encoder or the MPU not answering:       2 Hz (NODE_LED_SENSOR_HALF_MS)
 *   - a button action just done (a zero, the safe mode, refused or not):
 *     10 Hz for NODE_LED_ACTION_MS              (NODE_LED_ACTION_HALF_MS)
 *   - a button held (towards a zero or a combination):
 *                                                1 Hz (NODE_LED_HELD_HALF_MS)
 */
#ifndef BARC_NODE_LED_H
#define BARC_NODE_LED_H

#include <stdbool.h>
#include <stdint.h>

/* Half a blink period [ms] of each state (on for that long, then off). */
#define NODE_LED_LINK_HALF_MS    100u   /* link down: 5 Hz */
#define NODE_LED_SENSOR_HALF_MS  250u   /* a sensor silent: 2 Hz */
#define NODE_LED_ACTION_HALF_MS   50u   /* an action just taken: 10 Hz */
#define NODE_LED_ACTION_MS      1000u   /* how long the action blink lasts [ms] */
#define NODE_LED_HELD_HALF_MS    500u   /* a button held: 1 Hz */

/* Forget any action taken. */
void node_led_reset(void);

/* A button action was taken now (any kind but none). */
void node_led_action(uint32_t now_ms);

/* Whether the LED is on at now_ms [ms], given the node's state. */
bool node_led_on(uint32_t now_ms, bool link_up, bool sensors_ok, bool button_held);

#endif /* BARC_NODE_LED_H */
