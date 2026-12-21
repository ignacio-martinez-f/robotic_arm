// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_buttons.h - the node's six buttons E1..E6 (the joints' order). Pure
 * logic, no board header: test/test_node_buttons.c compiles it.
 *
 *   ONE button held NODE_HOLD_ZERO_MS (2 s): that joint's zero -- with the
 *       link to the central up and the arm not moving (armed and still is
 *       fine: the arm holds the posture it was jogged to); otherwise refused,
 *       saying why (the central and BARC would not know of a zero set with
 *       the bus down).
 *   E1+E6 held NODE_HOLD_SAFE_MS (1 s), and only those two: the fitted
 *       tool's safe mode (a gripper opens) -- with the arm disarmed, or with
 *       the link down (the node then cannot know, and the arm is in a silent
 *       stop anyway). Armed with the link up it is refused.
 *   Any other combination of two or more, held NODE_HOLD_SAFE_MS: nothing
 *       happens, and an event says the combination is not valid.
 * A press episode lasts until every button is up: once two were held
 * together, no zero fires in that episode, even if only one is left.
 */
#ifndef BARC_NODE_BUTTONS_H
#define BARC_NODE_BUTTONS_H

#include <stdbool.h>
#include <stdint.h>

/* How long one button is held to set its joint's zero [ms]. */
#define NODE_HOLD_ZERO_MS 2000u
/* How long a combination of two or more is held to act [ms]. */
#define NODE_HOLD_SAFE_MS 1000u
/* The one combination with a meaning, the tool's safe mode: E1 (bit 0) + E6 (bit 5). */
#define NODE_SAFE_COMBO   0x21u

/* What a pass of node_buttons_step decided. */
typedef enum {
    NODE_BTN_NONE,
    NODE_BTN_ZERO,             /* joint: set its zero */
    NODE_BTN_ZERO_REFUSED,     /* joint, reason: CAN_ZREF_NO_LINK or CAN_ZREF_MOVING */
    NODE_BTN_SAFE_MODE,        /* run the tool's safe mode */
    NODE_BTN_SAFE_REFUSED,     /* E1+E6 with the arm armed and the link up */
    NODE_BTN_INVALID_COMBO,    /* mask: the buttons held */
} node_btn_action_kind_t;

/* The action of one pass; the fields besides `kind` depend on it (see above). */
typedef struct {
    node_btn_action_kind_t kind;
    uint8_t joint;             /* 1..6 */
    uint8_t reason;            /* CAN_ZREF_* */
    uint8_t mask;              /* buttons held, b0 = E1 */
} node_btn_action_t;

/* Forget every press: no button held, nothing fired. */
void node_buttons_reset(void);

/* One pass: the buttons pressed now (b0 = E1), the time [ms], whether the arm
 * is armed and whether it moves (the central's heartbeat) and whether the
 * link is up. A zero goes with the arm still, armed or not; the safe mode
 * only disarmed. At most one action a pass. */
node_btn_action_t node_buttons_step(uint8_t pressed, uint32_t now_ms, bool armed, bool moving,
                                    bool link_up);

/* The joint being held towards a zero (1..6, 0 none) and how far, 0..100 %
 * in *percent. Used by the host tests. */
uint8_t node_buttons_holding(uint8_t *percent, uint32_t now_ms);

#endif /* BARC_NODE_BUTTONS_H */
