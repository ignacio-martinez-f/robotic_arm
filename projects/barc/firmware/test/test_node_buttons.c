// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * test_node_buttons.c - the node's buttons (node/node_buttons.c), as the
 * contract sets them: a button held 2 s sets a zero, E1+E6 the safe mode.
 */
#include "can_protocol.h"
#include "node_buttons.h"
#include "test_util.h"

#define E(n) (1u << ((n) - 1))

/* Hold `mask` from `t0` for `ms`, in 20 ms passes; the first action. */
static node_btn_action_t hold_m(uint8_t mask, uint32_t t0, uint32_t ms, bool armed, bool moving,
                                bool up)
{
    node_btn_action_t first = {NODE_BTN_NONE, 0, 0, 0};
    for (uint32_t t = t0; t <= t0 + ms; t += 20) {
        node_btn_action_t a = node_buttons_step(mask, t, armed, moving, up);
        if (a.kind != NODE_BTN_NONE && first.kind == NODE_BTN_NONE) {
            first = a;
        }
    }
    return first;
}

static node_btn_action_t hold(uint8_t mask, uint32_t t0, uint32_t ms, bool armed, bool up)
{
    return hold_m(mask, t0, ms, armed, false, up);
}

static void release(uint32_t t)
{
    node_buttons_step(0, t, false, false, true);
}

static void test_one_button_sets_its_zero(void)
{
    node_buttons_reset();
    node_btn_action_t a = hold(E(3), 0, 1900, false, true);
    CHECK(a.kind == NODE_BTN_NONE);                         /* not yet 2 s */
    a = hold(E(3), 1920, 200, false, true);
    CHECK(a.kind == NODE_BTN_ZERO && a.joint == 3);
    a = hold(E(3), 2140, 3000, false, true);
    CHECK(a.kind == NODE_BTN_NONE);                         /* once per press */
    release(6000);
}

/* A zero is accepted with the arm still, armed or not; refused while it
 * moves or without the link. */
static void test_zero_at_rest_armed_refused_moving_or_without_link(void)
{
    node_buttons_reset();
    node_btn_action_t a = hold(E(2), 0, 2100, true, true);
    CHECK(a.kind == NODE_BTN_ZERO && a.joint == 2);              /* armed, still */
    release(3000);
    a = hold_m(E(2), 3100, 2100, true, true, true);
    CHECK(a.kind == NODE_BTN_ZERO_REFUSED && a.joint == 2 && a.reason == CAN_ZREF_MOVING);
    release(3000 + 3000);
    a = hold(E(2), 6100, 2100, false, false);
    CHECK(a.kind == NODE_BTN_ZERO_REFUSED && a.reason == CAN_ZREF_NO_LINK);
    release(9000);
}

static void test_e1_e6_is_the_safe_mode(void)
{
    node_buttons_reset();
    node_btn_action_t a = hold(E(1) | E(6), 0, 1100, false, true);
    CHECK(a.kind == NODE_BTN_SAFE_MODE && a.mask == (E(1) | E(6)));
    release(2000);
    /* With the link down too: the node cannot know, the arm is stopped. */
    a = hold(E(1) | E(6), 3000, 1100, true, false);
    CHECK(a.kind == NODE_BTN_SAFE_MODE);
    release(5000);
    /* Armed with the link up: refused. */
    a = hold(E(1) | E(6), 6000, 1100, true, true);
    CHECK(a.kind == NODE_BTN_SAFE_REFUSED);
    release(8000);
}

static void test_other_combinations_do_nothing_but_say_so(void)
{
    node_buttons_reset();
    node_btn_action_t a = hold(E(2) | E(4), 0, 1100, false, true);
    CHECK(a.kind == NODE_BTN_INVALID_COMBO && a.mask == (E(2) | E(4)));
    /* One of the two let go: no zero in this episode, however long. */
    a = hold(E(2), 1200, 3000, false, true);
    CHECK(a.kind == NODE_BTN_NONE);
    release(4500);
    /* Three at once, also invalid. */
    a = hold(E(1) | E(2) | E(6), 5000, 1100, false, true);
    CHECK(a.kind == NODE_BTN_INVALID_COMBO);
    release(7000);
}

static void test_holding_reports_the_progress(void)
{
    node_buttons_reset();
    uint8_t pct;
    node_buttons_step(E(5), 0, false, false, true);
    node_buttons_step(E(5), 1000, false, false, true);
    CHECK(node_buttons_holding(&pct, 1000) == 5 && pct == 50);
    node_buttons_step(E(5) | E(1), 1100, false, false, true);
    CHECK(node_buttons_holding(&pct, 1100) == 0);
    release(2000);
}

int main(void)
{
    test_one_button_sets_its_zero();
    test_zero_at_rest_armed_refused_moving_or_without_link();
    test_e1_e6_is_the_safe_mode();
    test_other_combinations_do_nothing_but_say_so();
    test_holding_reports_the_progress();
    return TEST_RESULT();
}
