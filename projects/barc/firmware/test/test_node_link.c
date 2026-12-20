// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * test_node_link.c - the node's side of the boards' link (node/node_link.c).
 */
#include "node_link.h"
#include "test_util.h"

static void hb(uint8_t flags, uint32_t now, uint16_t version)
{
    const can_heartbeat_t h = {version, flags, 0};
    node_link_heartbeat(&h, now);
}

static void test_up_only_when_both_accept(void)
{
    node_link_reset(0);
    CHECK(node_link_step(0) == NODE_LINK_NO_CHANGE && !node_link_up());
    hb(0, 100, CAN_PROTOCOL_VERSION);                 /* heard, not accepted yet */
    CHECK(node_link_accepts_central());
    CHECK(node_link_step(100) == NODE_LINK_NO_CHANGE && !node_link_up());
    hb(CAN_HB_ACCEPT_NODE | CAN_HB_ARMED, 200, CAN_PROTOCOL_VERSION);
    CHECK(node_link_step(200) == NODE_LINK_WENT_UP && node_link_up());
    CHECK(node_link_armed() && !node_link_stop());
}

static void test_another_protocol_is_not_heard(void)
{
    node_link_reset(0);
    hb(CAN_HB_ACCEPT_NODE, 100, CAN_PROTOCOL_VERSION + 1);
    CHECK(!node_link_accepts_central());
    CHECK(node_link_step(100) == NODE_LINK_NO_CHANGE && !node_link_up());
}

static void test_three_seconds_of_silence_lose_it(void)
{
    node_link_reset(0);
    hb(CAN_HB_ACCEPT_NODE | CAN_HB_STOP, 0, CAN_PROTOCOL_VERSION);
    CHECK(node_link_step(0) == NODE_LINK_WENT_UP && node_link_stop());
    CHECK(node_link_step(CAN_LINK_TIMEOUT_MS - 1) == NODE_LINK_NO_CHANGE);
    CHECK(node_link_step(CAN_LINK_TIMEOUT_MS) == NODE_LINK_WENT_DOWN);
    CHECK(!node_link_up() && !node_link_armed() && !node_link_stop());
    CHECK(!node_link_accepts_central());
    /* Heard again: up again. */
    hb(CAN_HB_ACCEPT_NODE, 5000, CAN_PROTOCOL_VERSION);
    CHECK(node_link_step(5000) == NODE_LINK_WENT_UP);
}

static void test_the_central_withdrawing_its_acceptance(void)
{
    node_link_reset(0);
    hb(CAN_HB_ACCEPT_NODE, 0, CAN_PROTOCOL_VERSION);
    node_link_step(0);
    hb(0, 100, CAN_PROTOCOL_VERSION);
    CHECK(node_link_step(100) == NODE_LINK_WENT_DOWN);
}

int main(void)
{
    test_up_only_when_both_accept();
    test_another_protocol_is_not_heard();
    test_three_seconds_of_silence_lose_it();
    test_the_central_withdrawing_its_acceptance();
    return TEST_RESULT();
}
