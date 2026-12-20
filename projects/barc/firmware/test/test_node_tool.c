// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * test_node_tool.c - the tool's ports on the node (node/node_tool.c): the
 * configuration applied on commit, the outputs, and the situations: stop,
 * CAN loss (the gripper holds) and the safe mode (it opens).
 */
#include <string.h>

#include "node_tool.h"
#include "test_util.h"

/* The AR4 gripper on T1: a servo 500..1166 us, hold on a stop and on a CAN
 * loss, open (1166) in its safe mode; T6 a digital input. */
static void configure_gripper(uint32_t seq)
{
    uint8_t d[8];
    const can_tool_port_t jaw = {CAN_MODE_SERVO, 50, 500, 1166, CAN_ACTION_HOLD,
                                 CAN_ACTION_HOLD, CAN_ACTION_VALUE, 0, 0, 1166};
    const can_tool_port_t in = {CAN_MODE_DIGITAL_IN, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    can_pack_tool_port_a(0, &jaw, d);
    node_tool_port_frame_a(d, 8);
    can_pack_tool_port_b(0, &jaw, d);
    node_tool_port_frame_b(d, 8);
    can_pack_tool_port_a(5, &in, d);
    node_tool_port_frame_a(d, 8);
    can_pack_tool_port_b(5, &in, d);
    node_tool_port_frame_b(d, 8);
    uint8_t missing;
    CHECK(node_tool_config_commit(seq, (1u << 0) | (1u << 5), &missing) == 0 && missing == 0);
}

static bool set_jaw(uint16_t us, uint32_t seq)
{
    uint8_t d[8];
    uint16_t values[CAN_TOOL_PORTS] = {us};
    can_pack_tool_outputs((uint8_t)seq, 0, values, d);
    node_tool_outputs_frame(d, 8);
    uint8_t missing;
    return node_tool_outputs_commit(seq, 1u << 0, &missing) == 0;
}

static void test_configuration_applies_on_commit(void)
{
    node_tool_reset();
    node_tool_link(true);
    uint8_t d[8];
    const can_tool_port_t jaw = {CAN_MODE_SERVO, 50, 500, 1166, 0, 0, 0, 0, 0, 0};
    can_pack_tool_port_a(0, &jaw, d);
    node_tool_port_frame_a(d, 8);
    CHECK(node_tool_mode(0) == CAN_MODE_OFF);             /* not before the commit */
    CHECK(!node_tool_configured());
    configure_gripper(7);
    CHECK(node_tool_mode(0) == CAN_MODE_SERVO && node_tool_mode(5) == CAN_MODE_DIGITAL_IN);
    CHECK(node_tool_mode(1) == CAN_MODE_OFF);
    CHECK(node_tool_config_seq() == 7 && node_tool_configured());
    CHECK(node_tool_is_output(0) && !node_tool_is_output(5));
}

static void test_outputs_clamped_and_inputs_read(void)
{
    node_tool_reset();
    node_tool_link(true);
    configure_gripper(1);
    CHECK(set_jaw(900, 2) && node_tool_value(0) == 900 && node_tool_outputs_seq() == 2);
    CHECK(set_jaw(2000, 3) && node_tool_value(0) == 1166);  /* clamped */
    CHECK(set_jaw(100, 4) && node_tool_value(0) == 500);
    node_tool_set_input(5, 1);
    CHECK(node_tool_value(5) == 1);
    node_tool_set_input(0, 7);                               /* not an input */
    CHECK(node_tool_value(0) == 500);
}

/* The stop holds the gripper, and BARC may still open it: the tool is not
 * stopped (the owner, 2026-12-01). */
static void test_the_stop_holds_and_barc_still_commands(void)
{
    node_tool_reset();
    node_tool_link(true);
    configure_gripper(1);
    set_jaw(800, 2);
    node_tool_stop(true);
    CHECK(node_tool_situation() == CAN_TOOL_ESTOP && node_tool_value(0) == 800);
    CHECK(set_jaw(1000, 3) && node_tool_value(0) == 1000);
    CHECK(node_tool_situation() == CAN_TOOL_ESTOP);          /* the arm still stopped */
    node_tool_stop(false);
    CHECK(node_tool_situation() == CAN_TOOL_NORMAL && node_tool_value(0) == 1000);
    CHECK(set_jaw(900, 4));
}

static void test_can_loss_holds_the_part_and_e1_e6_opens(void)
{
    node_tool_reset();
    node_tool_link(true);
    configure_gripper(1);
    set_jaw(700, 2);                                         /* gripping */
    node_tool_link(false);
    CHECK(node_tool_situation() == CAN_TOOL_CAN_LOSS && node_tool_value(0) == 700);
    CHECK(!set_jaw(1000, 3));
    CHECK(node_tool_safe_mode());                            /* E1+E6 */
    CHECK(node_tool_situation() == CAN_TOOL_SAFE_MODE && node_tool_value(0) == 1166);
    node_tool_link(true);                                    /* back: stays as left */
    CHECK(node_tool_value(0) == 1166);
    CHECK(set_jaw(900, 4) && node_tool_situation() == CAN_TOOL_NORMAL);
}

static void test_a_tool_without_safe_mode_does_nothing(void)
{
    node_tool_reset();
    node_tool_link(true);
    uint8_t d[8];
    const can_tool_port_t out = {CAN_MODE_DIGITAL_OUT, 0, 0, 1, CAN_ACTION_OFF, CAN_ACTION_OFF,
                                 CAN_ACTION_HOLD, 0, 0, 0};
    can_pack_tool_port_a(2, &out, d);
    node_tool_port_frame_a(d, 8);
    can_pack_tool_port_b(2, &out, d);
    node_tool_port_frame_b(d, 8);
    uint8_t missing;
    CHECK(node_tool_config_commit(1, 1u << 2, &missing) == 0);
    uint16_t values[CAN_TOOL_PORTS] = {0, 0, 1};
    can_pack_tool_outputs(2, 0, values, d);
    node_tool_outputs_frame(d, 8);
    CHECK(node_tool_outputs_commit(2, 1u << 2, &missing) == 0 && node_tool_value(2) == 1);
    CHECK(!node_tool_safe_mode() && node_tool_value(2) == 1);
    node_tool_stop(true);                                    /* on_estop: off */
    CHECK(node_tool_value(2) == 0);
}

/* A lost frame: the commit applies nothing and says which port is missing. */
static void test_incomplete_commits_are_refused(void)
{
    node_tool_reset();
    node_tool_link(true);
    uint8_t d[8], missing;
    const can_tool_port_t jaw = {CAN_MODE_SERVO, 50, 500, 1166, 0, 0, 0, 0, 0, 0};
    can_pack_tool_port_a(0, &jaw, d);
    node_tool_port_frame_a(d, 8);                 /* frame B of port 0 lost */
    CHECK(node_tool_config_commit(1, 1u << 0, &missing) == CAN_TREF_CONFIG_INCOMPLETE);
    CHECK(missing == 1 && !node_tool_configured() && node_tool_mode(0) == CAN_MODE_OFF);
    configure_gripper(2);                         /* sent again, whole */
    CHECK(node_tool_configured());

    uint16_t values[CAN_TOOL_PORTS] = {900};
    CHECK(node_tool_outputs_commit(3, 1u << 0, &missing) == CAN_TREF_OUTPUTS_INCOMPLETE);
    CHECK(missing == 1);
    can_pack_tool_outputs(4, 0, values, d);
    node_tool_outputs_frame(d, 8);
    CHECK(node_tool_outputs_commit(4, 1u << 0, &missing) == 0 && node_tool_value(0) == 900);
    node_tool_stop(true);                         /* stopped, not locked */
    node_tool_outputs_frame(d, 8);
    CHECK(node_tool_outputs_commit(5, 1u << 0, &missing) == 0);
    node_tool_link(false);                        /* nobody to command it */
    node_tool_outputs_frame(d, 8);
    CHECK(node_tool_outputs_commit(6, 1u << 0, &missing) == CAN_TREF_OUTPUTS_REFUSED);
}

/* The status in six parts carries all ten ports and both seqs. */
static void test_tool_status_frames(void)
{
    can_tool_status_t s, back;
    memset(&s, 0, sizeof(s));
    memset(&back, 0, sizeof(back));
    for (unsigned p = 0; p < CAN_TOOL_PORTS; p++) {
        s.value[p] = (uint16_t)(100 + p);
    }
    s.situation = CAN_TOOL_SAFE_MODE;
    s.outputs_seq = 70000;
    s.config_seq = 12;
    uint8_t d[8], seq;
    for (unsigned part = 0; part < CAN_TOOL_STATUS_PARTS; part++) {
        can_pack_tool_status(part, 9, &s, d);
        CHECK(can_unpack_tool_status(d, 8, &seq, &back) == (int)part && seq == 9);
    }
    CHECK(back.value[9] == 109 && back.value[0] == 100);
    CHECK(back.situation == CAN_TOOL_SAFE_MODE && back.outputs_seq == 70000);
    CHECK(back.config_seq == 12);
}

int main(void)
{
    test_configuration_applies_on_commit();
    test_outputs_clamped_and_inputs_read();
    test_the_stop_holds_and_barc_still_commands();
    test_can_loss_holds_the_part_and_e1_e6_opens();
    test_a_tool_without_safe_mode_does_nothing();
    test_incomplete_commits_are_refused();
    test_tool_status_frames();
    return TEST_RESULT();
}
