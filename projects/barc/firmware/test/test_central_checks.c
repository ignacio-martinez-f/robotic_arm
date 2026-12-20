// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * test_central_checks.c - the central's watchers: the following monitor
 * (following.c), the arming checklist (arm_checks.c), its side of the CAN
 * link (central_link.c) and the node's events in words (node_words.c).
 */
#include <math.h>
#include <string.h>

#include "arm_checks.h"
#include "arm_config.h"
#include "central_link.h"
#include "contract.h"
#include "following.h"
#include "node_words.h"
#include "test_util.h"

static void configure(void)
{
    arm_config_t c;
    arm_config_defaults(&c);
    following_configure(&c);
    following_reset();
}

/* ── following ─────────────────────────────────────────────────────────── */

static void test_following_trips_after_the_time(void)
{
    double ord[6] = {0}, meas[6] = {0};
    configure();
    meas[2] = 0.10;                                  /* J3 5.7 deg off */
    uint32_t t = 1000;
    CHECK(following_tick(ord, meas, 0x3F, t) == 0);
    for (; t < 1000 + ARM_FOLLOWING_TIME_MS - 10; t += 10) {
        CHECK(following_tick(ord, meas, 0x3F, t) == 0);
    }
    CHECK(following_tick(ord, meas, 0x3F, 1000 + ARM_FOLLOWING_TIME_MS) == 3);
    CHECK(following_tripped() == 3);
    /* Tripped once: no second report. */
    CHECK(following_tick(ord, meas, 0x3F, 2000) == 0);
    CHECK(following_tripped() == 3);
    configure();
    CHECK(following_tripped() == 0);
}

static void test_following_needs_the_time_in_a_row(void)
{
    double ord[6] = {0}, meas[6] = {0};
    configure();
    for (uint32_t t = 0; t < 2000; t += 10) {
        meas[0] = (t / 100) % 2 ? 0.2 : 0.0;          /* apart 100 ms, back 100 ms */
        CHECK(following_tick(ord, meas, 0x3F, t) == 0);
    }
}

static void test_following_only_watched_joints(void)
{
    double ord[6] = {0}, meas[6] = {0};
    configure();
    meas[4] = 1.0;
    for (uint32_t t = 0; t < 1000; t += 10) {
        CHECK(following_tick(ord, meas, (uint8_t)(0x3F & ~(1u << 4)), t) == 0);
    }
    /* Within the limit is fine. */
    meas[4] = 0.08;
    for (uint32_t t = 1000; t < 2000; t += 10) {
        CHECK(following_tick(ord, meas, 0x3F, t) == 0);
    }
    CHECK(fabs(following_error(4) - 0.08) < 1e-12);
}

/* ── the checklist ─────────────────────────────────────────────────────── */

static arm_checks_in_t good(void)
{
    arm_checks_in_t in = {
        .link_up = true, .node_compatible = true, .encoders_valid = 0x3F,
        .drivers_as_ordered = true, .tilt_known = true, .tilt_deg = 1.0, .tilt_warn_deg = ARM_TILT_WARN_DEG,
        .config_valid = true, .stop_latched = false,
    };
    return in;
}

static void test_checklist(void)
{
    arm_checks_in_t in = good();
    CHECK(arm_checks(&in) == 0);
    in.link_up = false;
    CHECK(arm_checks(&in) == CONTRACT_CHECK_CAN);
    in = good(); in.node_compatible = false;
    CHECK(arm_checks(&in) == CONTRACT_CHECK_NODE);
    in = good(); in.encoders_valid = 0x37;
    CHECK(arm_checks(&in) == CONTRACT_CHECK_ENCODERS);
    in = good(); in.drivers_as_ordered = false;
    CHECK(arm_checks(&in) == CONTRACT_CHECK_DRIVERS);
    in = good(); in.tilt_deg = ARM_TILT_WARN_DEG + 0.1;
    CHECK(arm_checks(&in) == CONTRACT_CHECK_TILT);
    in = good(); in.tilt_deg = -(ARM_TILT_WARN_DEG + 0.1);
    CHECK(arm_checks(&in) == CONTRACT_CHECK_TILT);
    in = good(); in.tilt_known = false;
    CHECK(arm_checks(&in) == CONTRACT_CHECK_TILT);
    in = good(); in.tilt_deg = NAN;
    CHECK(arm_checks(&in) == CONTRACT_CHECK_TILT);
    in = good(); in.config_valid = false;
    CHECK(arm_checks(&in) == CONTRACT_CHECK_CONFIG);
    in = good(); in.stop_latched = true;
    CHECK(arm_checks(&in) == CONTRACT_CHECK_STOP);
    /* Nothing at all: every check fails. */
    arm_checks_in_t none;
    memset(&none, 0, sizeof none);
    none.tilt_warn_deg = ARM_TILT_WARN_DEG;
    CHECK(arm_checks(&none) == (CONTRACT_CHECK_CAN | CONTRACT_CHECK_NODE | CONTRACT_CHECK_ENCODERS
                                | CONTRACT_CHECK_DRIVERS | CONTRACT_CHECK_TILT
                                | CONTRACT_CHECK_CONFIG));
}

/* ── the link ──────────────────────────────────────────────────────────── */

static can_node_status_t status(uint16_t version, uint8_t flags)
{
    can_node_status_t s = {.version = version, .flags = flags, .fw_major = 0, .fw_minor = 1};
    return s;
}

static void test_link_up_when_both_accept(void)
{
    central_link_reset(0);
    CHECK(!central_link_up());
    CHECK((central_link_hb_flags(false, false, false) & CAN_HB_ACCEPT_NODE) == 0);
    can_node_status_t s = status(CAN_PROTOCOL_VERSION, 0);
    central_link_status(&s, 100);
    CHECK(central_link_accepts_node());
    CHECK(central_link_hb_flags(false, false, false) == CAN_HB_ACCEPT_NODE);
    CHECK(central_link_step(100) == CENTRAL_LINK_NO_CHANGE);   /* the node does not accept us yet */
    s = status(CAN_PROTOCOL_VERSION, CAN_NS_ACCEPT_CENTRAL);
    central_link_status(&s, 200);
    CHECK(central_link_step(200) == CENTRAL_LINK_WENT_UP);
    CHECK(central_link_up());
    CHECK(central_link_step(300) == CENTRAL_LINK_NO_CHANGE);
    CHECK(central_link_hb_flags(true, true, false) == (CAN_HB_ARMED | CAN_HB_STOP | CAN_HB_ACCEPT_NODE));
    CHECK(central_link_hb_flags(true, false, true) == (CAN_HB_ARMED | CAN_HB_MOVING | CAN_HB_ACCEPT_NODE));
}

static void test_link_lost_after_the_silence(void)
{
    central_link_reset(0);
    can_node_status_t s = status(CAN_PROTOCOL_VERSION, CAN_NS_ACCEPT_CENTRAL);
    central_link_status(&s, 0);
    CHECK(central_link_step(0) == CENTRAL_LINK_WENT_UP);
    CHECK(central_link_step(CAN_LINK_TIMEOUT_MS - 1) == CENTRAL_LINK_NO_CHANGE);
    CHECK(central_link_step(CAN_LINK_TIMEOUT_MS) == CENTRAL_LINK_WENT_DOWN);
    CHECK(!central_link_accepts_node());
    central_link_status(&s, 4000);
    CHECK(central_link_step(4000) == CENTRAL_LINK_WENT_UP);
}

static void test_link_another_protocol(void)
{
    central_link_reset(0);
    can_node_status_t s = status(CAN_PROTOCOL_VERSION + 1, CAN_NS_ACCEPT_CENTRAL);
    central_link_status(&s, 10);
    CHECK(!central_link_accepts_node());
    CHECK(central_link_step(10) == CENTRAL_LINK_NO_CHANGE);
    CHECK(central_link_other_version() == CAN_PROTOCOL_VERSION + 1);
    s = status(CAN_PROTOCOL_VERSION, CAN_NS_ACCEPT_CENTRAL);
    central_link_status(&s, 20);
    CHECK(central_link_other_version() == 0);
    CHECK(central_link_step(20) == CENTRAL_LINK_WENT_UP);
}

/* ── the node's words ──────────────────────────────────────────────────── */

static int says(uint8_t code, uint8_t joint, uint8_t arg, const char *want)
{
    can_event_t e = {.code = code, .joint = joint, .arg = arg, .seq = 0};
    char line[96];
    size_t n = node_words(&e, line, sizeof line);
    if (strcmp(line, want) != 0 || n != strlen(want)) {
        fprintf(stderr, "  got \"%s\"\n", line);
        return 0;
    }
    return 1;
}

static void test_node_words(void)
{
    CHECK(says(CAN_EV_ZERO_DONE, 2, CAN_ZERO_BY_BUTTON, "node: J2 zero set (button)"));
    CHECK(says(CAN_EV_ZERO_REFUSED, 4, CAN_ZREF_NO_LINK, "node: J4 zero refused: the CAN link is down"));
    CHECK(says(CAN_EV_INVALID_COMBO, 0, 0x05, "node: E1+E3 is not a valid combination"));
    CHECK(says(CAN_EV_SAFE_MODE, 0, CAN_SAFE_DONE, "node: tool safe mode applied"));
    CHECK(says(CAN_EV_ENCODER_LOST, 6, 0, "node: J6 encoder lost"));
    CHECK(says(CAN_EV_TEMP, 0, 2, "node: temperature critical"));
    CHECK(says(CAN_EV_TOOL_REFUSED, 3, CAN_TREF_CONFIG_INCOMPLETE,
               "node: tool T3 configuration incomplete, sent again"));
    CHECK(says(99, 0, 0, "node: event 99"));
    /* Cut to the buffer, always terminated. */
    can_event_t e = {.code = CAN_EV_ZERO_REFUSED, .joint = 1, .arg = CAN_ZREF_ENCODER, .seq = 0};
    char small[8];
    CHECK(node_words(&e, small, sizeof small) == 7);
    CHECK(strcmp(small, "node: J") == 0);
}

int main(void)
{
    test_following_trips_after_the_time();
    test_following_needs_the_time_in_a_row();
    test_following_only_watched_joints();
    test_checklist();
    test_link_up_when_both_accept();
    test_link_lost_after_the_silence();
    test_link_another_protocol();
    test_node_words();
    return TEST_RESULT();
}
