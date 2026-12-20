// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * test_joint_unwrap.c - encoder words to joint angles
 * (central/main/joint_unwrap.c).
 */
#include <math.h>

#include "can_protocol.h"
#include "arm_config.h"
#include "joint_unwrap.h"
#include "test_util.h"

#define TWO_PI 6.283185307179586
#define J4 3
#define J6 5

static void init(void)
{
    arm_config_t c;
    arm_config_defaults(&c);
    unwrap_init(&c);
}

static uint16_t word(int32_t count)
{
    return (uint16_t)(((count % 4096) + 4096) % 4096);
}

/* An output joint: one turn, centred on zero. */
static void test_output_joint(void)
{
    init();
    CHECK(!unwrap_valid(0));
    unwrap_update(0, 1024, true);
    CHECK(unwrap_valid(0));
    CHECK(fabs(unwrap_joint_rad(0) - TWO_PI / 4.0) < 1e-12);
    unwrap_update(0, 3072, true);
    CHECK(fabs(unwrap_joint_rad(0) + TWO_PI / 4.0) < 1e-12);
    /* No turns counted on the output. */
    unwrap_update(0, 1024, true);
    unwrap_update(0, 3072, true);
    unwrap_update(0, 1024, true);
    CHECK(fabs(unwrap_joint_rad(0) - TWO_PI / 4.0) < 1e-12);
}

/* A motor joint: turns counted, divided by the reduction. */
static void test_motor_joint_counts_turns(void)
{
    const double red[6] = ARM_REDUCTION;
    init();
    int32_t c = 0;
    for (int k = 0; k < 3 * 4096 / 300; k++) {      /* three turns forward */
        c += 300;
        unwrap_update(J4, word(c), true);
    }
    CHECK(unwrap_count(J4) == c);
    CHECK(fabs(unwrap_joint_rad(J4) - c * TWO_PI / 4096.0 / red[J4]) < 1e-12);
    for (int k = 0; k < 5 * 4096 / 700; k++) {      /* five back */
        c -= 700;
        unwrap_update(J4, word(c), true);
    }
    CHECK(unwrap_count(J4) == c);
    CHECK(c < 0);
}

/* J4's count restored after a power cycle, the motor moved a little. */
static void test_restore(void)
{
    init();
    const int32_t saved = 7 * 4096 + 100;
    unwrap_restore(J4, saved);
    CHECK(!unwrap_valid(J4));
    unwrap_update(J4, word(saved - 300), true);      /* moved back a bit */
    CHECK(unwrap_count(J4) == saved - 300);
    unwrap_restore(J4, saved);
    unwrap_update(J4, word(saved + 1500), true);     /* forward, less than half a turn */
    CHECK(unwrap_count(J4) == saved + 1500);
    unwrap_restore(J4, -saved);
    unwrap_update(J4, word(-saved + 20), true);
    CHECK(unwrap_count(J4) == -saved + 20);
}

/* A bad magnet or an invalid bit: not reading, and the count waits. */
static void test_bad_words(void)
{
    init();
    unwrap_update(J6, 100, true);
    CHECK(unwrap_valid_mask() == (1u << J6));
    unwrap_update(J6, 200 | CAN_ANGLE_MAGNET_BAD, true);
    CHECK(!unwrap_valid(J6));
    CHECK(unwrap_count(J6) == 100);
    unwrap_update(J6, 300, false);
    CHECK(!unwrap_valid(J6));
    unwrap_update(J6, 400, true);
    CHECK(unwrap_valid(J6));
    CHECK(unwrap_count(J6) == 400);
}

/* A new zero: counting starts again, no turns. */
static void test_zeroed(void)
{
    init();
    int32_t c = 0;
    for (int k = 0; k < 40; k++) {
        c += 1000;
        unwrap_update(J6, word(c), true);
    }
    CHECK(unwrap_count(J6) == c);
    unwrap_zeroed(J6);
    CHECK(!unwrap_valid(J6));
    unwrap_update(J6, 5, true);
    CHECK(unwrap_count(J6) == 5);
}

/* Dirty only when the count moved; saved clears it. */
static void test_dirty(void)
{
    init();
    unwrap_restore(J4, 4096);
    CHECK(!unwrap_dirty(J4));
    unwrap_update(J4, 0, true);
    CHECK(!unwrap_dirty(J4));                       /* the same count */
    unwrap_update(J4, 10, true);
    CHECK(unwrap_dirty(J4));
    unwrap_mark_saved(J4);
    CHECK(!unwrap_dirty(J4));
    unwrap_update(J4, 10, true);
    CHECK(!unwrap_dirty(J4));
}

int main(void)
{
    test_output_joint();
    test_motor_joint_counts_turns();
    test_restore();
    test_bad_words();
    test_zeroed();
    test_dirty();
    return TEST_RESULT();
}
