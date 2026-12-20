// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * test_drives.c - the drivers' masks and their rules (central/main/drives.c):
 * PLAN.md decisions 1-5 and arm_interfaces/msg/Drives.msg, contract 2.
 */
#include "drives.h"
#include "test_util.h"

#define ALL   CONTRACT_DRIVES_ALL
#define HOLD  DRIVES_HOLD_MASK          /* J2, J3 and J5 */
#define SEC   1000000LL

static void test_boot_and_arming(void)
{
    drives_reset(0);
    CHECK(drives_actual() == 0);                                  /* boot: all off */
    CHECK(drives_order(ALL, 10, 0, true, false, CONTRACT_CHECK_CONFIG)
          == DRIVES_REFUSED_CHECKS);                              /* a failing check */
    CHECK(drives_actual() == 0);
    CHECK(drives_order(ALL, 10, 0, true, false, 0) == DRIVES_OBEYED);
    CHECK(drives_actual() == ALL);
    CHECK(drives_order(ALL, 10, 0, true, false, 0) == DRIVES_REPEATED);
    CHECK(drives_order(0, 9, 0, true, false, 0) == DRIVES_IGNORED_SEQ);
    CHECK(drives_actual() == ALL);
    CHECK(drives_order(0, 11, 0, false, false, 0) == DRIVES_REFUSED_MOVING);
    CHECK(drives_order(0, 11, 0, true, false, 0) == DRIVES_OBEYED);  /* disarm */
    CHECK(drives_actual() == 0);
}

static void test_one_by_hand(void)
{
    drives_reset(0);
    drives_order(ALL, 1, 0, true, false, 0);
    CHECK(drives_order(ALL & ~0x04, 2, 0, true, false, 0) == DRIVES_OBEYED);
    CHECK(drives_actual() == (ALL & ~0x04));
    /* Turning one on again needs the checklist, like arming. */
    CHECK(drives_order(ALL, 3, 0, true, false, CONTRACT_CHECK_TILT) == DRIVES_REFUSED_CHECKS);
    CHECK(drives_order(ALL, 3, 0, true, false, 0) == DRIVES_OBEYED);
}

/* The button or the host's Estop cuts all but J2, J3 and J5; while the stop
 * holds no order changes anything (the host's disarm on the stop included);
 * the old order repeated after the release turns nothing on; only a new
 * order does -- the arming, which only energises. */
static void test_stop_holds_j2_j3(void)
{
    drives_reset(0);
    drives_order(ALL, 1, 0, true, false, 0);
    drives_on_stop();
    CHECK(drives_actual() == HOLD);
    CHECK(drives_order(ALL, 1, 0, true, true, CONTRACT_CHECK_STOP) == DRIVES_REPEATED);
    CHECK(drives_order(0, 2, 0, true, true, CONTRACT_CHECK_STOP) == DRIVES_REFUSED_STOP);
    CHECK(drives_actual() == HOLD);                               /* J2, J3 kept */
    CHECK(drives_order(ALL, 3, 0, true, true, CONTRACT_CHECK_STOP) == DRIVES_REFUSED_STOP);
    /* Released: still J2, J3 and J5 only until a new order. The orders refused
     * under the stop, repeated, only confirm; an older one is ignored. */
    CHECK(drives_order(ALL, 3, 0, true, false, 0) == DRIVES_REPEATED);
    CHECK(drives_order(ALL, 1, 0, true, false, 0) == DRIVES_IGNORED_SEQ);
    CHECK(drives_actual() == HOLD);
    CHECK(drives_order(ALL, 4, 0, true, false, 0) == DRIVES_OBEYED);   /* the rearm */
    CHECK(drives_actual() == ALL);
}

/* A silent stop (host or CAN silent) cuts nothing, and while it holds no
 * order changes anything: released, the drivers are as they were. */
static void test_silent_stop_cuts_nothing(void)
{
    drives_reset(0);
    drives_order(ALL, 1, 0, true, false, 0);
    /* No drives_on_stop: the session calls it for the button and the
     * host's Estop only. The host disarms on the stop: refused. */
    CHECK(drives_order(0, 2, 0, true, true, CONTRACT_CHECK_STOP) == DRIVES_REFUSED_STOP);
    CHECK(drives_actual() == ALL);
    /* Released, the arming again is an order that only energises. */
    CHECK(drives_order(ALL, 3, 0, true, false, 0) == DRIVES_OBEYED);
    CHECK(drives_actual() == ALL);
    /* A disarm at rest, with no stop, cuts every driver. */
    CHECK(drives_order(0, 4, 0, true, false, 0) == DRIVES_OBEYED);
    CHECK(drives_actual() == 0);
}

/* 2026-12-07, on the arm: the host's "drives off" sent with the stop,
 * repeated (the same seq) to keep the host heard, must not cut J2, J3 and J5
 * once the stop is released. */
static void test_the_disarm_sent_with_the_stop_never_applies_later(void)
{
    drives_reset(0);
    drives_order(ALL, 1, 0, true, false, 0);
    drives_on_stop();
    CHECK(drives_order(0, 2, 0, true, true, CONTRACT_CHECK_STOP) == DRIVES_REFUSED_STOP);
    CHECK(drives_actual() == HOLD);
    /* Released, the same order again: */
    CHECK(drives_order(0, 2, 0, true, false, 0) == DRIVES_REPEATED);
    CHECK(drives_actual() == HOLD);                               /* J2, J3 still hold */
    /* A new disarm does cut them. */
    CHECK(drives_order(0, 3, 0, true, false, 0) == DRIVES_OBEYED);
    CHECK(drives_actual() == 0);
}

/* 2026-12-07, on the arm: the rearm after a stop did not move the arm. The
 * disarm sent with the stop lowers the mask ordered (never the drivers), so
 * the rearm's "all on" is an arming again: ordered goes from NONE to ALL. An
 * "all on" under the stop never raises it. Both kinds of stop. */
static void test_the_rearm_after_a_stop_is_an_arming(void)
{
    /* A cutting stop (the button, the host's Estop). */
    drives_reset(0);
    drives_order(ALL, 1, 0, true, false, 0);
    drives_on_stop();
    CHECK(drives_order(ALL, 2, 0, true, true, CONTRACT_CHECK_STOP) == DRIVES_REFUSED_STOP);
    CHECK(drives_ordered() == ALL);                               /* never raised */
    CHECK(drives_order(0, 3, 0, true, true, CONTRACT_CHECK_STOP) == DRIVES_REFUSED_STOP);
    CHECK(drives_ordered() == 0);                                 /* disarmed */
    CHECK(drives_actual() == HOLD);                               /* J2, J3 hold */
    CHECK(drives_order(ALL, 4, 0, true, true, CONTRACT_CHECK_STOP) == DRIVES_REFUSED_STOP);
    CHECK(drives_ordered() == 0);
    CHECK(drives_order(ALL, 4, 0, true, false, 0) == DRIVES_REPEATED);
    CHECK(drives_ordered() == 0);                                 /* an old order */
    CHECK(drives_order(ALL, 5, 0, true, false, 0) == DRIVES_OBEYED);   /* the rearm */
    CHECK(drives_ordered() == ALL && drives_actual() == ALL);

    /* A silent stop (a joint that did not follow, host or CAN silent). */
    drives_reset(0);
    drives_order(ALL, 1, 0, true, false, 0);
    CHECK(drives_order(0, 2, 0, true, true, CONTRACT_CHECK_STOP) == DRIVES_REFUSED_STOP);
    CHECK(drives_ordered() == 0 && drives_actual() == ALL);
    CHECK(drives_order(ALL, 3, 0, true, false, 0) == DRIVES_OBEYED);
    CHECK(drives_ordered() == ALL);
}

/* The host silent 3 s with a driver on is a stop; disarmed it is not. */
static void test_host_silence(void)
{
    drives_reset(0);
    CHECK(!drives_host_silent(10 * SEC));                         /* all off: no matter */
    drives_order(ALL, 1, 10 * SEC, true, false, 0);
    CHECK(!drives_host_silent(12 * SEC));
    CHECK(drives_host_silent(13 * SEC));
    drives_host_heard(13 * SEC);
    CHECK(!drives_host_silent(15 * SEC));
}

int main(void)
{
    test_boot_and_arming();
    test_one_by_hand();
    test_stop_holds_j2_j3();
    test_silent_stop_cuts_nothing();
    test_the_disarm_sent_with_the_stop_never_applies_later();
    test_the_rearm_after_a_stop_is_an_arming();
    test_host_silence();
    return TEST_RESULT();
}
