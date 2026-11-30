/*
 * test_drives.c - the drivers' masks and their rules (central/main/drives.c):
 * PLAN.md decisions 1-5 and arm_interfaces/msg/Drives.msg, contract 2.
 */
#include "drives.h"
#include "test_util.h"

#define ALL   CONTRACT_DRIVES_ALL
#define HOLD  DRIVES_HOLD_MASK          /* J2 and J3 */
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

/* A stop cuts all but J2 and J3; the host's disarm during it never cuts
 * them; the old order repeated after the release turns nothing on; only a
 * new order (the rearm) does. */
static void test_stop_holds_j2_j3(void)
{
    drives_reset(0);
    drives_order(ALL, 1, 0, true, false, 0);
    drives_on_stop();
    CHECK(drives_actual() == HOLD);
    CHECK(drives_order(ALL, 1, 0, true, true, CONTRACT_CHECK_STOP) == DRIVES_REPEATED);
    CHECK(drives_order(0, 2, 0, true, true, CONTRACT_CHECK_STOP) == DRIVES_OBEYED);
    CHECK(drives_actual() == HOLD);                               /* J2, J3 kept */
    CHECK(drives_order(ALL, 3, 0, true, true, CONTRACT_CHECK_STOP) == DRIVES_REFUSED_CHECKS);
    /* Released: still J2 and J3 only until a new order. */
    CHECK(drives_order(0, 2, 0, true, false, 0) == DRIVES_REPEATED);
    CHECK(drives_actual() == HOLD);
    CHECK(drives_order(ALL, 3, 0, true, false, 0) == DRIVES_OBEYED);
    CHECK(drives_actual() == ALL);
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
    test_host_silence();
    return TEST_RESULT();
}
