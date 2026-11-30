/*
 * drives.h - the six drivers as the host orders them and as the firmware
 * drives them (arm_interfaces/Drives and ExecStatus.drives, contract 2).
 *
 * Pure logic, no board header: the host tests compile it (test/test_drives.c).
 * In the mock variant nothing is switched: the masks are only reported. In
 * the hw variant (Stage 5) `actual` drives the 74HC595's enables.
 *
 * The rules (PLAN.md, decisions 1-5; arm_interfaces/msg/Drives.msg):
 *   - boot: every driver off;
 *   - an order with a seq lower than the last obeyed is ignored, and the
 *     same seq again only confirms: it never turns on what a stop cut;
 *   - an order is obeyed only with the arm at rest; turning drivers ON also
 *     needs the arming checklist passing and no stop latched;
 *   - a stop engaging cuts every driver but J2 and J3, which hold the arm;
 *     while it holds no order cuts J2 and J3 (the host disarms on a stop)
 *     nor turns anything on; released, they stay as the stop left them
 *     until a NEW order (the rearm);
 *   - the host silent for DRIVES_HOST_SILENCE_US while any driver is on is
 *     an emergency stop of its own (ExecStatus.STOP_HOST_SILENT), cleared
 *     when the host is heard again.
 */
#ifndef BARC_DRIVES_H
#define BARC_DRIVES_H

#include <stdbool.h>
#include <stdint.h>

#include "contract.h"

/* J2 and J3 carry the arm's weight: an emergency stop never cuts them. */
#define DRIVES_HOLD_MASK (0x02u | 0x04u)

/* The host silent this long while a driver is on: emergency stop (3 s). */
#define DRIVES_HOST_SILENCE_US 3000000LL

typedef enum {
    DRIVES_OBEYED,          /* the order applies now */
    DRIVES_REPEATED,        /* the same order again: nothing to do */
    DRIVES_IGNORED_SEQ,     /* older than the last one obeyed */
    DRIVES_REFUSED_MOVING,  /* the arm is not at rest */
    DRIVES_REFUSED_CHECKS,  /* turning on with a failing check or a stop */
} drives_result_t;

void drives_reset(int64_t now_us);

/* A Drives order: mask (bit j = joint_(j+1)), its seq, when it arrived,
 * whether the arm is at rest, whether a stop holds, and the checklist's
 * failing checks now. */
drives_result_t drives_order(uint8_t mask, uint32_t seq, int64_t now_us, bool at_rest,
                             bool stop_latched, uint32_t checks_failed);

/* The host was heard (any order or a session open): the silence restarts. */
void drives_host_heard(int64_t now_us);

/* A stop engaged: cut every driver but J2 and J3. */
void drives_on_stop(void);

/* Whether the host has been silent too long with a driver on, now. */
bool drives_host_silent(int64_t now_us);

uint8_t drives_actual(void);    /* ExecStatus.drives */
uint8_t drives_ordered(void);   /* the last mask obeyed */

#endif /* BARC_DRIVES_H */
