// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * drives.h - the six drivers as the host orders them and as the firmware
 * drives them (arm_interfaces/Drives and ExecStatus.drives, contract 3).
 *
 * Pure logic, no board header: the host tests compile it (test/test_drives.c).
 * In the mock variant nothing is switched: the masks are only reported. In
 * the hw variant `actual` drives the 74HC595's enables.
 *
 * The rules (arm_interfaces/msg/Drives.msg):
 *   - boot: every driver off;
 *   - an order with a seq lower than the last obeyed is ignored, and the
 *     same seq again only confirms: it never turns on what a stop cut;
 *   - an order is obeyed only with the arm at rest and NO stop latched;
 *     turning drivers ON also needs the arming checklist passing. While a
 *     stop holds no order changes anything (the host disarms on a stop):
 *     the drivers stay as the stop left them, also after its release,
 *     until a NEW order: the arming (every driver on, it only energises)
 *     or a disarm at rest (every driver off);
 *   - the button and the host's Estop cut every driver but J2, J3 and J5,
 *     which hold the arm (drives_on_stop); a SILENT stop -- the host or
 *     the CAN bus silent -- cuts nothing: it is a loss of information, not
 *     a physical risk;
 *   - the host silent for DRIVES_HOST_SILENCE_US while any driver is on is
 *     a silent stop of its own (ExecStatus.STOP_HOST_SILENT), cleared when
 *     the host is heard again.
 */
#ifndef BARC_DRIVES_H
#define BARC_DRIVES_H

#include <stdbool.h>
#include <stdint.h>

#include "contract.h"

/* J2 and J3 carry the arm's weight, J5 the wrist's (it would swing down
 * and hit whatever is near): an emergency stop never cuts them. Bit j is
 * joint j+1. */
#define DRIVES_HOLD_MASK (0x02u | 0x04u | 0x10u)

/* The host silent this long while a driver is on: emergency stop (3 s). */
#define DRIVES_HOST_SILENCE_US 3000000LL

/* The answer to an order. */
typedef enum {
    DRIVES_OBEYED,          /* the order applies now */
    DRIVES_REPEATED,        /* the same order again: nothing to do */
    DRIVES_IGNORED_SEQ,     /* older than the last one obeyed */
    DRIVES_REFUSED_MOVING,  /* the arm is not at rest */
    DRIVES_REFUSED_CHECKS,  /* turning on with a failing check */
    DRIVES_REFUSED_STOP,    /* a stop holds: nothing changes */
} drives_result_t;

/* Boot state: every driver off, no order seen, the host heard at `now_us`. */
void drives_reset(int64_t now_us);

/* A Drives order: mask (bit j = joint_(j+1)), its seq, when it arrived,
 * whether the arm is at rest, whether a stop holds, and the checklist's
 * failing checks now. */
drives_result_t drives_order(uint8_t mask, uint32_t seq, int64_t now_us, bool at_rest,
                             bool stop_latched, uint32_t checks_failed);

/* The host was heard (any order or a session open): the silence restarts. */
void drives_host_heard(int64_t now_us);

/* The button or the host's Estop engaged: cut every driver but J2, J3 and J5.
 * Not for a silent stop, which cuts nothing. */
void drives_on_stop(void);

/* Whether the host has been silent too long with a driver on, now. */
bool drives_host_silent(int64_t now_us);

/* ExecStatus.drives: the mask of drivers energised now. */
uint8_t drives_actual(void);

/* The last mask obeyed, lowered by a disarm under a stop. */
uint8_t drives_ordered(void);

#endif /* BARC_DRIVES_H */
