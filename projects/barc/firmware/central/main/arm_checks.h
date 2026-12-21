// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * arm_checks.h - the arming checklist: what ExecStatus.checks_failed reports
 * and what refuses turning drivers on (drives_order). Pure logic: the host
 * tests compile it (test/test_arm_checks.c).
 *
 * | Check (contract.h)  | Fails when                                         |
 * |---------------------|----------------------------------------------------|
 * | CHECK_CAN           | the link with the node is down (central_link)      |
 * | CHECK_NODE          | the node is of another CAN protocol, or never heard |
 * | CHECK_ENCODERS      | an encoder does not read                           |
 * | CHECK_DRIVERS       | the 74HC595 does not hold the mask ordered         |
 * | CHECK_TILT          | the tilt is past tilt_warn, or the MPU fails       |
 * | CHECK_CONFIG        | the flash block was bad or old, until saved again  |
 * | CHECK_STOP          | a stop is latched                                  |
 *
 * New checks take a new bit (ExecStatus.checks_failed): the layout of the
 * message does not change.
 */
#ifndef BARC_ARM_CHECKS_H
#define BARC_ARM_CHECKS_H

#include <stdbool.h>
#include <stdint.h>

/* What the checklist looks at, gathered by the caller (arm_hw.c, checks_now). */
typedef struct {
    bool    link_up;            /* central_link_up() */
    bool    node_compatible;    /* the node heard, on our CAN protocol */
    uint8_t encoders_valid;     /* bit j: joint j reads */
    bool    drivers_as_ordered; /* the 595's outputs are the mask ordered */
    bool    tilt_known;         /* the MPU reads */
    double  tilt_deg;           /* the larger of |roll|, |pitch| */
    double  tilt_warn_deg;      /* the configuration's tilt_warn */
    bool    config_valid;       /* the flash block read well (config_store_faulty() is false) */
    bool    stop_latched;       /* the player holds a stop */
} arm_checks_in_t;

/* The failing checks for the inputs `in`: CONTRACT_CHECK_* bits, 0 when all
 * pass. */
uint32_t arm_checks(const arm_checks_in_t *in);

#endif /* BARC_ARM_CHECKS_H */
