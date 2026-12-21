// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * arm_checks.c - the arming checklist (arm_checks.h).
 */
#include <math.h>

#include "arm_checks.h"
#include "arm_default.h"
#include "contract.h"

#define ALL_JOINTS ((uint8_t)((1u << ARM_JOINT_COUNT) - 1u))

/* Tests each check in turn and sets its bit when it fails. */
uint32_t arm_checks(const arm_checks_in_t *in)
{
    uint32_t failed = 0;
    if (!in->link_up) {
        failed |= CONTRACT_CHECK_CAN;
    }
    if (!in->node_compatible) {
        failed |= CONTRACT_CHECK_NODE;
    }
    if ((in->encoders_valid & ALL_JOINTS) != ALL_JOINTS) {
        failed |= CONTRACT_CHECK_ENCODERS;
    }
    if (!in->drivers_as_ordered) {
        failed |= CONTRACT_CHECK_DRIVERS;
    }
    if (!in->tilt_known || !(fabs(in->tilt_deg) <= in->tilt_warn_deg)) {
        failed |= CONTRACT_CHECK_TILT;
    }
    if (!in->config_valid) {
        failed |= CONTRACT_CHECK_CONFIG;
    }
    if (in->stop_latched) {
        failed |= CONTRACT_CHECK_STOP;
    }
    return failed;
}
