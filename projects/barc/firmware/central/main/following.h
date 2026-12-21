// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * following.h - a joint that does not follow its order: a silent stop,
 * STOP_FOLLOWING, with the joint named in the log. Pure logic: the host tests compile it (test/test_following.c).
 *
 * Each tick the caller gives, per joint, the angle ordered (the steps sent,
 * step_follow_rad_of) and the angle measured (joint_unwrap). A joint is
 * WATCHED only while its driver is on, its encoder reads and its zero is
 * saved (without a zero the measured angle means nothing). A watched joint
 * apart from its order by more than its following_limit (degrees) for
 * ARM_FOLLOWING_TIME_MS in a row trips the monitor; it stays tripped (the
 * first joint that tripped) until following_reset, which the arming and the
 * release of the host stop call (arm_hw.c).
 */
#ifndef BARC_FOLLOWING_H
#define BARC_FOLLOWING_H

#include <stdbool.h>
#include <stdint.h>

#include "arm_config.h"

/* Takes the limits from the configuration `c` (following_limit_deg,
 * following_time_ms). */
void following_configure(const arm_config_t *c);

/* Clears every joint's timer and the tripped joint. */
void following_reset(void);

/* One tick. `ordered_rad` and `measured_rad` are the angles per joint [rad];
 * `watch`: bit j = joint j watched; `now_ms` is the tick's time [ms]. Returns
 * the joint that tripped, 1-based, the tick it trips; 0 otherwise (also once
 * tripped). */
int following_tick(const double ordered_rad[ARM_JOINT_COUNT],
                   const double measured_rad[ARM_JOINT_COUNT], uint8_t watch, uint32_t now_ms);

/* The joint that tripped, 1-based, or 0. Used by the host tests only. */
int following_tripped(void);

/* How far joint `j` (0-based) is from its order [rad], at the last tick. */
double following_error(int j);

#endif /* BARC_FOLLOWING_H */
