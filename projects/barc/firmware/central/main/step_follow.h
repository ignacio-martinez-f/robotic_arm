// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * step_follow.h - from the joints' target angles to each driver's step rate,
 * with an optional closed-loop correction. Pure logic, no board header: the host
 * tests compile it (test/test_step_follow.c); hw_stepper.c turns the rates
 * into MCPWM periods and counts the pulses.
 *
 * FOLLOWING. Every tick (PLAYER_TICK_US) the player gives each joint's
 * target angle; the target becomes a step count (ARM_STEPS_PER_REV x
 * ARM_REDUCTION / 2 pi, times ARM_DIRECTION), and the rate is the one that
 * reaches that count by the next tick from the count already emitted. In
 * open loop the position is the count of steps sent: a rate computed from
 * counts never drifts. The rate is limited to the joint's velocity limit
 * (ARM_FOLLOW_VEL_MARGIN over it, to catch up) and its change per tick to
 * ARM_FOLLOW_ACCEL_FACTOR times the acceleration limit, and never above the
 * speed it can still stop at the target from (sqrt(2 a d)): the trajectory
 * already respects the limits; this guards against a jump, which it then
 * reaches without overshooting. A still target within half a step is
 * reached: the rate is 0 there (the counts are whole steps).
 *
 * THE EMERGENCY BRAKE. Each joint on its own, not
 * along the path: its rate falls to 0 at its maximum deceleration
 * (ARM_ESTOP_ACCEL), whatever the target says. When every rate is 0 the
 * caller cuts the drivers it cuts (all but J2, J3 and J5; none for a silent
 * stop).
 */
#ifndef BARC_STEP_FOLLOW_H
#define BARC_STEP_FOLLOW_H

#include <stdbool.h>
#include <stdint.h>

#include "arm_config.h"

#define STEP_JOINTS ARM_JOINT_COUNT

/* Take the configuration (the active one: arm_config.h) and start still.
 * Called again with the arm disarmed when a new one is saved. */
void step_follow_init(const arm_config_t *c);

/* Steps per radian of joint `j` (0-based), with its direction's sign. */
double step_follow_steps_per_rad(int j);

/* The count that stands for joint `j`'s angle `rad`, and the angle [rad] a
 * count stands for. */
int32_t step_follow_count_of(int j, double rad);
double step_follow_rad_of(int j, int32_t count);

/* Every rate to 0 at once (still): at boot and after arming, when the
 * counts have been set to where the encoders say the joints are. */
void step_follow_still(void);

/* One tick of following: the counts emitted so far, the targets [rad], the
 * tick `dt` [s]. Writes each joint's rate (steps/s, signed). */
void step_follow_tick(const int32_t count[STEP_JOINTS], const double target_rad[STEP_JOINTS],
                      double dt, double rate_out[STEP_JOINTS]);

/* The same, closed loop: `correction`[j] (rad/s, the PID's) moves the target
 * the steps aim at; it accumulates (step_follow_shift_rad) until
 * step_follow_still or step_follow_init. A joint in open loop passes 0. */
void step_follow_tick_corrected(const int32_t count[STEP_JOINTS],
                                const double target_rad[STEP_JOINTS],
                                const double correction[STEP_JOINTS], double dt,
                                double rate_out[STEP_JOINTS]);

/* How far the closed loop has moved joint `j`'s steps from its target [rad]. */
double step_follow_shift_rad(int j);

/* Joint `j`'s steps stand at `count` and its target is `target_rad`: the shift
 * becomes their difference, so the steps aim where they already are (after
 * step_follow_still, which zeroes every shift). */
void step_follow_shift_to(int j, int32_t count, double target_rad);

/* One tick of the emergency brake, `dt` [s]. Writes the rates (steps/s);
 * true once every joint is still. */
bool step_follow_brake(double dt, double rate_out[STEP_JOINTS]);

/* The rate of joint `j` at the last tick (steps/s). Used by the host tests
 * only. */
double step_follow_rate(int j);

#endif /* BARC_STEP_FOLLOW_H */
