// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * test_step_follow.c - the step follower and the emergency brake
 * (central/main/step_follow.c), with a simulated driver that emits exactly
 * the rate it is given.
 */
#include <math.h>
#include <stdlib.h>

#include "arm_config.h"
#include "step_follow.h"
#include "test_util.h"

#define TWO_PI 6.283185307179586
#define DT 0.002

static const double VMAX[6]  = ARM_JOINT_MAX_VEL;
static const double ESTOP[6] = ARM_ESTOP_ACCEL;

/* The driver: whole steps out of a fractional accumulator. */
static double acc[6];
static int32_t count[6];

static void emit(const double rate[6])
{
    for (int j = 0; j < 6; j++) {
        acc[j] += rate[j] * DT;
        const double whole = trunc(acc[j]);
        count[j] += (int32_t)whole;
        acc[j] -= whole;
    }
}

static void reset(void)
{
    arm_config_t c;
    arm_config_defaults(&c);
    step_follow_init(&c);
    for (int j = 0; j < 6; j++) {
        acc[j] = 0.0;
        count[j] = 0;
    }
}

static void test_steps_per_rad(void)
{
    reset();
    /* J4's PG27 exactly: 1600 x (26 + 103/121) / 2 pi. */
    CHECK(fabs(step_follow_steps_per_rad(3) - 1600.0 * (26.0 + 103.0 / 121.0) / TWO_PI) < 1e-9);
    /* J2 at its default reduction (measured on the arm, not a round 20). */
    const double red[6] = ARM_REDUCTION;
    CHECK(fabs(step_follow_steps_per_rad(1) - 1600.0 * red[1] / TWO_PI) < 1e-9);
    CHECK(step_follow_count_of(1, TWO_PI / red[1]) == 1600);  /* one motor turn */
    CHECK(fabs(step_follow_rad_of(1, 1600) - TWO_PI / red[1]) < 1e-12);
}

/* A slow ramp (within the limits): the count follows it within a step or two. */
static void test_follows_a_ramp(void)
{
    reset();
    double target[6] = {0};
    double rate[6];
    double worst = 0.0;
    for (int k = 1; k <= 1000; k++) {             /* 2 s */
        for (int j = 0; j < 6; j++) {
            target[j] = 0.25 * VMAX[j] * (k * DT) * (k * DT) / 2.0;   /* gentle */
        }
        step_follow_tick(count, target, DT, rate);
        emit(rate);
        for (int j = 0; j < 6; j++) {
            double lag = fabs((double)(step_follow_count_of(j, target[j]) - count[j]));
            if (k > 10 && lag > worst) {
                if (lag > 2.0) {
                    fprintf(stderr, "  ramp: J%d tick %d lag %.0f\n", j + 1, k, lag);
                }
                worst = lag;
            }
        }
    }
    CHECK(worst <= 2.0);
}

/* A jump in the target: the rate never passes the margin over vmax, nor
 * changes faster than the factor over amax. */
static void test_a_jump_is_limited(void)
{
    reset();
    double target[6] = {1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
    double rate[6], prev[6] = {0};
    const double amax[6] = ARM_JOINT_MAX_ACCEL;
    for (int k = 0; k < 3000; k++) {
        step_follow_tick(count, target, DT, rate);
        for (int j = 0; j < 6; j++) {
            const double spr = step_follow_steps_per_rad(j);
            CHECK(fabs(rate[j]) <= VMAX[j] * ARM_FOLLOW_VEL_MARGIN * spr + 1e-6);
            CHECK(fabs(rate[j] - prev[j]) <= amax[j] * ARM_FOLLOW_ACCEL_FACTOR * spr * DT + 1e-6);
            prev[j] = rate[j];
        }
        emit(rate);
        for (int j = 0; j < 6; j++) {
            CHECK(count[j] <= step_follow_count_of(j, 1.0) + 2);   /* no overshoot */
        }
    }
    /* And it got there. */
    for (int j = 0; j < 6; j++) {
        CHECK(abs(step_follow_count_of(j, 1.0) - count[j]) <= 2);
    }
}

/* The emergency brake: from full speed, each joint stops on its own at its
 * own deceleration, ignoring the target; then it stays still. */
static void test_the_emergency_brake(void)
{
    reset();
    double target[6] = {0};
    double rate[6];
    /* Get to cruising speed. */
    for (int k = 0; k < 5000; k++) {
        for (int j = 0; j < 6; j++) {
            target[j] += VMAX[j] * DT;
        }
        step_follow_tick(count, target, DT, rate);
        emit(rate);
    }
    double v0[6];
    for (int j = 0; j < 6; j++) {
        v0[j] = step_follow_rate(j);
        CHECK(v0[j] > 0.9 * VMAX[j] * step_follow_steps_per_rad(j));
    }
    int ticks = 0;
    int still_at[6] = {0};
    bool done = false;
    while (!done && ticks < 100000) {
        done = step_follow_brake(DT, rate);
        ticks++;
        for (int j = 0; j < 6; j++) {
            CHECK(rate[j] >= 0.0);                  /* never reverses */
            if (rate[j] == 0.0 && !still_at[j]) {
                still_at[j] = ticks;
            }
        }
        emit(rate);
    }
    CHECK(done);
    for (int j = 0; j < 6; j++) {
        /* v0 / a, in ticks, give or take one. */
        const double expect = v0[j] / (ESTOP[j] * step_follow_steps_per_rad(j)) / DT;
        CHECK(fabs(still_at[j] - expect) <= 1.5);
    }
    /* Still means still. */
    CHECK(step_follow_brake(DT, rate));
    for (int j = 0; j < 6; j++) {
        CHECK(rate[j] == 0.0);
    }
}

/* Backwards as well: the brake takes the sign. */
static void test_the_brake_backwards(void)
{
    reset();
    double target[6] = {-0.5, -0.5, -0.5, -0.5, -0.5, -0.5};
    double rate[6];
    for (int k = 0; k < 50; k++) {
        step_follow_tick(count, target, DT, rate);
        emit(rate);
    }
    CHECK(step_follow_rate(0) < 0.0);
    while (!step_follow_brake(DT, rate)) {
        for (int j = 0; j < 6; j++) {
            CHECK(rate[j] <= 0.0);
        }
    }
}

/* A still target between two steps: the joint settles, the rate is 0 and
 * stays 0 (no dither around a fractional count). */
static void test_still_target_settles(void)
{
    reset();
    double target[6], rate[6];
    for (int j = 0; j < 6; j++) {
        target[j] = 100.37 / step_follow_steps_per_rad(j);   /* 100.37 steps */
    }
    for (int k = 0; k < 3000; k++) {
        step_follow_tick(count, target, DT, rate);
        emit(rate);
    }
    for (int k = 0; k < 500; k++) {
        step_follow_tick(count, target, DT, rate);
        emit(rate);
        for (int j = 0; j < 6; j++) {
            CHECK(rate[j] == 0.0);
            CHECK(count[j] == 100);
        }
    }
}

/* Following starts again with the steps off from the setpoint (the closed
 * loop's pull against gravity, 2026-12-15): shifted to where the steps
 * stand, nothing moves, and the shift reads their difference. Without the
 * shift the steps would make up the whole difference. */
static void test_shift_keeps_the_steps(void)
{
    reset();
    double target[6], none[6] = {0}, rate[6];
    for (int j = 0; j < 6; j++) {
        count[j] = 300 + 50 * j;                     /* where the steps stand */
        target[j] = step_follow_rad_of(j, count[j]) - 0.05;   /* the encoder */
        step_follow_shift_to(j, count[j], target[j]);
        CHECK(fabs(step_follow_shift_rad(j) - 0.05) < 1e-9);
    }
    for (int k = 0; k < 500; k++) {
        step_follow_tick_corrected(count, target, none, DT, rate);
        emit(rate);
        for (int j = 0; j < 6; j++) {
            CHECK(rate[j] == 0.0);
            CHECK(count[j] == 300 + 50 * j);
        }
    }
    /* The same start without the shift: the steps leave. */
    step_follow_still();
    for (int k = 0; k < 500; k++) {
        step_follow_tick_corrected(count, target, none, DT, rate);
        emit(rate);
    }
    for (int j = 0; j < 6; j++) {
        CHECK(count[j] != 300 + 50 * j);
    }
}

int main(void)
{
    test_shift_keeps_the_steps();
    test_still_target_settles();
    test_steps_per_rad();
    test_follows_a_ramp();
    test_a_jump_is_limited();
    test_the_emergency_brake();
    test_the_brake_backwards();
    return TEST_RESULT();
}
