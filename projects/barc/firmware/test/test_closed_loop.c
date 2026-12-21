// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * test_closed_loop.c - the PID and the backlash (central/main/closed_loop.c),
 * and the closed loop end to end: the step follower plus the PID on a
 * simulated joint that loses steps.
 */
#include <math.h>
#include <stdlib.h>

#include "closed_loop.h"
#include "step_follow.h"
#include "test_util.h"

#define DEG (M_PI / 180.0)
#define DT 0.02                                     /* the encoders' rate */

static arm_config_t cfg(void)
{
    arm_config_t c;
    arm_config_defaults(&c);
    for (int j = 0; j < 6; j++) {
        c.closed_loop[j] = 1;
    }
    return c;
}

static void test_pid_terms_and_clamp(void)
{
    arm_config_t c = cfg();
    c.pid_kp[0] = 2.0;
    c.pid_ki[0] = 0.0;
    c.pid_kd[0] = 0.0;
    closed_loop_configure(&c);
    CHECK(pid_enabled(0));
    /* Proportional: 0.1 rad off -> 0.2 rad/s. */
    CHECK(fabs(pid_update(0, 0.1, 0.0, DT) - 0.2) < 1e-12);
    /* Clamped to 20 % of max_vel. */
    const double max = c.pid_max_correction * c.max_vel[0];
    CHECK(fabs(pid_update(0, 10.0, 0.0, DT) - max) < 1e-12);
    CHECK(fabs(pid_update(0, -10.0, 0.0, DT) + max) < 1e-12);
    CHECK(fabs(pid_correction(0) + max) < 1e-12);

    /* Integral: grows with a constant error, not while clamped. */
    c.pid_kp[1] = 0.0;
    c.pid_ki[1] = 1.0;
    closed_loop_configure(&c);
    for (int k = 0; k < 50; k++) {                  /* 1 s at 0.1 rad */
        pid_update(1, 0.1, 0.0, DT);
    }
    CHECK(fabs(pid_correction(1) - 0.098) < 1e-9);   /* 49 steps integrated before the last */
    pid_reset(1);
    CHECK(pid_correction(1) == 0.0);
    for (int k = 0; k < 5000; k++) {                /* a long clamp: no windup */
        pid_update(1, 1.0, 0.0, DT);
    }
    /* Without anti-windup the integral would be 100 rad*s and hold the
     * output at the clamp for minutes; with it, 0.2 s the other way suffice. */
    double out = 0;
    for (int k = 0; k < 10; k++) {
        out = pid_update(1, -0.5, 0.0, DT);
    }
    CHECK(out < max - 0.05);

    /* Derivative: on the change of the error. */
    c.pid_ki[2] = 0.0;
    c.pid_kp[2] = 0.0;
    c.pid_kd[2] = 0.1;
    closed_loop_configure(&c);
    CHECK(pid_update(2, 0.0, 0.0, DT) == 0.0);      /* the first has no derivative */
    CHECK(fabs(pid_update(2, 0.01, 0.0, DT) - 0.1 * 0.01 / DT) < 1e-12);

    /* The deadband: 1.5 counts at the joint, or at the motor when the
     * encoder is there; nothing within it, the full P term outside. */
    const double count = 2.0 * M_PI / PID_ENCODER_COUNTS;
    c.pid_kp[4] = 2.0;
    c.encoder_on_motor[4] = 0;
    c.encoder_on_motor[5] = 1;
    c.reduction[5] = 10.0;
    closed_loop_configure(&c);
    CHECK(fabs(pid_deadband(4) - 1.5 * count) < 1e-12);
    CHECK(fabs(pid_deadband(5) - 0.15 * count) < 1e-12);
    CHECK(pid_update(4, 1.0 * count, 0.0, DT) == 0.0);   /* one count: the flicker */
    CHECK(pid_update(4, -1.4 * count, 0.0, DT) == 0.0);
    CHECK(pid_correction(4) == 0.0);
    CHECK(fabs(pid_update(4, 2.0 * count, 0.0, DT) - 4.0 * count) < 1e-12);

    /* Open loop configured: the joint is not enabled. */
    c.closed_loop[3] = 0;
    closed_loop_configure(&c);
    CHECK(!pid_enabled(3));
}

static void test_backlash(void)
{
    arm_config_t c = cfg();
    c.backlash_up_deg[0] = -0.5;                    /* lags 0.5 deg going up */
    c.backlash_down_deg[0] = 0.4;                   /* and 0.4 deg going down */
    closed_loop_configure(&c);
    backlash_reset();
    CHECK(backlash_offset(0, 0.0) == 0.0);          /* no way yet */
    CHECK(backlash_offset(0, 0.0001) == 0.0);       /* trembling: still none */
    CHECK(fabs(backlash_offset(0, 0.01) - 0.5 * DEG) < 1e-12);   /* up: lead it */
    CHECK(fabs(backlash_offset(0, 0.02) - 0.5 * DEG) < 1e-12);
    /* A small step back is not a reversal; a real one is. */
    CHECK(fabs(backlash_offset(0, 0.0199) - 0.5 * DEG) < 1e-12);
    CHECK(fabs(backlash_offset(0, 0.015) + 0.4 * DEG) < 1e-12);  /* down */
    CHECK(fabs(backlash_offset(0, 0.0153) + 0.4 * DEG) < 1e-12); /* from its lowest */
    CHECK(fabs(backlash_offset(0, 0.016) - 0.5 * DEG) < 1e-12);  /* up again */
    backlash_reset();
    CHECK(backlash_offset(0, 1.0) == 0.0);
}

/* End to end: a joint that loses 10 % of its steps. Open loop it falls
 * behind; closed loop the PID brings the encoder onto the setpoint. */
static double run_jump(bool closed, bool against_steps, double *peak);

static double run(bool closed)
{
    arm_config_t c = cfg();
    c.closed_loop[1] = closed;
    c.pid_kp[1] = 5.0;
    c.pid_ki[1] = 2.0;
    closed_loop_configure(&c);
    step_follow_init(&c);
    int32_t count[6] = {0};
    double motor_rad = 0.0, acc = 0.0;              /* where the joint really is */
    double rate[6], target[6] = {0};
    const double tick = 0.002;
    double corr[6] = {0};
    for (int k = 0; k < 4000; k++) {                /* 8 s */
        const double t = k * tick;
        target[1] = t < 2.0 ? 0.25 * t * t / 2.0 * 0.5 : 0.25;  /* a slow move, then hold */
        if (target[1] > 0.25) {
            target[1] = 0.25;
        }
        if (k % 10 == 0 && closed) {                /* a reading every 20 ms */
            const double ref = pid_reference(step_follow_rad_of(1, count[1]),
                                             step_follow_shift_rad(1), 0.0);
            corr[1] = pid_update(1, ref, motor_rad, 10 * tick);
        }
        step_follow_tick_corrected(count, target, corr, tick, rate);
        acc += rate[1] * tick;
        const double whole = trunc(acc);
        count[1] += (int32_t)whole;
        acc -= whole;
        motor_rad += 0.9 * whole / step_follow_steps_per_rad(1);   /* 10 % lost */
    }
    return fabs(target[1] - motor_rad);
}

/* A 5 deg jump on a joint that loses no steps but lags the steps a little
 * (it follows them through a 50 ms first order, as a belt and an inertia do).
 * Against the setpoint, the lag is integrated and the joint goes past;
 * against the steps, it arrives. Returns the end error; *peak the most past. */
static double run_jump(bool closed, bool against_steps, double *peak)
{
    arm_config_t c = cfg();
    c.closed_loop[1] = closed;
    c.pid_kp[1] = 2.0;
    c.pid_ki[1] = 0.0;
    closed_loop_configure(&c);
    step_follow_init(&c);
    int32_t count[6] = {0};
    double joint = 0.0, acc = 0.0, rate[6], target[6] = {0}, corr[6] = {0};
    const double tick = 0.002, jump = 5.0 * DEG, lag = 0.05;
    *peak = 0.0;
    for (int k = 0; k < 2000; k++) {                /* 4 s */
        target[1] = k * tick < 0.5 ? 0.0 : jump;
        if (k % 10 == 0 && closed) {
            const double ref = against_steps
                ? pid_reference(step_follow_rad_of(1, count[1]), step_follow_shift_rad(1), 0.0)
                : target[1];
            corr[1] = pid_update(1, ref, joint, 10 * tick);
        }
        step_follow_tick_corrected(count, target, corr, tick, rate);
        acc += rate[1] * tick;
        const double whole = trunc(acc);
        count[1] += (int32_t)whole;
        acc -= whole;
        joint += (step_follow_rad_of(1, count[1]) - joint) * tick / lag;
        if (joint - jump > *peak) {
            *peak = joint - jump;
        }
    }
    return fabs(jump - joint);
}

static void test_jump_does_not_wind_up(void)
{
    double peak_setpoint, peak_steps;
    run_jump(true, false, &peak_setpoint);
    const double end = run_jump(true, true, &peak_steps);
    CHECK(peak_setpoint > 2.0 * DEG);               /* against the setpoint the lag is integrated: 3.3 deg past */
    /* Against the steps: what is left is the joint's own lag behind the
     * steps (here 50 ms; kp x lag x jump = 0.5 deg at most), a fraction of
     * the overshoot above. */
    CHECK(peak_steps < 0.5 * DEG);
    CHECK(peak_steps < peak_setpoint / 5.0);
    CHECK(end < 0.15 * DEG);
}

static void test_closed_loop_catches_lost_steps(void)
{
    const double open = run(false), closed = run(true);
    CHECK(open > 0.02);                             /* 10 % of 0.25 rad */
    CHECK(closed < 0.15 * DEG);                     /* within the deadband, 0.13 deg */
}

int main(void)
{
    test_pid_terms_and_clamp();
    test_backlash();
    test_closed_loop_catches_lost_steps();
    test_jump_does_not_wind_up();
    return TEST_RESULT();
}
