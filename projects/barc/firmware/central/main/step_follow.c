// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * step_follow.c - joint targets to step rates, and the emergency brake
 * (step_follow.h).
 */
#include <math.h>

#include "step_follow.h"

#define TWO_PI 6.283185307179586

/* Per joint: the configuration in steps, the last rates and the closed
 * loop's shift. */
static struct {
    double spr[STEP_JOINTS];        /* steps per rad, signed */
    double vmax[STEP_JOINTS];       /* steps/s */
    double amax[STEP_JOINTS];       /* steps/s^2, following */
    double brake[STEP_JOINTS];      /* steps/s^2, the emergency */
    double rate[STEP_JOINTS];       /* steps/s, the last tick's */
    double last_target[STEP_JOINTS]; /* the last tick's target, steps (not rounded) */
    double shift[STEP_JOINTS];      /* steps: the closed loop's corrections, integrated */
    bool   have_last;               /* last_target stands for something */
} S;

/* Converts the configuration to steps and starts still. */
void step_follow_init(const arm_config_t *c)
{
    for (int j = 0; j < STEP_JOINTS; j++) {
        const double per_rad = (double)c->steps_per_rev[j] * c->reduction[j] / TWO_PI;
        S.spr[j] = per_rad * (c->direction[j] < 0 ? -1.0 : 1.0);
        S.vmax[j] = c->max_vel[j] * c->follow_vel_margin * per_rad;
        S.amax[j] = c->max_accel[j] * c->follow_accel_factor * per_rad;
        S.brake[j] = c->estop_accel[j] * per_rad;
        S.rate[j] = 0.0;
        S.shift[j] = 0.0;
    }
    S.have_last = false;
}

double step_follow_steps_per_rad(int j)
{
    return S.spr[j];
}

int32_t step_follow_count_of(int j, double rad)
{
    return (int32_t)lround(rad * S.spr[j]);
}

double step_follow_rad_of(int j, int32_t count)
{
    return (double)count / S.spr[j];
}

void step_follow_still(void)
{
    for (int j = 0; j < STEP_JOINTS; j++) {
        S.rate[j] = 0.0;
        S.shift[j] = 0.0;
    }
    S.have_last = false;
}

/* `v` clamped to [lo, hi]. */
static double limit(double v, double lo, double hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

/* Following without a correction: the closed-loop tick with zeros. */
void step_follow_tick(const int32_t count[STEP_JOINTS], const double target_rad[STEP_JOINTS],
                      double dt, double rate_out[STEP_JOINTS])
{
    static const double none[STEP_JOINTS] = {0};
    step_follow_tick_corrected(count, target_rad, none, dt, rate_out);
}

double step_follow_shift_rad(int j)
{
    return S.shift[j] / S.spr[j];
}

void step_follow_shift_to(int j, int32_t count, double target_rad)
{
    S.shift[j] = (double)count - target_rad * S.spr[j];
}

/* One tick of following for every joint: feeds the target's speed forward,
 * adds what is left to make up within the stopping limit, and bounds the
 * rate by the velocity limit and its change per tick. */
void step_follow_tick_corrected(const int32_t count[STEP_JOINTS],
                                const double target_rad[STEP_JOINTS],
                                const double correction[STEP_JOINTS], double dt,
                                double rate_out[STEP_JOINTS])
{
    for (int j = 0; j < STEP_JOINTS; j++) {
        /* The closed loop moves the target the steps aim at, at the PID's
         * speed: the steps then follow it like any target, within the same
         * limits, and never fight the correction. */
        S.shift[j] += correction[j] * S.spr[j] * dt;
        const double target = target_rad[j] * S.spr[j] + S.shift[j];
        /* The target's own speed, fed forward (within the limit: a jump is
         * not a speed), and what is left to make up beyond it, no faster
         * than it can still stop from: after a jump it arrives instead of
         * overshooting. */
        const double vt = S.have_last
            ? limit((target - S.last_target[j]) / dt, -S.vmax[j], S.vmax[j]) : 0.0;
        S.last_target[j] = target;
        const double excess = target - (double)count[j] - vt * dt;
        /* Braking a*dt a tick from v covers v^2/2a + v*dt/2 (this tick
         * included): the speed that covers exactly `excess`. */
        const double half = S.amax[j] * dt / 2.0;
        const double cap = sqrt(half * half + 2.0 * S.amax[j] * fabs(excess)) - half;
        double r = vt + limit(excess / dt, -cap, cap);
        /* A still target within half a step is reached: the counts are whole
         * steps, and without this the joint would dither around a fractional
         * target and never read as still. */
        if (vt == 0.0 && correction[j] == 0.0 && fabs(target - (double)count[j]) < 0.5) {
            r = 0.0;
        }
        r = limit(r, -S.vmax[j], S.vmax[j]);
        const double dv = S.amax[j] * dt;
        r = limit(r, S.rate[j] - dv, S.rate[j] + dv);
        S.rate[j] = r;
        rate_out[j] = r;
    }
    S.have_last = true;
}

/* One tick of the emergency brake: each rate falls toward 0 at the joint's
 * own deceleration. True when all are 0. */
bool step_follow_brake(double dt, double rate_out[STEP_JOINTS])
{
    bool still = true;
    for (int j = 0; j < STEP_JOINTS; j++) {
        const double dv = S.brake[j] * dt;
        double r = S.rate[j];
        if (fabs(r) <= dv) {
            r = 0.0;
        } else {
            r -= r > 0.0 ? dv : -dv;
            still = false;
        }
        S.rate[j] = r;
        rate_out[j] = r;
    }
    return still;
}

double step_follow_rate(int j)
{
    return S.rate[j];
}
