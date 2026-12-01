/*
 * step_follow.c - joint targets to step rates, and the emergency brake
 * (step_follow.h).
 */
#include <math.h>

#include "step_follow.h"

#define TWO_PI 6.283185307179586

static const int    SPR[STEP_JOINTS]   = ARM_STEPS_PER_REV;
static const double RED[STEP_JOINTS]   = ARM_REDUCTION;
static const int    DIRS[STEP_JOINTS]  = ARM_DIRECTION;
static const double VMAX[STEP_JOINTS]  = ARM_JOINT_MAX_VEL;
static const double AMAX[STEP_JOINTS]  = ARM_JOINT_MAX_ACCEL;
static const double ESTOP[STEP_JOINTS] = ARM_ESTOP_ACCEL;

static struct {
    double spr[STEP_JOINTS];        /* steps per rad, signed */
    double vmax[STEP_JOINTS];       /* steps/s */
    double amax[STEP_JOINTS];       /* steps/s^2, following */
    double brake[STEP_JOINTS];      /* steps/s^2, the emergency */
    double rate[STEP_JOINTS];       /* steps/s, the last tick's */
    double last_target[STEP_JOINTS]; /* the last tick's target, steps (not rounded) */
    bool   have_last;               /* last_target stands for something */
} S;

void step_follow_init(void)
{
    for (int j = 0; j < STEP_JOINTS; j++) {
        const double per_rad = (double)SPR[j] * RED[j] / TWO_PI;
        S.spr[j] = per_rad * (DIRS[j] < 0 ? -1.0 : 1.0);
        S.vmax[j] = VMAX[j] * ARM_FOLLOW_VEL_MARGIN * per_rad;
        S.amax[j] = AMAX[j] * ARM_FOLLOW_ACCEL_FACTOR * per_rad;
        S.brake[j] = ESTOP[j] * ARM_ESTOP_ACCEL_FRACTION * per_rad;
        S.rate[j] = 0.0;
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
    }
    S.have_last = false;
}

static double limit(double v, double lo, double hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

void step_follow_tick(const int32_t count[STEP_JOINTS], const double target_rad[STEP_JOINTS],
                      double dt, double rate_out[STEP_JOINTS])
{
    for (int j = 0; j < STEP_JOINTS; j++) {
        const double target = target_rad[j] * S.spr[j];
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
        r = limit(r, -S.vmax[j], S.vmax[j]);
        const double dv = S.amax[j] * dt;
        r = limit(r, S.rate[j] - dv, S.rate[j] + dv);
        S.rate[j] = r;
        rate_out[j] = r;
    }
    S.have_last = true;
}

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
