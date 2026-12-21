// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * pid.c — Generic discrete PID controller
 *
 * See pid.h for the algorithm and conventions.
 */

#include "pid.h"
#include <math.h>

void pid_init(pid_state_t *s, float kp, float ki, float kd, float output_max) {
    s->kp         = kp;
    s->ki         = ki;
    s->kd         = kd;
    s->output_max = output_max;
    s->integral   = 0.0f;
    s->prev_error = 0.0f;
}

void pid_reset(pid_state_t *s) {
    s->integral   = 0.0f;
    s->prev_error = 0.0f;
}

/* One PID step: see pid.h for the units and the anti-windup rule. */
float pid_update(pid_state_t *s, float error, float dt) {
    /* Proportional term */
    float u_p = s->kp * error;

    /* Integral term: uses the integral accumulated up to the previous sample */
    float u_i = s->ki * s->integral;

    /* Derivative term — zero if dt=0 or Kd=0 (avoids division by zero) */
    float u_d = (dt > 0.0f) ? s->kd * (error - s->prev_error) / dt : 0.0f;

    float u_unsat = u_p + u_i + u_d;

    /* Conditional anti-windup: accumulate the integral only while the output is
     * NOT saturated. Prevents the integral from growing during long moves and
     * causing overshoot when approaching the target. */
    if (fabsf(u_unsat) < s->output_max) {
        s->integral += error * dt;
    }

    s->prev_error = error;

    /* Saturate the output to +/-output_max */
    if (u_unsat >  s->output_max) return  s->output_max;
    if (u_unsat < -s->output_max) return -s->output_max;
    return u_unsat;
}
