// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * pid.h — Generic discrete PID controller (Backward Euler + anti-windup)
 *
 * Stateless module: each joint instantiates its own pid_state_t.
 * Output is RPM (signed float); input is the position error in steps (float).
 *
 * Integration: Backward Euler  -> I[k] = I[k-1] + e[k]*dt
 * Anti-windup: conditional      -> integrate only while the output is not saturated
 * Derivative:  difference       -> u_d = Kd*(e[k]-e[k-1])/dt  (Kd = 0 by default)
 *
 * dt: actual duration of the previous RMT chunk [s].
 */

#pragma once
#include <stdint.h>

typedef struct {
    float kp;          /* proportional gain [RPM/step]       */
    float ki;          /* integral gain     [RPM/(step*s)]   */
    float kd;          /* derivative gain   [RPM*s/step]     */
    float output_max;  /* saturation limit  [RPM]            */
    float integral;    /* integral accumulator [step*s]      */
    float prev_error;  /* error at k-1         [steps]       */
} pid_state_t;

/* Initialize the instance and clear the internal state.
 * output_max: maximum output speed [RPM], typically VEL_MAX_RPM. */
void  pid_init  (pid_state_t *s, float kp, float ki, float kd, float output_max);

/* Clear the integral and previous error without changing the gains.
 * Call when entering the deadband or switching mode. */
void  pid_reset (pid_state_t *s);

/* Compute the PID output and update the internal state.
 * error [steps] = target_steps - actual_steps
 * dt    [s]     = actual duration of the previous chunk (>0)
 * Returns signed RPM: positive = DIR_CW, negative = DIR_CCW. */
float pid_update(pid_state_t *s, float error, float dt);
