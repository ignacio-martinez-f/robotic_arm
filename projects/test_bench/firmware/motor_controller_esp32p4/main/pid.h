// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * pid.h — Generic discrete PID controller (rectangular integration + anti-windup)
 *
 * The module has no global state: each joint owns a pid_state_t, which holds
 * the integral and the previous error, and passes it to every call.
 * Output is RPM (signed float); input is the position error in steps (float).
 *
 * Integration: I[k] = I[k-1] + e[k]*dt, added after the output is computed, so
 *              the output of sample k uses the integral up to k-1
 * Anti-windup: conditional      -> integrate only while the output is not saturated
 * Derivative:  difference       -> u_d = Kd*(e[k]-e[k-1])/dt  (Kd = 0 in
 *              motor_init until main.c sets the gains)
 *
 * dt: time between two calls [s]. motor.c calls it once per control tick and
 * passes CTRL_TS_S (0.020 s).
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

/* Initialize the instance and clear the internal state. Called by motor_init
 * and again by motor_set_pid_gains.
 * output_max: maximum output speed [RPM], typically VEL_MAX_RPM. */
void  pid_init  (pid_state_t *s, float kp, float ki, float kd, float output_max);

/* Clear the integral and previous error without changing the gains.
 * Called by motor.c when entering the deadband, changing mode or target. */
void  pid_reset (pid_state_t *s);

/* Compute the PID output and update the internal state. Called once per
 * control tick while the position state machine is in its PID state.
 * error [steps] = target_steps - actual_steps
 * dt    [s]     = time since the previous call (>0); motor.c passes CTRL_TS_S
 * Returns signed RPM: positive = DIR_CW, negative = DIR_CCW. */
float pid_update(pid_state_t *s, float error, float dt);
