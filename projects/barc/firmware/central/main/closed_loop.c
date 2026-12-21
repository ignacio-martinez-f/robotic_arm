// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * closed_loop.c - the PID and the backlash (closed_loop.h).
 */
#include <math.h>

#include "closed_loop.h"

#define DEG (M_PI / 180.0)

/* Per joint: the PID's configuration and state, and the backlash's. */
static struct {
    bool   enabled;
    double kp, ki, kd, max;      /* max: rad/s */
    double band;                 /* rad at the joint: no correction within it */
    double integral, last_e, out;
    bool   has_last;
    double up, down;             /* rad: the output's error going up / down */
    int    dir;                  /* +1 up, -1 down, 0 not yet */
    double turn;                 /* the setpoint where the direction was last set */
} C[CL_JOINTS];

/* Converts the configuration into the module's units (rad, rad/s) and resets
 * every PID. */
void closed_loop_configure(const arm_config_t *c)
{
    for (int j = 0; j < CL_JOINTS; j++) {
        C[j].enabled = c->closed_loop[j] != 0;
        C[j].kp = c->pid_kp[j];
        C[j].ki = c->pid_ki[j];
        C[j].kd = c->pid_kd[j];
        C[j].max = c->pid_max_correction * c->max_vel[j];
        const double count = 2.0 * M_PI / PID_ENCODER_COUNTS;
        const double red = c->reduction[j] > 0.0 ? c->reduction[j] : 1.0;
        C[j].band = PID_DEADBAND_COUNTS * count / (c->encoder_on_motor[j] ? red : 1.0);
        C[j].up = c->backlash_up_deg[j] * DEG;
        C[j].down = c->backlash_down_deg[j] * DEG;
        pid_reset(j);
    }
}

double pid_reference(double steps_rad, double shift_rad, double backlash_rad)
{
    return steps_rad - shift_rad - backlash_rad;
}

double pid_deadband(int j)
{
    return C[j].band;
}

bool pid_enabled(int j)
{
    return C[j].enabled;
}

void pid_reset(int j)
{
    C[j].integral = 0.0;
    C[j].last_e = 0.0;
    C[j].out = 0.0;
    C[j].has_last = false;
}

/* The PID step: zero inside the deadband, otherwise kp e + ki S + kd de/dt
 * clamped to the maximum correction. */
double pid_update(int j, double setpoint, double measured, double dt)
{
    const double e = setpoint - measured;
    if (fabs(e) < C[j].band) {
        /* Within the encoder's flicker: still. The error is kept for the
         * derivative of the next reading outside the band. */
        C[j].last_e = e;
        C[j].has_last = true;
        C[j].out = 0.0;
        return 0.0;
    }
    const double d = (C[j].has_last && dt > 0.0) ? (e - C[j].last_e) / dt : 0.0;
    const double raw = C[j].kp * e + C[j].ki * C[j].integral + C[j].kd * d;
    /* Anti-windup: the integral grows only while the output is not clamped,
     * or when this error takes it back off the clamp (else it would stay
     * stuck there with the error already reversed). */
    if (dt > 0.0 && (fabs(raw) < C[j].max || e * raw < 0.0)) {
        C[j].integral += e * dt;
    }
    C[j].last_e = e;
    C[j].has_last = true;
    C[j].out = raw > C[j].max ? C[j].max : raw < -C[j].max ? -C[j].max : raw;
    return C[j].out;
}

double pid_correction(int j)
{
    return C[j].out;
}

void backlash_reset(void)
{
    for (int j = 0; j < CL_JOINTS; j++) {
        C[j].dir = 0;
        C[j].turn = 0.0;
    }
}

/* Follows the direction the setpoint moves (with a hysteresis) and returns
 * minus the output's error of that direction; 0 until a direction is seen. */
double backlash_offset(int j, double setpoint)
{
    if (C[j].dir == 0) {
        C[j].turn = setpoint;
        C[j].dir = 2;                               /* seen once, no way yet */
        return 0.0;
    }
    const double moved = setpoint - C[j].turn;
    if (C[j].dir == 2) {
        if (moved > BACKLASH_HYSTERESIS_RAD) {
            C[j].dir = 1;
        } else if (moved < -BACKLASH_HYSTERESIS_RAD) {
            C[j].dir = -1;
        } else {
            return 0.0;
        }
        C[j].turn = setpoint;
    } else if (C[j].dir == 1) {
        if (setpoint > C[j].turn) {
            C[j].turn = setpoint;                   /* the highest point going up */
        } else if (moved < -BACKLASH_HYSTERESIS_RAD) {
            C[j].dir = -1;
            C[j].turn = setpoint;
        }
    } else {
        if (setpoint < C[j].turn) {
            C[j].turn = setpoint;                   /* the lowest point going down */
        } else if (moved > BACKLASH_HYSTERESIS_RAD) {
            C[j].dir = 1;
            C[j].turn = setpoint;
        }
    }
    return C[j].dir == 1 ? -C[j].up : -C[j].down;
}
