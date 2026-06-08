/*
 * pid.c — Controlador PID discreto genérico
 *
 * Ver pid.h para descripción del algoritmo y convenciones.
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

float pid_update(pid_state_t *s, float error, float dt) {
    /* Término proporcional */
    float u_p = s->kp * error;

    /* Término integral (Backward Euler) */
    float u_i = s->ki * s->integral;

    /* Término derivativo — cero si dt=0 o Kd=0 (evita división por cero) */
    float u_d = (dt > 0.0f) ? s->kd * (error - s->prev_error) / dt : 0.0f;

    float u_unsat = u_p + u_i + u_d;

    /* Anti-windup condicional: acumular integral solo si la salida NO está
     * saturada. Evita que el integral crezca durante movimientos largos y
     * cause sobreoscilación al aproximarse al target. */
    if (fabsf(u_unsat) < s->output_max) {
        s->integral += error * dt;
    }

    s->prev_error = error;

    /* Saturar salida a ±output_max */
    if (u_unsat >  s->output_max) return  s->output_max;
    if (u_unsat < -s->output_max) return -s->output_max;
    return u_unsat;
}
