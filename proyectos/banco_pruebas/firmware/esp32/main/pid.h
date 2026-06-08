/*
 * pid.h — Controlador PID discreto genérico (Backward Euler + anti-windup)
 *
 * Módulo sin estado global: cada junta instancia su propio pid_state_t.
 * La salida es RPM (float con signo); la entrada es error en pasos (float).
 *
 * Integración:   Backward Euler  → ∫[k] = ∫[k-1] + e[k]·dt
 * Anti-windup:   condicional     → solo acumula si la salida no está saturada
 * Derivada:      diferencia      → u_d = Kd·(e[k]−e[k-1])/dt  (Kd=0 por defecto)
 *
 * dt: duración real del chunk RMT anterior [s].
 *     Usar estimación proporcional cuando Ki=Kd=0 (diferencia negligible).
 */

#pragma once
#include <stdint.h>

typedef struct {
    float kp;          /* ganancia proporcional [RPM/paso]    */
    float ki;          /* ganancia integral     [RPM/(paso·s)]*/
    float kd;          /* ganancia derivativa   [RPM·s/paso]  */
    float output_max;  /* límite de saturación  [RPM]         */
    float integral;    /* acumulador integral   [paso·s]      */
    float prev_error;  /* error en k-1          [pasos]       */
} pid_state_t;

/* Inicializa la instancia y resetea el estado interno.
 * output_max: velocidad máxima de salida [RPM], típicamente VEL_MAX_RPM. */
void  pid_init  (pid_state_t *s, float kp, float ki, float kd, float output_max);

/* Resetea integral y error previo sin modificar ganancias.
 * Llamar al entrar en zona muerta o al cambiar de modo. */
void  pid_reset (pid_state_t *s);

/* Calcula la salida PID y actualiza el estado interno.
 * error [pasos] = target_steps − actual_steps
 * dt    [s]     = duración real del chunk anterior (>0)
 * Devuelve RPM con signo: positivo = DIR_CW, negativo = DIR_CCW. */
float pid_update(pid_state_t *s, float error, float dt);
