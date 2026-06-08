/*
 * node_config.h — Configuración por junta del brazo robótico
 *
 * Cada entrada define los parámetros mecánicos y de control de un nodo Pico.
 * El ESP32 lee esta tabla al arranque y envía la configuración al nodo
 * correspondiente cuando detecta su conexión (MSG_CFG_MOTOR + MSG_CFG_GEAR).
 *
 * Cuando ROS2 esté operativo, reemplazará esta tabla como fuente de config.
 *
 * Campos:
 *   node_id     — ID CAN-like del nodo (0x01..0x06)
 *   active      — false = nodo no conectado, se omite el envío
 *   steps_base  — pasos/rev del motor sin microstepping (200 = NEMA estándar 1.8°)
 *   microsteps  — divisor de microstepping configurado en el driver (1/N)
 *   gear_ratio  — reducción total de la junta (motor→salida)
 *   dir_invert  — invertir sentido positivo del encoder
 *   pid_kp/ki/kd — ganancias PID (0.0 = sin tuning aún)
 *
 * steps_per_joint_rev (calculado en el Pico) = steps_base × microsteps × gear_ratio
 */

#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint8_t  node_id;
    bool     active;
    uint16_t steps_base;
    uint8_t  microsteps;
    float    gear_ratio;
    bool     dir_invert;
    float    pid_kp;
    float    pid_ki;
    float    pid_kd;
} node_config_t;

/* ── Configuración de las 6 juntas ──────────────────────────────────────────
 * J1: banco de prueba — NEMA23, TB6600 1/8, sin reducción, sin inversión
 * J2-J6: pendiente definición mecánica y eléctrica
 * ────────────────────────────────────────────────────────────────────────── */
static const node_config_t NODE_CONFIG[6] = {
    /* J1 */ { .node_id=0x01, .active=true,  .steps_base=200, .microsteps=8,  .gear_ratio=1.0f, .dir_invert=false, .pid_kp=0.0f, .pid_ki=0.0f, .pid_kd=0.0f },
    /* J2 */ { .node_id=0x02, .active=false, .steps_base=0,   .microsteps=0,  .gear_ratio=0.0f, .dir_invert=false, .pid_kp=0.0f, .pid_ki=0.0f, .pid_kd=0.0f },
    /* J3 */ { .node_id=0x03, .active=false, .steps_base=0,   .microsteps=0,  .gear_ratio=0.0f, .dir_invert=false, .pid_kp=0.0f, .pid_ki=0.0f, .pid_kd=0.0f },
    /* J4 */ { .node_id=0x04, .active=false, .steps_base=0,   .microsteps=0,  .gear_ratio=0.0f, .dir_invert=false, .pid_kp=0.0f, .pid_ki=0.0f, .pid_kd=0.0f },
    /* J5 */ { .node_id=0x05, .active=false, .steps_base=0,   .microsteps=0,  .gear_ratio=0.0f, .dir_invert=false, .pid_kp=0.0f, .pid_ki=0.0f, .pid_kd=0.0f },
    /* J6 */ { .node_id=0x06, .active=false, .steps_base=0,   .microsteps=0,  .gear_ratio=0.0f, .dir_invert=false, .pid_kp=0.0f, .pid_ki=0.0f, .pid_kd=0.0f },
};
