/*
 * node_config.h — Configuración de nodos Pico por junta (Fase 5 CAN bus)
 *
 * Migrado de UART (fase_4) a CAN bus compartido. Los pines del bus son
 * globales (CAN_TX_GPIO, CAN_RX_GPIO) — todos los nodos comparten el bus.
 * Cada nodo se identifica por node_id en el can_id de cada frame.
 *
 * Esquema can_id (11 bits): (NODE_ID << 7) | MSG_TYPE
 *   NODE_ID es siempre el del emisor:
 *     0x00 = controller (este ESP32)
 *     0x01..0x06 = J1..J6
 *     0x07 = TOOL (futuro)
 */

#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "driver/twai.h"

/* ── Bus CAN global ───────────────────────────────────────────────────── */
/* Pinout TWAI nativo del ESP32-S3.
 * NOTA: GPIO19/20 NO se pueden usar en este firmware porque están reservados
 * por USB_SERIAL_JTAG_ENABLED (ver sdkconfig). Se usan GPIO17/18 que estaban
 * libres del UART antiguo del encoder. */
#define CAN_TX_GPIO   GPIO_NUM_20
#define CAN_RX_GPIO   GPIO_NUM_21
#define CAN_TIMING    TWAI_TIMING_CONFIG_250KBITS()  /* 250 kbps (validado en fase_5_can_test) */

/* ID del controller en el bus (este ESP32) */
#define NODE_CTR      0x00

/* Calcula steps_per_joint_rev desde la configuración del nodo */
#define NODE_SPR(cfg) \
    ((uint32_t)((cfg).steps_base * (cfg).microsteps * (cfg).gear_ratio))

typedef struct {
    /* Identificación en bus */
    uint8_t     node_id;       /* ID del nodo Pico (1..15) */
    bool        active;        /* false = ignorado por pico_encoder_task */

    /* Configuración mecánica — enviada al Pico como CFG_MOTOR + CFG_GEAR */
    uint16_t    steps_base;    /* Pasos/rev del motor (200 para NEMA23) */
    uint8_t     microsteps;    /* Factor microstepping del driver (8 = 1/8) */
    float       gear_ratio;    /* Relación de transmisión (1.0 = directa) */
    bool        dir_invert;    /* true = invertir CW↔CCW. Aplica al motor (ESP32). */
    bool        encoder_dir_invert; /* true = encoder y motor giran en sentidos opuestos.
                                      Solo afecta cómo el ESP32 interpreta MSG_POS. */

    /* PID modo posición cerrado — usados por motor_set_pid_gains() en main.c */
    float       pid_kp;
    float       pid_ki;
    float       pid_kd;
} node_config_t;

/*
 * J1: NEMA23 + TB6600 1/8 microstepping → 1600 steps/rev
 * J2-J6: inactivos hasta tener hardware adicional
 */
static const node_config_t NODE_CONFIG[6] = {
    /* J1 */ {
        .node_id            = 0x01,
        .active             = true,
        .steps_base         = 200,
        .microsteps         = 8,
        .gear_ratio         = 1.0f,
        .dir_invert         = true,
        .encoder_dir_invert = false,
        .pid_kp             = 0.15f,
        .pid_ki             = 0.02f,
        .pid_kd             = 0.005f,
    },
    /* J2 */ {
        .node_id    = 0x02, .active = false,
        .steps_base = 0, .microsteps = 0, .gear_ratio = 0.0f,
        .dir_invert = false, .encoder_dir_invert = false,
        .pid_kp = 0.0f, .pid_ki = 0.0f, .pid_kd = 0.0f,
    },
    /* J3 */ { .node_id = 0x03, .active = false },
    /* J4 */ { .node_id = 0x04, .active = false },
    /* J5 */ { .node_id = 0x05, .active = false },
    /* J6 */ { .node_id = 0x06, .active = false },
};
