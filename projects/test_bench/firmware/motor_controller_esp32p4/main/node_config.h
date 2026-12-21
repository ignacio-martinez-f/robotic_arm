// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_config.h — Per-joint Pico node configuration (shared CAN bus)
 *
 * All nodes share a single CAN bus; the bus pins are global (CAN_TX_GPIO,
 * CAN_RX_GPIO). Each node is identified by its node_id inside the can_id.
 *
 * can_id (11-bit): (NODE_ID << 7) | MSG_TYPE
 *   NODE_ID is always the sender:
 *     0x00 = controller (this ESP32)
 *     0x01..0x06 = J1..J6
 *     0x07 = TOOL (reserved; no tool node exists on this bench)
 */

#pragma once
#include <stdint.h>
#include <stdbool.h>
#include "driver/twai.h"

/* ── Global CAN bus ───────────────────────────────────────────────────── */
/* Native TWAI pins. */
#define CAN_TX_GPIO   GPIO_NUM_20
#define CAN_RX_GPIO   GPIO_NUM_21
#define CAN_TIMING    TWAI_TIMING_CONFIG_250KBITS()  /* 250 kbps */

/* Controller id on the bus (this ESP32). */
#define NODE_CTR      0x00

/* Compute steps_per_joint_rev from the node configuration. */
#define NODE_SPR(cfg) \
    ((uint32_t)((cfg).steps_base * (cfg).microsteps * (cfg).gear_ratio))

typedef struct {
    /* Bus identification */
    uint8_t     node_id;       /* Pico node id (1..15) */
    bool        active;        /* false = ignored by pico_encoder_task */

    /* Mechanical config — sent to the Pico as CFG_MOTOR + CFG_GEAR */
    uint16_t    steps_base;    /* motor steps/rev (200 for NEMA23) */
    uint8_t     microsteps;    /* driver microstepping factor (8 = 1/8) */
    float       gear_ratio;    /* gear ratio (1.0 = direct) */
    bool        dir_invert;    /* true = swap CW<->CCW. Applied on the motor (ESP32). */
    bool        encoder_dir_invert; /* true = encoder and motor turn in opposite
                                       directions. Only affects how the ESP32
                                       interprets MSG_POS. */

    /* Closed-loop position PID — used by motor_set_pid_gains() in main.c */
    float       pid_kp;   /* [RPM/step] */
    float       pid_ki;   /* [RPM/(step*s)] */
    float       pid_kd;   /* [RPM*s/step] */
} node_config_t;

/*
 * J1: NEMA23 + TB6600 1/8 microstepping -> 1600 steps/rev
 * J2-J6: inactive (only J1 is built on this bench)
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
