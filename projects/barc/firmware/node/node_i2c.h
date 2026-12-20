// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_i2c.h - the node's I2C side: the software I2C on SDA GP26 / SCL GP22
 * (with bus recovery), the TCA9548A, the six AS5600 and the MPU6050 (tilt
 * by a complementary filter, temperature levels). The drivers are
 * nodo_brazo's (~/pruebas/pcb_nodo_test/nodo_brazo, proven 2026-11-22).
 */
#ifndef BARC_NODE_I2C_H
#define BARC_NODE_I2C_H

#include <stdbool.h>
#include <stdint.h>

/* ── The bus ───────────────────────────────────────────────────────────── */
void     node_i2c_init(void);
void     node_i2c_recover(void);        /* nine clocks, a start and a stop */
bool     node_i2c_lines_idle_high(void); /* false: SDA or SCL held low (a fault) */
uint32_t node_i2c_errors(void);         /* transactions not acknowledged */

/* ── TCA9548A ──────────────────────────────────────────────────────────── */
bool node_tca_find(void);               /* looks in 0x70..0x77 */
int  node_tca_addr(void);               /* -1 when not found */

/* ── AS5600, joint 0..5 ────────────────────────────────────────────────── */
bool node_as5600_raw(unsigned joint, uint16_t *raw);
bool node_as5600_status(unsigned joint, uint8_t *status, uint8_t *agc, uint16_t *magnitude);

/* ── MPU6050 ───────────────────────────────────────────────────────────── */
/* Find and configure it; starts taking the tilt's reference. */
bool node_mpu_init(void);
bool node_mpu_present(void);
uint8_t node_mpu_who(void);
/* One pass: read and filter. False when it did not answer (it is then no
 * longer present, until node_mpu_init finds it again). */
bool node_mpu_update(float dt_s);
/* Take the reference again over the next NODE_TILT_ZERO_PASSES updates. */
void node_mpu_tilt_zero(void);
/* Present and with a reference: the tilt can be trusted. */
bool node_mpu_ok(void);
int16_t node_mpu_roll_cdeg(void);
int16_t node_mpu_pitch_cdeg(void);
float   node_mpu_temp_c(void);
/* The temperature's level, 0 normal, 1 high, 2 critical (with hysteresis);
 * returns true when it changed in this pass. */
bool    node_mpu_temp_step(uint8_t *level);
uint8_t node_mpu_temp_level(void);

#endif /* BARC_NODE_I2C_H */
