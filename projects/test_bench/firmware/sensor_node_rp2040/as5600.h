// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#ifndef AS5600_H
#define AS5600_H

#include <stdint.h>

/* AS5600 12-bit magnetic absolute encoder on I2C0. */

/* Configures I2C0 (400 kHz, pull-ups) and the sensor filter. Called once at
 * boot. */
void as5600_init(void);

/* Reads the scaled angle into *out, 0..4095 counts per turn. Returns false if
 * the transfer failed or timed out. Called every loop period. */
bool as5600_read_angle(uint16_t *out);

/* Reads the raw STATUS register into *st (bit 5 MD magnet detected, bit 4 ML
 * too weak, bit 3 MH too strong). Returns false on a failed transfer. */
bool as5600_read_status(uint8_t *st);

/* Reads the AGC value (0..255) and the field magnitude (0..4095). Returns false
 * on a failed transfer. Used for the diagnostics in MSG_STATUS. */
bool as5600_read_agc_mag(uint8_t *agc, uint16_t *mag);

#endif /* AS5600_H */
