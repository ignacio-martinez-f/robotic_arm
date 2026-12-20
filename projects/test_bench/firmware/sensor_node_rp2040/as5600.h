// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#ifndef AS5600_H
#define AS5600_H

#include <stdint.h>

/* AS5600 12-bit magnetic absolute encoder on I2C0. */

void as5600_init(void);                                /* I2C bus + sensor config */
bool as5600_read_angle(uint16_t *out);                 /* scaled angle, 0..4095 */
bool as5600_read_status(uint8_t *st);                  /* raw STATUS register (MD/ML/MH) */
bool as5600_read_agc_mag(uint8_t *agc, uint16_t *mag); /* AGC value and field magnitude */

#endif /* AS5600_H */
