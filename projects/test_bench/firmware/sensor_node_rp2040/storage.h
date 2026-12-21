// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#ifndef STORAGE_H
#define STORAGE_H

#include <stdint.h>

/* Calibration (zero reference) and mechanical config, persisted in the last
 * flash sector. The mechanical config is owned here and is updated by the
 * controller's configuration frames. */

/* Load zero+source and restore the mechanical config from flash.
 * Returns false if the sector holds no valid record. */
bool storage_load(uint16_t *raw_zero, uint8_t *source);

/* Persist the given zero+source together with the current mechanical config. */
void storage_save(uint16_t raw_zero, uint8_t source);

/* Re-persist the current mechanical config, keeping the stored zero. */
void storage_save_config(void);

/* Read the stored zero+source without altering runtime state.
 * Returns false (and *source = ZERO_SRC_NONE) if uncalibrated. */
bool storage_peek_zero(uint16_t *raw_zero, uint8_t *source);

/* Mechanical config accessors. The values come from the controller's CFG_MOTOR
 * and CFG_GEAR frames and from flash at boot. */

/* Joint steps per output revolution [steps], used to convert the angle. */
uint32_t config_steps_per_rev(void);

/* True if the joint steps must be sign-inverted before they are sent. */
bool     config_dir_invert(void);

/* Sets steps per joint revolution [steps] (motor steps x microsteps). In RAM
 * only; persisted by the next storage_save or config_apply_gear. */
void     config_set_steps_per_rev(uint32_t steps);

/* Sets the direction inversion flag. In RAM only, like the setter above. */
void     config_set_dir_invert(bool invert);

/* Multiplies steps/rev by the gear ratio (dimensionless) and persists the
 * config to flash. Called when a CFG_GEAR frame arrives. */
void     config_apply_gear(float gear_ratio);

#endif /* STORAGE_H */
