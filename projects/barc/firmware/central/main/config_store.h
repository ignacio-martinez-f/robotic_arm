// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * config_store.h - the arm's configuration on the board: the flash block in
 * NVS (namespace "barc", blob "config") and the three copies of
 * arm_config.h (active, saved, staged). Both variants.
 *
 * At boot (config_store_boot, before anything uses the configuration) the
 * block is read: a good one runs; none, the defaults run; a bad or older
 * one, the defaults run AND config_store_faulty() is true -- the arming
 * checklist's CHECK_CONFIG -- until a configuration is saved.
 *
 * config_store_save writes a validated configuration, makes it the saved
 * one and the active one (the keys marked "boot" keep running as they
 * booted), clears the fault and grows config_store_generation(), which is
 * how the control task learns it must take the new one.
 */
#ifndef BARC_CONFIG_STORE_H
#define BARC_CONFIG_STORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "arm_config.h"

/* Reads the flash block and sets the active, saved and staged copies. Call
 * once at boot, before anything uses the configuration. */
void config_store_boot(void);

/* The active configuration, copied whole (safe from any task). Before
 * config_store_boot: the defaults. */
void config_store_active(arm_config_t *out);
/* The boot keys: which connector joint j's driver is on. */
int config_store_drv_conn(int joint);

/* What reading the flash block found at boot. */
arm_config_load_t config_store_load_result(void);
/* True while the block was bad or of another layout and no configuration has
 * been saved since (the arming checklist's CHECK_CONFIG). */
bool config_store_faulty(void);
/* Counter that grows on every save [saves]; the control task compares it to
 * see that a new configuration is waiting. */
uint32_t config_store_generation(void);

/* For the console (call under its lock). */
/* The copy the console edits. */
arm_config_t *config_store_staged(void);
/* The copy last written to flash (or read at boot). */
const arm_config_t *config_store_saved(void);
/* The active copy by reference; the console reads it under its lock. */
const arm_config_t *config_store_active_ref(void);

/* Validates *c, writes it to flash and makes it the saved and active copy.
 * Returns false and writes the reason into why (size bytes) on failure. */
bool config_store_save(const arm_config_t *c, char *why, size_t size);

#endif /* BARC_CONFIG_STORE_H */
