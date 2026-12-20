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

void config_store_boot(void);

/* The active configuration, copied whole (safe from any task). Before
 * config_store_boot: the defaults. */
void config_store_active(arm_config_t *out);
/* The boot keys: which connector joint j's driver is on. */
int config_store_drv_conn(int joint);

arm_config_load_t config_store_load_result(void);
bool config_store_faulty(void);
uint32_t config_store_generation(void);

/* For the console (call under its lock). */
arm_config_t *config_store_staged(void);
const arm_config_t *config_store_saved(void);
const arm_config_t *config_store_active_ref(void);

bool config_store_save(const arm_config_t *c, char *why, size_t size);

#endif /* BARC_CONFIG_STORE_H */
