// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#include "storage.h"
#include "config.h"
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/flash.h"
#include "hardware/sync.h"

/* Record stored in the last flash sector. */
#define FLASH_OFFSET (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)
#define MAGIC_WORD   0xA55601CA

typedef struct {
    uint32_t magic;
    uint16_t raw_zero;
    uint8_t  source;
    uint8_t  _pad;
    uint32_t steps_per_joint_rev;
    uint8_t  cfg_dir_invert;
    uint8_t  _pad2[3];
} CalibData;

/* Mechanical config (default J1 bench: 200 steps x 8 microsteps x 1.0). */
static uint32_t g_steps_per_rev = 1600;
static bool     g_dir_invert    = false;

uint32_t config_steps_per_rev(void)               { return g_steps_per_rev; }
bool     config_dir_invert(void)                  { return g_dir_invert; }
void     config_set_steps_per_rev(uint32_t steps) { g_steps_per_rev = steps; }
void     config_set_dir_invert(bool invert)       { g_dir_invert = invert; }

void config_apply_gear(float gear_ratio) {
    g_steps_per_rev = (uint32_t)(g_steps_per_rev * gear_ratio);
    storage_save_config();
}

void storage_save(uint16_t raw_zero, uint8_t source) {
    static uint8_t buf[FLASH_SECTOR_SIZE];
    memset(buf, 0xFF, FLASH_SECTOR_SIZE);
    CalibData d = {
        .magic               = MAGIC_WORD,
        .raw_zero            = raw_zero,
        .source              = source,
        ._pad                = 0,
        .steps_per_joint_rev = g_steps_per_rev,
        .cfg_dir_invert      = (uint8_t)(g_dir_invert ? 1 : 0),
        ._pad2               = {0, 0, 0},
    };
    memcpy(buf, &d, sizeof(d));
    uint32_t ints = save_and_disable_interrupts();
    flash_range_erase  (FLASH_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(FLASH_OFFSET, buf, FLASH_SECTOR_SIZE);
    restore_interrupts(ints);
}

bool storage_load(uint16_t *raw_zero, uint8_t *source) {
    const CalibData *d = (const CalibData *)(XIP_BASE + FLASH_OFFSET);
    if (d->magic != MAGIC_WORD) return false;
    *raw_zero = d->raw_zero;
    *source   = d->source;
    if (d->steps_per_joint_rev > 0) {
        g_steps_per_rev = d->steps_per_joint_rev;
        g_dir_invert    = d->cfg_dir_invert != 0;
    }
    return true;
}

void storage_save_config(void) {
    const CalibData *cur = (const CalibData *)(XIP_BASE + FLASH_OFFSET);
    uint16_t raw_zero = (cur->magic == MAGIC_WORD) ? cur->raw_zero : 0;
    uint8_t  source   = (cur->magic == MAGIC_WORD) ? cur->source   : ZERO_SRC_SER;
    storage_save(raw_zero, source);
}

bool storage_peek_zero(uint16_t *raw_zero, uint8_t *source) {
    const CalibData *d = (const CalibData *)(XIP_BASE + FLASH_OFFSET);
    if (d->magic == MAGIC_WORD) {
        *raw_zero = d->raw_zero;
        *source   = d->source;
        return true;
    }
    *raw_zero = 0;
    *source   = ZERO_SRC_NONE;
    return false;
}
