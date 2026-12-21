// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_flash.cpp - the zeros in flash (node_flash.h).
 */
#include "node_flash.h"

#include <string.h>

#include "hardware/flash.h"
#include "hardware/sync.h"
#include "pico/stdlib.h"

#include "node_config.h"

#define FLASH_OFF (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)

/* The sector's content, as node_flash.h lays it out. */
typedef struct {
    uint32_t magic;
    uint16_t zero[6];
    uint8_t  has;
    uint8_t  pad[3];
} calib_t;

static_assert(sizeof(calib_t) == 20, "the flash layout is nodo_brazo's");

/* The sector as it sits in flash, read through the XIP window. */
static const calib_t *stored(void)
{
    return (const calib_t *)(XIP_BASE + FLASH_OFF);
}

bool node_flash_load(uint16_t zero[6], uint8_t *has)
{
    const calib_t *c = stored();
    if (c->magic != NODE_FLASH_MAGIC) {
        memset(zero, 0, 6 * sizeof(uint16_t));
        *has = 0;
        return false;
    }
    memcpy(zero, c->zero, 6 * sizeof(uint16_t));
    *has = (uint8_t)(c->has & 0x3Fu);
    return true;
}

bool node_flash_save(const uint16_t zero[6], uint8_t has)
{
    static uint8_t buf[FLASH_PAGE_SIZE];
    memset(buf, 0xFF, sizeof buf);
    calib_t c;
    memset(&c, 0, sizeof c);
    c.magic = NODE_FLASH_MAGIC;
    memcpy(c.zero, zero, sizeof c.zero);
    c.has = has;
    memcpy(buf, &c, sizeof c);

    const uint32_t s = save_and_disable_interrupts();
    flash_range_erase(FLASH_OFF, FLASH_SECTOR_SIZE);
    flash_range_program(FLASH_OFF, buf, FLASH_PAGE_SIZE);
    restore_interrupts(s);

    return memcmp(stored(), &c, sizeof c) == 0;
}
