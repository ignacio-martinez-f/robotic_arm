// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_flash.h - the encoders' zeros, kept in the last sector of the flash
 * (nodo_brazo's layout and magic, so its zeros carry over):
 *
 *   uint32 magic (NODE_FLASH_MAGIC)  uint16 zero[6] (J1..J6, raw counts)
 *   uint8 has (bit j: joint j+1 has a zero)  uint8 pad[3]
 *
 * A sector without the magic means no zero at all.
 */
#ifndef BARC_NODE_FLASH_H
#define BARC_NODE_FLASH_H

#include <stdbool.h>
#include <stdint.h>

/* False when the sector holds no zeros (zero[] and *has are then 0). */
bool node_flash_load(uint16_t zero[6], uint8_t *has);

/* Erase and write the sector (interrupts off for its duration, tens of
 * milliseconds), then read it back: false if it does not match. */
bool node_flash_save(const uint16_t zero[6], uint8_t has);

#endif /* BARC_NODE_FLASH_H */
