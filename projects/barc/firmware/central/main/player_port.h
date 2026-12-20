// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * player_port.h - what the player needs from the platform it runs on.
 *
 * player.c is pure logic, compiled on the board and on the host. Its clock
 * and its lock come from here: player_port_esp.c on the board (esp_timer, a
 * spinlock, the periodic tick), test/player_port_host.c in the host tests
 * (a clock the test sets, no lock).
 */
#ifndef BARC_PLAYER_PORT_H
#define BARC_PLAYER_PORT_H

#include <stdint.h>

/* Monotonic time in microseconds. */
int64_t player_port_now_us(void);

/* Guards the player's state against the tick and the session's task. The
 * sections are short and never block. */
void player_port_lock(void);
void player_port_unlock(void);

#endif /* BARC_PLAYER_PORT_H */
