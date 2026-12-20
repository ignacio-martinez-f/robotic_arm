// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/* player_port_esp.h - start the player on the board. */
#ifndef BARC_PLAYER_PORT_ESP_H
#define BARC_PLAYER_PORT_ESP_H

/* Reset the ring and start the playback tick (every PLAYER_TICK_US). Once,
 * at boot. */
void player_start(void);

#endif /* BARC_PLAYER_PORT_ESP_H */
