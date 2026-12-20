// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/* player_port_host.h - the host tests' clock for the player. */
#ifndef BARC_PLAYER_PORT_HOST_H
#define BARC_PLAYER_PORT_HOST_H

#include <stdint.h>

void host_clock_set(int64_t now_us);
void host_clock_advance(int64_t dt_us);

#endif /* BARC_PLAYER_PORT_HOST_H */
