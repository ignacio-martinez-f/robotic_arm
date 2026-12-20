// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * player_port_host.c - the player's port in the host tests: a clock the test
 * moves by hand, and no lock (one thread).
 */
#include "player_port.h"
#include "player_port_host.h"

static int64_t s_now_us;

int64_t player_port_now_us(void)
{
    return s_now_us;
}

void player_port_lock(void)
{
}

void player_port_unlock(void)
{
}

void host_clock_set(int64_t now_us)
{
    s_now_us = now_us;
}

void host_clock_advance(int64_t dt_us)
{
    s_now_us += dt_us;
}
