// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * drives.c - the drivers' masks and the rules of who may change them
 * (drives.h). It has no lock of its own: the callers (arm_hw.c) take theirs.
 */
#include "drives.h"

static struct {
    uint8_t  actual;        /* the drivers energised now */
    uint8_t  ordered;       /* the last mask ordered and taken; lowered by a
                             * disarm refused under a stop */
    uint32_t seq;           /* the seq of the last order taken */
    bool     seen;          /* any order taken since boot */
    int64_t  heard_us;      /* the host last heard */
} D;

/* Every driver off, nothing ordered, the host heard now. */
void drives_reset(int64_t now_us)
{
    D.actual   = 0;
    D.ordered  = 0;
    D.seq      = 0;
    D.seen     = false;
    D.heard_us = now_us;
}

/* Applies the rules of drives.h to one order and says what became of it. */
drives_result_t drives_order(uint8_t mask, uint32_t seq, int64_t now_us,
                             bool at_rest, bool stop_latched, uint32_t checks_failed)
{
    mask &= CONTRACT_DRIVES_ALL;
    D.heard_us = now_us;
    if (D.seen && seq < D.seq) {
        return DRIVES_IGNORED_SEQ;
    }
    /* The same order again only confirms it. In particular it never turns
     * on again what a stop cut since: that takes a new order (the rearm). */
    if (D.seen && seq == D.seq) {
        return DRIVES_REPEATED;
    }
    /* While a stop holds nothing changes: the drivers stay as the stop left
     * them (J2, J3 and J5 holding after the button or the host's Estop, every
     * one after a silent stop). The order is not taken: once the stop is
     * released only a new order changes them. Its seq IS kept, so the host
     * repeating it after the release only confirms it (DRIVES_REPEATED):
     * the host's "drives off" sent with the stop, repeated after the
     * release, would otherwise cut J2 and J3 and drop the arm.
     *
     * What the order wants is kept, though, as far as it LOWERS the mask
     * ordered (never raises it): the host disarmed with the stop, so once
     * released the arm is disarmed for the board too, and the rearm's "all
     * on" is a real arming -- the edge arm_hw needs to follow a trajectory
     * again. Without it `ordered` would stay ALL through the stop, the rearm
     * would be no edge, and the board would hold still while the host plays
     * its first HOME to the end. The drivers themselves (`actual`) are
     * still the stop's. */
    if (stop_latched) {
        D.ordered &= mask;
        D.seq  = seq;
        D.seen = true;
        return DRIVES_REFUSED_STOP;
    }
    if (!at_rest) {
        return DRIVES_REFUSED_MOVING;
    }
    const uint8_t turning_on = (uint8_t)(mask & ~D.actual);
    if (turning_on != 0 && checks_failed != 0) {
        return DRIVES_REFUSED_CHECKS;
    }
    D.actual  = mask;
    D.ordered = mask;
    D.seq     = seq;
    D.seen    = true;
    return DRIVES_OBEYED;
}

/* The host was heard: restarts the silence. */
void drives_host_heard(int64_t now_us)
{
    D.heard_us = now_us;
}

/* Cuts every driver but the holding ones (J2, J3, J5). */
void drives_on_stop(void)
{
    D.actual &= DRIVES_HOLD_MASK;
}

/* A driver is on and the host has been silent for DRIVES_HOST_SILENCE_US. */
bool drives_host_silent(int64_t now_us)
{
    return D.actual != 0 && now_us - D.heard_us >= DRIVES_HOST_SILENCE_US;
}

uint8_t drives_actual(void)
{
    return D.actual;
}

uint8_t drives_ordered(void)
{
    return D.ordered;
}
