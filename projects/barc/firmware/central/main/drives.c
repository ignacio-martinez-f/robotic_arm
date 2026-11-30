/*
 * drives.c - the drivers' masks and the rules of who may change them
 * (drives.h). Called from the session task only, so it needs no lock.
 */
#include "drives.h"

static struct {
    uint8_t  actual;        /* the drivers energised now */
    uint8_t  ordered;       /* the last mask ordered and taken */
    uint32_t seq;           /* the seq of the last order taken */
    bool     seen;          /* any order taken since boot */
    int64_t  heard_us;      /* the host last heard */
} D;

void drives_reset(int64_t now_us)
{
    D.actual   = 0;
    D.ordered  = 0;
    D.seq      = 0;
    D.seen     = false;
    D.heard_us = now_us;
}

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
    if (!at_rest) {
        return DRIVES_REFUSED_MOVING;
    }
    const uint8_t turning_on = (uint8_t)(mask & ~D.actual);
    if (turning_on != 0 && (checks_failed != 0 || stop_latched)) {
        return DRIVES_REFUSED_CHECKS;
    }
    if (stop_latched) {
        /* While a stop holds, J2 and J3 hold the arm wherever it stopped:
         * an order may cut the others, never them. */
        mask |= (uint8_t)(D.actual & DRIVES_HOLD_MASK);
    }
    D.actual  = mask;
    D.ordered = mask;
    D.seq     = seq;
    D.seen    = true;
    return DRIVES_OBEYED;
}

void drives_host_heard(int64_t now_us)
{
    D.heard_us = now_us;
}

void drives_on_stop(void)
{
    D.actual &= DRIVES_HOLD_MASK;
}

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
