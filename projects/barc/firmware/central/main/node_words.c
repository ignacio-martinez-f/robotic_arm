// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_words.c - the node's events in words (node_words.h).
 */
#include <stdio.h>

#include "node_words.h"

/* The reason a zero was refused (CAN_ZREF_*) in words. */
static const char *zero_refused(unsigned arg)
{
    switch (arg) {
    case CAN_ZREF_ARMED:   return "the arm is armed";
    case CAN_ZREF_ENCODER: return "its encoder does not read";
    case CAN_ZREF_JOINT:   return "no such joint";
    case CAN_ZREF_NO_LINK: return "the CAN link is down";
    case CAN_ZREF_MOVING:  return "the arm is moving";
    default:               return "unknown reason";
    }
}

/* The reason a tool order was refused (CAN_TREF_*) in words. */
static const char *tool_refused(unsigned arg)
{
    switch (arg) {
    case CAN_TREF_CONFIG_INCOMPLETE:  return "configuration incomplete, sent again";
    case CAN_TREF_OUTPUTS_INCOMPLETE: return "outputs incomplete, sent again";
    case CAN_TREF_OUTPUTS_REFUSED:    return "outputs refused (link down or no configuration)";
    default:                          return "unknown reason";
    }
}

/* "E1+E3" from the buttons held (b0 E1 .. b5 E6). */
static void combo(unsigned held, char *out, size_t size)
{
    size_t n = 0;
    out[0] = '\0';
    for (unsigned b = 0; b < 6 && n < size; b++) {
        if (held & (1u << b)) {
            int w = snprintf(out + n, size - n, "%sE%u", n ? "+" : "", b + 1);
            if (w < 0) {
                break;
            }
            n += (size_t)w;
        }
    }
}

/* One line per event code; see node_words.h. */
size_t node_words(const can_event_t *e, char *out, size_t size)
{
    char buttons[24];
    int n;
    switch (e->code) {
    case CAN_EV_ZERO_DONE:
        n = snprintf(out, size, "node: J%u zero set (%s)", e->joint,
                     e->arg == CAN_ZERO_BY_BUTTON ? "button" : "command");
        break;
    case CAN_EV_ZERO_REFUSED:
        n = snprintf(out, size, "node: J%u zero refused: %s", e->joint, zero_refused(e->arg));
        break;
    case CAN_EV_INVALID_COMBO:
        combo(e->arg, buttons, sizeof buttons);
        n = snprintf(out, size, "node: %s is not a valid combination", buttons);
        break;
    case CAN_EV_SAFE_MODE:
        n = snprintf(out, size, "node: tool safe mode %s",
                     e->arg == CAN_SAFE_DONE      ? "applied"
                     : e->arg == CAN_SAFE_REFUSED ? "refused: the arm is armed"
                                                  : "not defined for this tool");
        break;
    case CAN_EV_MAGNET_BAD:
        n = snprintf(out, size, "node: J%u encoder magnet out of range", e->joint);
        break;
    case CAN_EV_MAGNET_OK:
        n = snprintf(out, size, "node: J%u encoder magnet back in range", e->joint);
        break;
    case CAN_EV_ENCODER_LOST:
        n = snprintf(out, size, "node: J%u encoder lost", e->joint);
        break;
    case CAN_EV_ENCODER_BACK:
        n = snprintf(out, size, "node: J%u encoder back", e->joint);
        break;
    case CAN_EV_MPU_LOST:
        n = snprintf(out, size, "node: tilt sensor lost");
        break;
    case CAN_EV_MPU_BACK:
        n = snprintf(out, size, "node: tilt sensor back");
        break;
    case CAN_EV_TEMP:
        n = snprintf(out, size, "node: temperature %s",
                     e->arg == 2 ? "critical" : e->arg == 1 ? "high" : "normal");
        break;
    case CAN_EV_LINK_UP:
        n = snprintf(out, size, "node: CAN link up");
        break;
    case CAN_EV_I2C_BUS_FAULT:
        n = snprintf(out, size, "node: I2C bus fault");
        break;
    case CAN_EV_TOOL_REFUSED:
        if (e->joint) {
            n = snprintf(out, size, "node: tool T%u %s", e->joint, tool_refused(e->arg));
        } else {
            n = snprintf(out, size, "node: tool %s", tool_refused(e->arg));
        }
        break;
    default:
        n = snprintf(out, size, "node: event %u", e->code);
        break;
    }
    if (n < 0) {
        out[0] = '\0';
        return 0;
    }
    return (size_t)n < size ? (size_t)n : size - 1;
}
