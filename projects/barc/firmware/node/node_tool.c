// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_tool.c - the tool's ports on the node (node_tool.h).
 */
#include <string.h>

#include "node_tool.h"

#define PORTS CAN_TOOL_PORTS

static struct {
    can_tool_port_t port[PORTS];       /* the applied configuration */
    can_tool_port_t pending[PORTS];    /* frames received since the last commit */
    uint16_t value[PORTS];             /* outputs as driven, inputs as read */
    uint16_t next[PORTS];              /* output values received since the last commit */
    uint16_t got_a, got_b;             /* ports whose frame A / B arrived since the commit */
    uint16_t got_values;               /* ports whose value arrived since the commit */
    uint32_t config_seq, outputs_seq;
    bool     configured;
    uint8_t  situation;
    bool     stop, link_up;
    uint32_t changes;
} T;

/* Whether the port mode drives a pin (digital out, servo or PWM). */
static bool output_mode(uint8_t mode)
{
    return mode == CAN_MODE_DIGITAL_OUT || mode == CAN_MODE_SERVO || mode == CAN_MODE_PWM;
}

/* Limits the raw value `v` to what port p allows: 0 or 1 for a digital
 * output, else raw_min..raw_max (a raw_max below raw_min means no upper limit). */
static uint16_t clamp(unsigned p, uint16_t v)
{
    const can_tool_port_t *c = &T.port[p];
    if (c->mode == CAN_MODE_DIGITAL_OUT) {
        return v ? 1u : 0u;
    }
    if (v < c->raw_min) {
        return c->raw_min;
    }
    if (c->raw_max >= c->raw_min && v > c->raw_max) {
        return c->raw_max;
    }
    return v;
}

/* Sets port p's value, counting a change only when it differs. */
static void set(unsigned p, uint16_t v)
{
    if (T.value[p] != v) {
        T.value[p] = v;
        T.changes++;
    }
}

/* Every output port does what its configuration says for the situation
 * `which` (CAN_TOOL_ESTOP, CAN_TOOL_CAN_LOSS or CAN_TOOL_SAFE_MODE): hold,
 * go to its paired value (clamped), or go to 0. */
static void act(uint8_t which)
{
    for (unsigned p = 0; p < PORTS; p++) {
        if (!output_mode(T.port[p].mode)) {
            continue;
        }
        const can_tool_port_t *c = &T.port[p];
        const uint8_t action = which == CAN_TOOL_ESTOP ? c->on_estop
                             : which == CAN_TOOL_CAN_LOSS ? c->on_can_loss : c->safe_mode;
        const uint16_t value = which == CAN_TOOL_ESTOP ? c->estop_value
                             : which == CAN_TOOL_CAN_LOSS ? c->can_loss_value : c->safe_value;
        if (action == CAN_ACTION_VALUE) {
            set(p, clamp(p, value));
        } else if (action == CAN_ACTION_OFF) {
            set(p, 0);
        }
    }
}

/* Moves to `situation`, counting a change only when it differs. */
static void enter(uint8_t situation)
{
    if (T.situation != situation) {
        T.situation = situation;
        T.changes++;
    }
}

void node_tool_reset(void)
{
    memset(&T, 0, sizeof(T));
    T.situation = CAN_TOOL_NORMAL;
}

/* Frame A of a port's configuration: kept as pending, its port marked as arrived. */
void node_tool_port_frame_a(const uint8_t *d, uint8_t len)
{
    const int p = can_unpack_tool_port_a(d, len, T.pending);
    if (p >= 0) {
        T.got_a |= (uint16_t)(1u << p);
    }
}

/* Frame B of a port's configuration: kept as pending, its port marked as arrived. */
void node_tool_port_frame_b(const uint8_t *d, uint8_t len)
{
    const int p = can_unpack_tool_port_b(d, len, T.pending);
    if (p >= 0) {
        T.got_b |= (uint16_t)(1u << p);
    }
}

/* The first port (1-based) in the set `wanted` that is not in `got`, 0 if none. */
static uint8_t first_missing(uint16_t wanted, uint16_t got)
{
    const uint16_t lost = (uint16_t)(wanted & ~got);
    for (unsigned p = 0; p < PORTS; p++) {
        if (lost & (1u << p)) {
            return (uint8_t)(p + 1);
        }
    }
    return 0;
}

uint8_t node_tool_config_commit(uint32_t seq, uint16_t ports, uint8_t *missing)
{
    ports &= (uint16_t)((1u << PORTS) - 1u);
    *missing = first_missing(ports, (uint16_t)(T.got_a & T.got_b));
    if (*missing) {
        /* A frame was lost: nothing applies, the central sends it again. */
        memset(T.pending, 0, sizeof(T.pending));
        T.got_a = T.got_b = 0;
        return CAN_TREF_CONFIG_INCOMPLETE;
    }
    for (unsigned p = 0; p < PORTS; p++) {
        const uint8_t before = T.port[p].mode;
        if (ports & (1u << p)) {
            T.port[p] = T.pending[p];
        } else {
            memset(&T.port[p], 0, sizeof(T.port[p]));
        }
        if (T.port[p].mode != before) {
            T.changes++;
            set(p, 0);                     /* a new use starts inactive */
        } else if (output_mode(T.port[p].mode) && T.value[p] != 0) {
            set(p, clamp(p, T.value[p]));  /* new limits apply to the value held */
        }
    }
    memset(T.pending, 0, sizeof(T.pending));
    T.got_a = T.got_b = 0;
    T.config_seq = seq;
    T.configured = true;
    T.changes++;
    return 0;
}

void node_tool_outputs_frame(const uint8_t *d, uint8_t len)
{
    uint8_t seq;
    if (can_unpack_tool_outputs(d, len, &seq, T.next)) {
        for (unsigned k = 0; k < 3 && d[1] + k < PORTS; k++) {
            T.got_values |= (uint16_t)(1u << (d[1] + k));
        }
    }
}

uint8_t node_tool_outputs_commit(uint32_t seq, uint16_t mask, uint8_t *missing)
{
    mask &= (uint16_t)((1u << PORTS) - 1u);
    *missing = first_missing(mask, T.got_values);
    T.got_values = 0;
    if (*missing) {
        return CAN_TREF_OUTPUTS_INCOMPLETE;
    }
    /* A stop stopped the tool (on_estop) but does not lock it: BARC may
     * command it afterwards (open the gripper). Only with nobody to command
     * it is it refused. */
    if (!T.configured || !T.link_up) {
        return CAN_TREF_OUTPUTS_REFUSED;
    }
    for (unsigned p = 0; p < PORTS; p++) {
        if ((mask & (1u << p)) && output_mode(T.port[p].mode)) {
            set(p, clamp(p, T.next[p]));
        }
    }
    T.outputs_seq = seq;
    /* Also the way out of a safe mode; during a stop the situation stays. */
    enter(T.stop ? CAN_TOOL_ESTOP : CAN_TOOL_NORMAL);
    return 0;
}

void node_tool_stop(bool holds)
{
    if (holds && !T.stop) {
        T.stop = true;
        act(CAN_TOOL_ESTOP);
        enter(CAN_TOOL_ESTOP);
    } else if (!holds && T.stop) {
        T.stop = false;
        if (T.situation == CAN_TOOL_ESTOP) {
            enter(CAN_TOOL_NORMAL);
        }
    }
}

void node_tool_link(bool up)
{
    if (!up && T.link_up) {
        T.link_up = false;
        T.stop = false;                    /* nobody to say so any more */
        act(CAN_TOOL_CAN_LOSS);
        enter(CAN_TOOL_CAN_LOSS);
    } else if (up && !T.link_up) {
        T.link_up = true;
        if (T.situation == CAN_TOOL_CAN_LOSS) {
            enter(CAN_TOOL_NORMAL);
        }
    }
}

bool node_tool_safe_mode(void)
{
    bool any = false;
    for (unsigned p = 0; p < PORTS; p++) {
        if (output_mode(T.port[p].mode) && T.port[p].safe_mode != CAN_ACTION_HOLD) {
            any = true;
        }
    }
    if (!any) {
        return false;
    }
    act(CAN_TOOL_SAFE_MODE);
    enter(CAN_TOOL_SAFE_MODE);
    return true;
}

void node_tool_set_input(unsigned port, uint16_t raw)
{
    if (port < PORTS && !output_mode(T.port[port].mode)) {
        T.value[port] = raw;               /* an input is not a change to apply */
    }
}

uint8_t node_tool_mode(unsigned port)
{
    return port < PORTS ? T.port[port].mode : CAN_MODE_OFF;
}

const can_tool_port_t *node_tool_port(unsigned port)
{
    return port < PORTS ? &T.port[port] : NULL;
}

uint16_t node_tool_value(unsigned port)
{
    return port < PORTS ? T.value[port] : 0;
}

bool node_tool_is_output(unsigned port)
{
    return port < PORTS && output_mode(T.port[port].mode);
}

uint8_t node_tool_situation(void)
{
    return T.situation;
}

uint32_t node_tool_config_seq(void)
{
    return T.config_seq;
}

uint32_t node_tool_outputs_seq(void)
{
    return T.outputs_seq;
}

bool node_tool_configured(void)
{
    return T.configured;
}

uint32_t node_tool_changes(void)
{
    return T.changes;
}
