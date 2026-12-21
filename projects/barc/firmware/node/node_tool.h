// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_tool.h - the tool's ten ports on the node (T1..T10 = GP6..GP15): what
 * each is, and the raw value each should have, in every situation. Pure
 * logic: the host tests compile it (test/test_node_tool.c); node_hw.cpp
 * turns the values into pins.
 *
 * Situations (arm_interfaces/ToolStatus, CAN_TOOL_*):
 *   NORMAL     outputs follow the central's ToolOutputs (applied on commit)
 *   ESTOP      the arm's stop holds (the central's heartbeat): each output
 *              did its on_estop once: the stop STOPS the tool (a
 *              screwdriver turns off, the gripper holds) but does not LOCK
 *              it, so ToolOutputs are still obeyed afterwards (BARC may
 *              open the gripper)
 *   CAN_LOSS   the link to the central is down: each output did its
 *              on_can_loss once (the gripper holds); nobody can command it
 *              but the node's E1+E6 (the safe mode)
 *   SAFE_MODE  E1+E6 ran the tool's safe mode: each output its safe_mode
 * The way back to NORMAL: the stop released, the link up again, or the next
 * ToolOutputs accepted after a safe mode (during a stop they are obeyed and
 * the situation stays ESTOP until it is released). Going back changes no output: they
 * stay where the last situation left them until the central orders.
 *
 * Actions (CAN_ACTION_*): HOLD stays, VALUE goes to the paired value
 * (clamped to the port's limits), OFF goes to 0 (no pulse, 0 %, low).
 * A configuration arrives port by port and applies only on its commit, all
 * at once; a port not in the commit is MODE_OFF.
 */
#ifndef BARC_NODE_TOOL_H
#define BARC_NODE_TOOL_H

#include <stdbool.h>
#include <stdint.h>

#include "can_protocol.h"

/* Every port off, no configuration, situation NORMAL. */
void node_tool_reset(void);

/* Configuration, from the central: frame A and frame B of one port (d, len:
 * the CAN frame's data), kept pending until the commit. */
void node_tool_port_frame_a(const uint8_t *d, uint8_t len);
void node_tool_port_frame_b(const uint8_t *d, uint8_t len);
/* The commit applies only when both frames of every port it names (the bits
 * of `ports`, b0 = T1) arrived since the last commit; otherwise nothing
 * changes and it returns CAN_TREF_CONFIG_INCOMPLETE with the first missing
 * port (1-based) in *missing -- the central sends it again. 0 when applied. */
uint8_t node_tool_config_commit(uint32_t seq, uint16_t ports, uint8_t *missing);

/* Outputs, from the central: one value frame (three ports' values), kept
 * pending until the commit. */
void node_tool_outputs_frame(const uint8_t *d, uint8_t len);
/* The commit returns 0 when applied, CAN_TREF_OUTPUTS_INCOMPLETE when a port
 * it names (the bits of `mask`, b0 = T1) had no value frame since the last
 * commit (*missing, 1-based), CAN_TREF_OUTPUTS_REFUSED while a CAN loss holds
 * or no configuration is applied (a stop does not refuse them). */
uint8_t node_tool_outputs_commit(uint32_t seq, uint16_t mask, uint8_t *missing);

/* The situations. */
void node_tool_stop(bool holds);          /* the central's heartbeat, every pass */
void node_tool_link(bool up);             /* the link's changes */
/* E1+E6: run the safe mode. Returns whether the tool has one (some port
 * not HOLD); without one nothing changes. */
bool node_tool_safe_mode(void);

/* An input port's reading, from the hardware layer (port 0-based). */
void node_tool_set_input(unsigned port, uint16_t raw);

/* What the hardware layer drives and what the status reports (port 0-based). */
uint8_t  node_tool_mode(unsigned port);                 /* CAN_MODE_*; OFF when out of range */
const can_tool_port_t *node_tool_port(unsigned port);   /* applied configuration; NULL when out of range */
uint16_t node_tool_value(unsigned port);                /* output as driven, input as read */
bool     node_tool_is_output(unsigned port);            /* used by the host tests */
uint8_t  node_tool_situation(void);                     /* CAN_TOOL_* */
uint32_t node_tool_config_seq(void);                    /* sequence of the applied configuration */
uint32_t node_tool_outputs_seq(void);                   /* sequence of the last applied outputs */
bool     node_tool_configured(void);                    /* a configuration was applied */
/* Grows whenever a value or a mode changes: the hardware layer re-applies. */
uint32_t node_tool_changes(void);

#endif /* BARC_NODE_TOOL_H */
