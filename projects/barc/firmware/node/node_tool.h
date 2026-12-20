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
 *              open the gripper; the owner, 2026-12-01)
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

void node_tool_reset(void);

/* Configuration, from the central. The commit applies only when both
 * frames of every port it names arrived since the last commit; otherwise
 * nothing changes and it returns CAN_TREF_CONFIG_INCOMPLETE with the first
 * missing port (1-based) in *missing -- the central sends it again. 0 when
 * applied. */
void node_tool_port_frame_a(const uint8_t *d, uint8_t len);
void node_tool_port_frame_b(const uint8_t *d, uint8_t len);
uint8_t node_tool_config_commit(uint32_t seq, uint16_t ports, uint8_t *missing);

/* Outputs, from the central. The commit returns 0 when applied,
 * CAN_TREF_OUTPUTS_INCOMPLETE when a port it names had no value frame since
 * the last commit (*missing, 1-based), CAN_TREF_OUTPUTS_REFUSED while a
 * stop or a CAN loss holds or no configuration is applied. */
void node_tool_outputs_frame(const uint8_t *d, uint8_t len);
uint8_t node_tool_outputs_commit(uint32_t seq, uint16_t mask, uint8_t *missing);

/* The situations. */
void node_tool_stop(bool holds);          /* the central's heartbeat, every pass */
void node_tool_link(bool up);             /* the link's changes */
/* E1+E6: run the safe mode. Returns whether the tool has one (some port
 * not HOLD); without one nothing changes. */
bool node_tool_safe_mode(void);

/* Inputs, read by the hardware layer. */
void node_tool_set_input(unsigned port, uint16_t raw);

/* What the hardware layer drives and what the status reports. */
uint8_t  node_tool_mode(unsigned port);
const can_tool_port_t *node_tool_port(unsigned port);
uint16_t node_tool_value(unsigned port);
bool     node_tool_is_output(unsigned port);
uint8_t  node_tool_situation(void);
uint32_t node_tool_config_seq(void);
uint32_t node_tool_outputs_seq(void);
bool     node_tool_configured(void);
/* Grows whenever a value or a mode changes: the hardware layer re-applies. */
uint32_t node_tool_changes(void);

#endif /* BARC_NODE_TOOL_H */
