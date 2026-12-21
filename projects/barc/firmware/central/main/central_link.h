// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * central_link.h - the central's side of the link with the node, the
 * mirror of node/node_link.h: the boards' own contract (can_protocol.h).
 * Pure logic: the host tests compile it (test/test_central_link.c).
 *
 * The central ACCEPTS the node while its statuses arrive with this
 * CAN_PROTOCOL_VERSION, the last one within CAN_LINK_TIMEOUT_MS; it says so
 * in its heartbeat (CAN_HB_ACCEPT_NODE). The link is UP while the central
 * accepts the node and the node's last status says it accepts the central.
 * Down for CAN_LINK_TIMEOUT_MS after having been up, or never up: the
 * arming checklist fails CHECK_CAN; down while armed is a silent stop
 * (STOP_CAN_SILENT), handled by the caller. BARC never sees this protocol,
 * only those answers.
 */
#ifndef BARC_CENTRAL_LINK_H
#define BARC_CENTRAL_LINK_H

#include <stdbool.h>
#include <stdint.h>

#include "can_protocol.h"

/* What changed in the link between two calls of central_link_step. */
typedef enum {
    CENTRAL_LINK_NO_CHANGE,
    CENTRAL_LINK_WENT_UP,
    CENTRAL_LINK_WENT_DOWN,
} central_link_change_t;

/* Forgets the node: not heard, link down. `now_ms` starts the silence timer. */
void central_link_reset(uint32_t now_ms);

/* A node status arrived at `now_ms` [ms]. */
void central_link_status(const can_node_status_t *s, uint32_t now_ms);

/* Once a pass: the link's state at `now_ms` [ms], and what changed since the
 * last one. */
central_link_change_t central_link_step(uint32_t now_ms);

/* Whether the node is heard on our protocol within the timeout. */
bool central_link_accepts_node(void);

/* Whether the link is up: the central accepts the node and the node accepts
 * the central. */
bool central_link_up(void);

/* The node was heard on another protocol (its version, else 0): CHECK_NODE
 * and a line in the log. */
uint16_t central_link_other_version(void);

/* The node's last good status (zeroed until one arrives). */
const can_node_status_t *central_link_node(void);

/* The heartbeat's flags for this pass (CAN_HB_*): the arm `armed`, a `stop`
 * latched, the arm `moving`, plus whether the node is accepted. */
uint8_t central_link_hb_flags(bool armed, bool stop, bool moving);

#endif /* BARC_CENTRAL_LINK_H */
