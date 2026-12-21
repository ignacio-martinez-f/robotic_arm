// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#ifndef CAN_PROTOCOL_H
#define CAN_PROTOCOL_H

#include <stdint.h>

/* CAN transport (MCP2515) and the node's message set.
 * Frame layouts are documented in can_protocol.cpp. */

/* Initialises SPI1 and the MCP2515 at 250 kbps in normal mode. Called once at
 * boot, before any other can_* function. */
void can_init(void);

/* Sends MSG_POS with the signed joint position `steps` [steps]. Called every
 * loop period while the magnet is valid. */
void can_send_pos(int32_t steps);

/* Sends MSG_EVENT with one EVT_* code. Called on a zero or a magnet change. */
void can_send_event(uint8_t code);

/* Sends MSG_STATUS with the AS5600 magnet flags (md = detected, mh = too
 * strong, ml = too weak; 0 or 1 each) plus a fresh AGC and magnitude read.
 * Called at boot, on magnet changes, on request and as a heartbeat. */
void can_send_status(uint8_t md, uint8_t mh, uint8_t ml);

/* Sends MSG_CALIB with the zero and its source as stored in flash. Called at
 * boot, after each zero and on request. */
void can_send_calib(void);

/* Drains the RX buffer and handles the controller frames. Sets *zero_cmd when
 * a zero command (MSG_CMD_ZERO) is received. Called once per loop period. */
void can_poll_rx(bool *zero_cmd);

/* Resets the MCP2515 if it enters a bus error state. Internally rate-limited to
 * ~1 Hz, so it is safe to call every loop iteration. */
void can_recovery_tick(void);

#endif /* CAN_PROTOCOL_H */
