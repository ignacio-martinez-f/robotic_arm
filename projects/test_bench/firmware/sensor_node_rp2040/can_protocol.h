// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#ifndef CAN_PROTOCOL_H
#define CAN_PROTOCOL_H

#include <stdint.h>

/* CAN transport (MCP2515) and the node's message set.
 * Frame layouts are documented in can_protocol.cpp. */

void can_init(void);   /* SPI + MCP2515 at 250 kbps, normal mode */

void can_send_pos(int32_t steps);                        /* MSG_POS */
void can_send_event(uint8_t code);                       /* MSG_EVENT */
void can_send_status(uint8_t md, uint8_t mh, uint8_t ml);/* MSG_STATUS */
void can_send_calib(void);                               /* MSG_CALIB, read from flash */

/* Drain the RX buffer and handle controller frames.
 * Sets *zero_cmd when a zero command (MSG_CMD_ZERO) is received. */
void can_poll_rx(bool *zero_cmd);

/* Reset the MCP2515 if it enters a bus error state. Internally rate-limited to
 * ~1 Hz, so it is safe to call every loop iteration. */
void can_recovery_tick(void);

#endif /* CAN_PROTOCOL_H */
