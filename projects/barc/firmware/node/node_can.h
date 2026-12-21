// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_can.h - the MCP2515 on SPI0 (SCK GP2, MOSI GP3, MISO GP4, CS GP5,
 * INT GP1), 8 MHz crystal, CAN_BITRATE_KBPS of can_protocol.h. Driver:
 * mcp2515/ (a Pico SDK port of autowp/arduino-mcp2515, MIT).
 *
 * Everything runs from the main loop, no interrupt handler: node_can_poll()
 * drains the MCP2515's two RX buffers into a ring whenever its INT pin is
 * low, and the loop calls it between the I2C reads, while a send waits for
 * a TX buffer, and while it waits for the next pass, so a burst of frames
 * (a tool configuration: 21 frames) is not lost in the two buffers.
 */
#ifndef BARC_NODE_CAN_H
#define BARC_NODE_CAN_H

#include <stdbool.h>
#include <stdint.h>

/* SPI and pins, then the MCP2515 (node_can_reinit). True when it came up. */
bool node_can_init(void);
/* Reset, bit rate, normal mode. True when the MCP2515 took it. */
bool node_can_reinit(void);
/* The last (re)initialisation worked: frames are sent and received. */
bool node_can_ok(void);

/* The MCP2515 answers on SPI with its bit timing and in normal mode. */
bool node_can_responds(void);
/* The MCP2515 went bus-off (its transmit error counter overflowed). */
bool node_can_bus_off(void);
/* Clear the RX overflow and error interrupt flags (after counting them). */
void node_can_service(void);

/* Move the frames waiting in the MCP2515 into the RX ring (nothing when its
 * INT pin is high). Called often, as described above. */
void node_can_poll(void);
/* The next frame received (standard ids only), oldest first. */
bool node_can_recv(uint16_t *id, uint8_t *data, uint8_t *len);

/* Queue a frame, waiting up to wait_us for a TX buffer (polling RX). */
bool node_can_send(uint16_t id, const uint8_t *data, uint8_t len, uint32_t wait_us);

uint8_t  node_can_tec(void);                /* the MCP2515's transmit error counter */
uint8_t  node_can_rec(void);                /* the MCP2515's receive error counter */
uint32_t node_can_tx_fails_in_a_row(void);  /* sends that failed since the last good one */
/* NOT WIRED IN. Nothing calls this. It was meant to report the total count
 * of failed sends for diagnostics. Missing: a field in DIAG or in the
 * console's status line that carries it. */
uint32_t node_can_tx_fails(void);
uint32_t node_can_rx_lost(void);      /* ring full, or the MCP2515's own overflows */
uint32_t node_can_reinits(void);      /* initialisations since boot, the first included */
uint32_t node_can_rx_count(void);     /* frames received since boot */

#endif /* BARC_NODE_CAN_H */
