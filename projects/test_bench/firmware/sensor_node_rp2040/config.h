// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#ifndef CONFIG_H
#define CONFIG_H

#include <stdint.h>

/* Shared board, timing and CAN-protocol definitions for the sensor node. */

/* ── Board pin map ─────────────────────────────────────── */
/* SPI1 → MCP2515 CAN controller */
#define SPI_PORT   spi1
#define PIN_SCK    10
#define PIN_MOSI   11
#define PIN_MISO   12
#define PIN_CS     13
#define PIN_INT    14   /* unused: RX is polled */
/* I2C0 → AS5600 encoder */
#define I2C_PORT   i2c0
#define SDA_PIN    4
#define SCL_PIN    5
/* GPIO */
#define BTN_PIN      22
#define LED_PIN      PICO_DEFAULT_LED_PIN
#define BTN_HOLD_MS  5000   /* hold the button this long to set zero */
#define LED_FLASHES  5
#define LED_FLASH_MS 200

/* ── Encoder conversion ────────────────────────────────── */
#define COUNTS_PER_REV 4096   /* AS5600 is 12-bit */

/* ── Loop timing ───────────────────────────────────────── */
#define PERIOD_US        6897 /* position rate ~145 Hz */
#define MAG_CHECK_FRAMES 145  /* magnet status check every ~1 s */
#define STATUS_HEARTBEAT_FRAMES 30 /* with an invalid magnet, send a status frame
                                      every ~0.2 s (under the controller's link
                                      timeout) so the node stays observable as
                                      online-but-faulted instead of going silent */

/* ── CAN protocol ──────────────────────────────────────── */
/* can_id (11-bit standard): (NODE_ID << 7) | MSG_TYPE
 *   NODE_ID  4 bits (0 = controller, 1 = J1, ..., 7 = TOOL)
 *   MSG_TYPE 7 bits */
#define NODE_ID    0x01   /* this node: J1 */
#define NODE_CTR   0x00   /* controller (ESP32) */

#define CAN_ID_FROM(node, msg)  (((uint32_t)(node) << 7) | (uint32_t)((msg) & 0x7F))
#define CAN_ID_NODE(id)         (((id) >> 7) & 0x0F)
#define CAN_ID_MSG(id)          ((id) & 0x7F)

/* Message types (payload layouts documented in can_protocol.cpp). */
#define MSG_POS         0x10
#define MSG_EVENT       0x11
#define MSG_STATUS      0x12
#define MSG_CALIB       0x13
#define MSG_CFG_MOTOR   0x21
#define MSG_CFG_GEAR    0x22
#define MSG_CMD_ZERO    0x30
#define MSG_REQ_STATUS  0x40
#define MSG_REQ_CALIB   0x41

/* Event codes (MSG_EVENT payload[0]). */
#define EVT_ZERO_BTN    0x01
#define EVT_ZERO_SER    0x02
#define EVT_MAG_LOST    0x03
#define EVT_MAG_OK      0x04

/* Zero-reference source (stored in flash and reported in MSG_CALIB). */
#define ZERO_SRC_BTN    0x00   /* set via the GP22 button */
#define ZERO_SRC_SER    0x01   /* set via MSG_CMD_ZERO from the controller */
#define ZERO_SRC_NONE   0xFF   /* not calibrated */

#endif /* CONFIG_H */
