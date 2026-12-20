// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * CAN protocol over MCP2515 (SPI) + SN65HVD230 transceiver, 250 kbps.
 *
 * can_id (11-bit standard): (NODE_ID << 7) | MSG_TYPE  (see config.h)
 *
 * TX frames (this node -> controller):
 *   MSG_POS    int32 steps, little-endian
 *   MSG_EVENT  [event code, 0, 0, 0]
 *   MSG_STATUS [flags(md/mh/ml), agc, mag_hi, mag_lo]
 *   MSG_CALIB  [raw_zero_lo, raw_zero_hi, source, 0]
 *
 * RX frames (controller -> this node):
 *   MSG_CFG_MOTOR  [steps_base_hi, steps_base_lo, microsteps, dir_invert]
 *   MSG_CFG_GEAR   gear_ratio float32, little-endian
 *   MSG_CMD_ZERO   (no payload) set virtual zero
 *   MSG_REQ_STATUS request a sensor status frame
 *   MSG_REQ_CALIB  request the stored zero+source
 */

#include "can_protocol.h"
#include "config.h"
#include "as5600.h"
#include "storage.h"
#include "mcp2515_lib/mcp2515.h"
#include "pico/stdlib.h"
#include "hardware/spi.h"
#include "hardware/gpio.h"
#include <string.h>

static MCP2515 *g_mcp = nullptr;

/* Consecutive TX failures; reset to 0 on a successful send. A run of 4+ is a
 * recovery trigger that catches a stuck controller (ALLTXBUSY, brown-out,
 * glitch) the error counters alone may miss. */
static uint32_t g_consecutive_fails = 0;

void can_init(void) {
    spi_init(SPI_PORT, 1 * 1000 * 1000);
    gpio_set_function(PIN_SCK,  GPIO_FUNC_SPI);
    gpio_set_function(PIN_MOSI, GPIO_FUNC_SPI);
    gpio_set_function(PIN_MISO, GPIO_FUNC_SPI);
    gpio_init(PIN_INT); gpio_set_dir(PIN_INT, GPIO_IN); gpio_pull_up(PIN_INT);

    static MCP2515 mcp(SPI_PORT, PIN_CS);
    g_mcp = &mcp;
    g_mcp->reset();
    g_mcp->setBitrate(CAN_250KBPS, MCP_8MHZ);
    g_mcp->setNormalMode();
}

static MCP2515::ERROR send_frame(uint8_t msg_type, const uint8_t payload[4]) {
    can_frame f = {0};
    f.can_id  = CAN_ID_FROM(NODE_ID, msg_type);
    f.can_dlc = 4;
    memcpy(f.data, payload, 4);
    MCP2515::ERROR r = g_mcp->sendMessage(&f);
    if (r == MCP2515::ERROR_OK) g_consecutive_fails = 0;
    else                        g_consecutive_fails++;
    return r;
}

void can_send_pos(int32_t steps) {
    uint8_t p[4] = {
        (uint8_t)(steps         & 0xFF),
        (uint8_t)((steps >>  8) & 0xFF),
        (uint8_t)((steps >> 16) & 0xFF),
        (uint8_t)((steps >> 24) & 0xFF)
    };
    send_frame(MSG_POS, p);
}

void can_send_event(uint8_t code) {
    uint8_t p[4] = { code, 0, 0, 0 };
    send_frame(MSG_EVENT, p);
}

void can_send_status(uint8_t md, uint8_t mh, uint8_t ml) {
    uint8_t agc = 0; uint16_t mag = 0;
    as5600_read_agc_mag(&agc, &mag);
    uint8_t flags = (uint8_t)((md ? 0x04 : 0) | (mh ? 0x02 : 0) | (ml ? 0x01 : 0));
    uint8_t p[4]  = { flags, agc, (uint8_t)(mag >> 8), (uint8_t)(mag & 0xFF) };
    send_frame(MSG_STATUS, p);
}

void can_send_calib(void) {
    uint16_t rz; uint8_t sr;
    storage_peek_zero(&rz, &sr);
    uint8_t p[4] = { (uint8_t)(rz & 0xFF), (uint8_t)((rz >> 8) & 0xFF), sr, 0 };
    send_frame(MSG_CALIB, p);
}

static void handle_frame(uint8_t msg, const uint8_t *pay, bool *zero_cmd) {
    switch (msg) {

    case MSG_CFG_MOTOR: {
        uint16_t sb = ((uint16_t)pay[0] << 8) | pay[1];
        uint8_t  ms = pay[2];
        bool     di = pay[3] != 0;
        if (sb > 0 && ms > 0) {
            config_set_dir_invert(di);
            config_set_steps_per_rev((uint32_t)sb * ms);
        }
        break;
    }

    case MSG_CFG_GEAR: {
        float gr;
        memcpy(&gr, pay, 4);
        if (gr > 0.0f) config_apply_gear(gr);
        break;
    }

    case MSG_CMD_ZERO:
        *zero_cmd = true;
        break;

    case MSG_REQ_STATUS: {
        uint8_t st = 0;
        as5600_read_status(&st);
        bool md = (st >> 5) & 1;
        bool mh = (st >> 3) & 1;
        bool ml = (st >> 4) & 1;
        can_send_status(md, mh, ml);
        break;
    }

    case MSG_REQ_CALIB:
        can_send_calib();
        break;

    default:
        break;
    }
}

void can_poll_rx(bool *zero_cmd) {
    can_frame f;
    while (g_mcp->readMessage(&f) == MCP2515::ERROR_OK) {
        uint8_t sender = CAN_ID_NODE(f.can_id);
        uint8_t msg    = CAN_ID_MSG(f.can_id);
        if (sender != NODE_CTR) continue;   /* ignore non-controller senders (multi-axis) */
        handle_frame(msg, f.data, zero_cmd);
    }
}

void can_recovery_tick(void) {
    /* TEC > 100 → near error-passive (limit 127). EFLG.TXBO (bit 5) → already
     * bus-off, a reset is required to recover. 4+ consecutive TX failures →
     * the chip is stuck. Also clear RX overflow flags (bits 6,7). The check is
     * time-based, not frame-based: in bus-off, sendMessage may block and the
     * caller's frame counter stalls, so a frame-based check might never run. */
    static uint64_t next_check_us = 0;
    if (next_check_us != 0 && (int64_t)(time_us_64() - next_check_us) < 0) return;
    next_check_us = time_us_64() + 1000000;   /* ~1 Hz */

    uint8_t tec  = g_mcp->errorCountTX();
    uint8_t eflg = g_mcp->getErrorFlags();
    if (eflg & 0xC0) g_mcp->clearRXnOVRFlags();
    if (tec > 100 || (eflg & 0x20) || g_consecutive_fails >= 4) {
        g_mcp->reset();
        g_mcp->setBitrate(CAN_250KBPS, MCP_8MHZ);
        g_mcp->setNormalMode();
        g_consecutive_fails = 0;
    }
}
