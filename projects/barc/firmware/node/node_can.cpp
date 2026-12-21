// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_can.cpp - the MCP2515 (node_can.h). The CAN protocol itself (ids,
 * layouts) is in common/can_protocol.h.
 */
#include "node_can.h"

#include <string.h>

#include "hardware/gpio.h"
#include "hardware/spi.h"
#include "pico/stdlib.h"

#include "can_protocol.h"
#include "mcp2515/mcp2515.h"
#include "node_config.h"

#define SPI_PORT spi0

#if NODE_CAN_CRYSTAL_MHZ != 8
#error "only the 8 MHz crystal of the PCB is mapped"
#endif
#if CAN_BITRATE_KBPS == 125
#define BITRATE CAN_125KBPS
#define CNF2    MCP_8MHz_125kBPS_CFG2
#elif CAN_BITRATE_KBPS == 250
#define BITRATE CAN_250KBPS
#define CNF2    MCP_8MHz_250kBPS_CFG2
#elif CAN_BITRATE_KBPS == 500
#define BITRATE CAN_500KBPS
#define CNF2    MCP_8MHz_500kBPS_CFG2
#elif CAN_BITRATE_KBPS == 1000
#define BITRATE CAN_1000KBPS
#define CNF2    MCP_8MHz_1000kBPS_CFG2
#else
#error "CAN_BITRATE_KBPS not mapped to the MCP2515 at 8 MHz"
#endif

/* MCP2515 registers and instructions read directly (the driver keeps them private). */
#define REG_CANSTAT 0x0Eu
#define REG_CNF2    0x29u
#define REG_EFLG    0x2Du
#define INSTR_READ  0x03u
#define EFLG_RXOVR  0xC0u
#define EFLG_TXBO   0x20u

static MCP2515 *mcp = nullptr;
static bool ok = false;
static uint32_t fails_row = 0, fails = 0, rx_lost = 0, reinits = 0, rx_count = 0;

static struct {
    uint16_t id;
    uint8_t  len;
    uint8_t  data[8];
} ring[NODE_CAN_RX_RING];
static unsigned ring_head = 0, ring_count = 0;

/* Reads one MCP2515 register over SPI (the driver keeps its own reader private). */
static uint8_t read_reg(uint8_t reg)
{
    uint8_t tx[3] = {INSTR_READ, reg, 0}, rx[3];
    gpio_put(NODE_PIN_CAN_CS, 0);
    spi_write_read_blocking(SPI_PORT, tx, rx, 3);
    gpio_put(NODE_PIN_CAN_CS, 1);
    return rx[2];
}

bool node_can_init(void)
{
    spi_init(SPI_PORT, NODE_CAN_SPI_HZ);
    gpio_set_function(NODE_PIN_CAN_SCK, GPIO_FUNC_SPI);
    gpio_set_function(NODE_PIN_CAN_MOSI, GPIO_FUNC_SPI);
    gpio_set_function(NODE_PIN_CAN_MISO, GPIO_FUNC_SPI);
    gpio_init(NODE_PIN_CAN_INT);
    gpio_set_dir(NODE_PIN_CAN_INT, GPIO_IN);
    gpio_pull_up(NODE_PIN_CAN_INT);
    static MCP2515 m(SPI_PORT, NODE_PIN_CAN_CS);   /* sets CS high */
    mcp = &m;
    return node_can_reinit();
}

bool node_can_reinit(void)
{
    reinits++;
    ok = mcp->reset() == MCP2515::ERROR_OK &&          /* resets, accepts every frame */
         mcp->setBitrate(BITRATE, MCP_8MHZ) == MCP2515::ERROR_OK &&
         mcp->setNormalMode() == MCP2515::ERROR_OK;
    fails_row = 0;
    return ok;
}

bool node_can_ok(void)
{
    return ok;
}

bool node_can_responds(void)
{
    /* A missing chip reads all ones or all zeros; CNF2 holds the bit timing
     * written, and CANSTAT's OPMOD (b7..b5) is 0 in normal mode. */
    return read_reg(REG_CNF2) == CNF2 && (read_reg(REG_CANSTAT) & 0xE0u) == 0;
}

bool node_can_bus_off(void)
{
    return (read_reg(REG_EFLG) & EFLG_TXBO) != 0;
}

void node_can_service(void)
{
    const uint8_t ef = read_reg(REG_EFLG);
    if (ef & EFLG_RXOVR) {
        rx_lost++;
        mcp->clearRXnOVRFlags();
    }
    mcp->clearERRIF();
    mcp->clearMERR();
}

void node_can_poll(void)
{
    if (!ok || gpio_get(NODE_PIN_CAN_INT)) {
        return;                                        /* nothing pending */
    }
    can_frame f;
    for (int n = 0; n < 4; n++) {                      /* both buffers, and what came meanwhile */
        if (mcp->readMessage(&f) != MCP2515::ERROR_OK) {
            break;
        }
        if (f.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) {
            continue;                                  /* not ours: standard data frames only */
        }
        if (ring_count == NODE_CAN_RX_RING) {
            rx_lost++;
            continue;
        }
        const unsigned at = (ring_head + ring_count) % NODE_CAN_RX_RING;
        ring[at].id = (uint16_t)(f.can_id & CAN_SFF_MASK);
        ring[at].len = f.can_dlc > 8 ? 8 : f.can_dlc;
        memcpy(ring[at].data, f.data, 8);
        ring_count++;
        rx_count++;
    }
}

bool node_can_recv(uint16_t *id, uint8_t *data, uint8_t *len)
{
    node_can_poll();
    if (ring_count == 0) {
        return false;
    }
    *id = ring[ring_head].id;
    *len = ring[ring_head].len;
    memcpy(data, ring[ring_head].data, 8);
    ring_head = (ring_head + 1) % NODE_CAN_RX_RING;
    ring_count--;
    return true;
}

bool node_can_send(uint16_t id, const uint8_t *data, uint8_t len, uint32_t wait_us)
{
    if (!ok) {
        return false;
    }
    can_frame f;
    memset(&f, 0, sizeof f);
    f.can_id = id & CAN_SFF_MASK;
    f.can_dlc = len > 8 ? 8 : len;
    memcpy(f.data, data, f.can_dlc);
    /* Three TX buffers: when all are busy wait for one, still receiving. */
    const uint32_t t0 = time_us_32();
    MCP2515::ERROR r;
    while ((r = mcp->sendMessage(&f)) == MCP2515::ERROR_ALLTXBUSY && time_us_32() - t0 < wait_us) {
        node_can_poll();
        busy_wait_us_32(50);
    }
    if (r == MCP2515::ERROR_OK) {
        fails_row = 0;
        return true;
    }
    fails_row++;
    fails++;
    return false;
}

uint8_t node_can_tec(void)
{
    return ok ? mcp->errorCountTX() : 0;
}

uint8_t node_can_rec(void)
{
    return ok ? mcp->errorCountRX() : 0;
}

uint32_t node_can_tx_fails_in_a_row(void)
{
    return fails_row;
}

/* NOT WIRED IN. Nothing calls this. It was meant to report the total count
 * of failed sends for diagnostics. Missing: a field in DIAG or in the
 * console's status line that carries it. */
uint32_t node_can_tx_fails(void)
{
    return fails;
}

uint32_t node_can_rx_lost(void)
{
    return rx_lost;
}

uint32_t node_can_reinits(void)
{
    return reinits;
}

uint32_t node_can_rx_count(void)
{
    return rx_count;
}
