// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * hw_can.c - the CAN bus of PCB-Central: the ESP32-P4's TWAI controller
 * through an SN65HVD230 module (hw_io.h). The bus runs at 250 kbit/s and
 * the peers are the RP2040 nodes (MCP2515).
 *
 * Standard 11-bit ids, every frame accepted (the caller sorts them).
 * hw_can_send never blocks: a full TX queue (or a bus that is not running)
 * drops the frame and counts it. hw_can_service, once a pass, reads the
 * error counters and recovers from bus-off: initiate the recovery
 * when the state is BUS_OFF, start the controller again once the recovery
 * has left it STOPPED.
 */
#include "hw_io.h"

#include <string.h>

#include "can_protocol.h"
#include "driver/twai.h"
#include "freertos/FreeRTOS.h"

/* TWAI TX = GPIO20, RX = GPIO21. TX goes to the SN65HVD230's D pin, RX comes from its R pin. */
#define CAN_TX_PIN GPIO_NUM_20
#define CAN_RX_PIN GPIO_NUM_21

/* Queue lengths [frames]. The TX queue is deep because the arm sends several
 * frames per control tick and must never block. */
#define CAN_TX_QUEUE 16
#define CAN_RX_QUEUE 64

#if CAN_BITRATE_KBPS == 250
#define CAN_TIMING() TWAI_TIMING_CONFIG_250KBITS()
#elif CAN_BITRATE_KBPS == 125
#define CAN_TIMING() TWAI_TIMING_CONFIG_125KBITS()
#elif CAN_BITRATE_KBPS == 500
#define CAN_TIMING() TWAI_TIMING_CONFIG_500KBITS()
#elif CAN_BITRATE_KBPS == 1000
#define CAN_TIMING() TWAI_TIMING_CONFIG_1MBITS()
#else
#error "CAN_BITRATE_KBPS: no TWAI timing for this bit rate"
#endif

/* Guards s_stats, which the control task and the readers of hw_can_stats
 * share. */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static hw_can_stats_t s_stats;
static bool s_ready;

/* Installs the TWAI driver (accept-all filter, normal mode) and starts it.
 * Returns ESP_ERR_INVALID_STATE when already up; on a start failure the
 * driver is uninstalled again. */
esp_err_t hw_can_init(void)
{
    if (s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_NORMAL);
    g.tx_queue_len = CAN_TX_QUEUE;
    g.rx_queue_len = CAN_RX_QUEUE;
    twai_timing_config_t t = CAN_TIMING();
    twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    esp_err_t err = twai_driver_install(&g, &t, &f);
    if (err != ESP_OK) {
        return err;
    }
    err = twai_start();
    if (err != ESP_OK) {
        twai_driver_uninstall();
        return err;
    }
    s_ready = true;
    return ESP_OK;
}

/* Queues one standard frame without waiting. Returns false, and counts the
 * frame in tx_dropped, when the bus is not up, the arguments are invalid or
 * the TX queue is full. */
bool hw_can_send(uint16_t id, const uint8_t *data, uint8_t len)
{
    bool ok = false;
    if (s_ready && len <= 8 && id <= 0x7FFu && (data || len == 0)) {
        twai_message_t m;
        memset(&m, 0, sizeof m);
        m.identifier = id;
        m.data_length_code = len;
        if (len) {
            memcpy(m.data, data, len);
        }
        ok = twai_transmit(&m, 0) == ESP_OK;
    }
    if (!ok) {
        portENTER_CRITICAL(&s_lock);
        s_stats.tx_dropped++;
        portEXIT_CRITICAL(&s_lock);
    }
    return ok;
}

/* Takes one standard data frame from the RX queue, waiting at most
 * timeout_ms [ms]. Returns false when none arrived or the frame was
 * extended or remote. */
bool hw_can_receive(uint16_t *id, uint8_t data[8], uint8_t *len, uint32_t timeout_ms)
{
    if (!s_ready) {
        return false;
    }
    /* Round a non-zero timeout up to a whole tick: at 100 Hz pdMS_TO_TICKS
     * of a few ms is 0. */
    TickType_t ticks = 0;
    if (timeout_ms) {
        ticks = pdMS_TO_TICKS(timeout_ms);
        if (ticks == 0) {
            ticks = 1;
        }
    }
    twai_message_t m;
    if (twai_receive(&m, ticks) != ESP_OK) {
        return false;
    }
    /* Standard data frames only: an extended or remote frame is not ours. */
    if (m.extd || m.rtr) {
        return false;
    }
    uint8_t n = m.data_length_code > 8 ? 8 : m.data_length_code;
    *id = (uint16_t)m.identifier;
    *len = n;
    memcpy(data, m.data, n);
    return true;
}

/* One service pass: recovers a bus-off controller (or restarts a stopped
 * one) and refreshes the error counters in the stats. Called once per
 * control pass. */
void hw_can_service(void)
{
    if (!s_ready) {
        return;
    }
    twai_status_info_t s;
    if (twai_get_status_info(&s) != ESP_OK) {
        return;
    }
    bool bus_off = false;
    if (s.state == TWAI_STATE_BUS_OFF) {
        /* Recovery runs 128 x 11 recessive bits, then leaves it STOPPED. */
        bus_off = twai_initiate_recovery() == ESP_OK;
    } else if (s.state == TWAI_STATE_STOPPED) {
        twai_start();
    }
    portENTER_CRITICAL(&s_lock);
    s_stats.tec = s.tx_error_counter > 255 ? 255 : (uint8_t)s.tx_error_counter;
    s_stats.rec = s.rx_error_counter > 255 ? 255 : (uint8_t)s.rx_error_counter;
    s_stats.rx_missed = s.rx_missed_count + s.rx_overrun_count;
    if (bus_off) {
        s_stats.bus_off++;
    }
    portEXIT_CRITICAL(&s_lock);
}

/* Copies the counters (a consistent snapshot) into *out. */
void hw_can_stats(hw_can_stats_t *out)
{
    if (!out) {
        return;
    }
    portENTER_CRITICAL(&s_lock);
    *out = s_stats;
    portEXIT_CRITICAL(&s_lock);
}
