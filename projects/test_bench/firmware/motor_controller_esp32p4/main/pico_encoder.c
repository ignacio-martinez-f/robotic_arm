// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * pico_encoder.c — Communication with the Pico nodes over the CAN bus.
 *
 * Transport: native TWAI + SN65HVD230 transceiver. Functional logic (SYNC,
 * EVT, STATUS, zeroing, connection by timeout) lives here. The Pico side of
 * the protocol, which defines the frame layouts, is
 * sensor_node_rp2040/can_protocol.cpp and config.h; the constants below mirror
 * config.h.
 *
 * can_id (11-bit): (SENDER_NODE_ID << 7) | MSG_TYPE
 *   - Pico → ESP32 frames: NODE_ID = 0x01..0x0F (the sending Pico's id)
 *   - ESP32 → Pico frames: NODE_ID = 0x00 (NODE_CTR)
 *
 * Software filtering: the ESP32 accepts any frame and drops those with
 * NODE_ID = 0x00 (self-echo). In multi-axis, the sender_node_id in the can_id
 * identifies which node sent the frame (POS, EVENT, STATUS).
 */

#include "pico_encoder.h"
#include "node_config.h"
#include "motor.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/twai.h"
#include "esp_log.h"
#include <string.h>
#include <stdatomic.h>

#define TAG "PicoEnc"

/* ── Protocol: message types ─────────────────────────────────────────────── */
/* Pico → ESP32 */
#define MSG_POS         0x10
#define MSG_EVENT       0x11
#define MSG_STATUS      0x12
#define MSG_CALIB       0x13
/* ESP32 → Pico */
#define MSG_CFG_MOTOR   0x21
#define MSG_CFG_GEAR    0x22
#define MSG_CMD_ZERO    0x30
#define MSG_REQ_STATUS  0x40
#define MSG_REQ_CALIB   0x41

/* Event codes */
#define EVT_ZERO_BTN    0x01
#define EVT_ZERO_SER    0x02
#define EVT_MAG_LOST    0x03
#define EVT_MAG_OK      0x04

/* Calibration source codes (same values as ZERO_SRC_* in the Pico's config.h) */
#define ZERO_SRC_BTN    0x00
#define ZERO_SRC_SER    0x01
#define ZERO_SRC_NONE   0xFF

/* Silence on the bus after which the node is declared disconnected [ms] */
#define CONN_TIMEOUT_MS 500

/* can_id encode/decode helpers (same as the Pico's config.h) */
#define CAN_ID_FROM(node, msg)  (((uint32_t)(node) << 7) | (uint32_t)((msg) & 0x7F))
#define CAN_ID_NODE(id)         (((id) >> 7) & 0x0F)
#define CAN_ID_MSG(id)          ((id) & 0x7F)

/* ── Shared atomic variables ─────────────────────────────────────────────── */
_Atomic int32_t g_encoder_steps        = 0;
_Atomic int     g_encoder_connected    = 0;
_Atomic int     g_encoder_magnet_ok    = 0;
_Atomic int     g_encoder_agc          = 0;
_Atomic int     g_encoder_mag          = 0;
_Atomic int     g_encoder_flags        = 0;
_Atomic int     g_zeroing_pending      = 0;
_Atomic int     g_encoder_raw_zero     = 0;
_Atomic int     g_encoder_calib_source = ZERO_SRC_NONE;
_Atomic int     g_encoder_calib_valid  = 0;

/* ── Sending frames to the Pico over CAN ──────────────────────────────────── */
/* Transmits one 4-byte frame from NODE_CTR with the given message type. Waits
 * up to 50 ms for TX space. Returns the TWAI driver's status. */
static esp_err_t send_frame(uint8_t msg_type, const uint8_t payload[4]) {
    twai_message_t msg = {0};
    msg.identifier        = CAN_ID_FROM(NODE_CTR, msg_type);
    msg.data_length_code  = 4;
    memcpy(msg.data, payload, 4);
    return twai_transmit(&msg, pdMS_TO_TICKS(50));
}

/* Sends CFG_MOTOR (steps/rev base, microsteps, direction 0) to the Pico, then
 * waits 20 ms so the Pico can process it. Called when the node connects. */
static void send_motor_config(const node_config_t *cfg) {
    /* The Pico always receives dir=0 — all direction correction is applied on
     * the ESP32 (motor.c and process_frame MSG_POS). */
    uint8_t p[4] = {
        (uint8_t)(cfg->steps_base >> 8),
        (uint8_t)(cfg->steps_base & 0xFF),
        cfg->microsteps,
        0
    };
    send_frame(MSG_CFG_MOTOR, p);
    vTaskDelay(pdMS_TO_TICKS(20));
}

/* Sends CFG_GEAR (gear ratio, float32) to the Pico, then waits 20 ms. Called
 * when the node connects, after send_motor_config. */
static void send_gear_config(const node_config_t *cfg) {
    uint8_t p[4];
    memcpy(p, &cfg->gear_ratio, 4);
    send_frame(MSG_CFG_GEAR, p);
    vTaskDelay(pdMS_TO_TICKS(20));
}

/* Ask the Pico to send a fresh MSG_STATUS (an I2C read of the AS5600 right
 * now). Exposed in pico_encoder.h so cb_srv_refresh in uros can call it and the
 * operator always gets current data, not cached. */
void pico_encoder_send_req_status(void) {
    uint8_t p[4] = {0, 0, 0, 0};
    send_frame(MSG_REQ_STATUS, p);
}

/* Ask the Pico to send a fresh MSG_CALIB. */
static void send_req_calib(void) {
    uint8_t p[4] = {0, 0, 0, 0};
    send_frame(MSG_REQ_CALIB, p);
}

/* ── Received-frame processing ────────────────────────────────────────────── */
/* Handles one frame from the Pico: updates the g_encoder_* atomics and, for
 * zero events, resynchronises g_current_steps and g_target_steps. Called by
 * pico_encoder_task for every frame of the active node. `first_frame` is set
 * after a (re)connection and cleared when the first POS adopts the position. */
static void process_frame(uint8_t sender_node_id, uint8_t msg, const uint8_t *pay,
                          bool *first_frame, bool enc_dir_invert) {
    switch (msg) {

    case MSG_POS: {
        int32_t steps;
        memcpy(&steps, pay, 4);

        /* A position frame means the magnet is valid: the Pico only streams
         * position when the AS5600 is healthy. */
        atomic_store(&g_encoder_magnet_ok, 1);

        /* Physical-mounting correction (encoder and motor inverted). */
        if (enc_dir_invert) steps = -steps;

        /* First POS after (re)connection: adopt the real position */
        if (*first_frame) {
            atomic_store(&g_current_steps, steps);
            atomic_store(&g_target_steps,  steps);
            ESP_LOGI(TAG, "SYNC [NODE=0x%02X] position adopted: %+ld steps",
                     sender_node_id, (long)steps);
            *first_frame = false;
        }

        /* If a virtual zero is in flight, ignore POS until EVT_ZERO_SER. */
        if (!atomic_load(&g_zeroing_pending)) {
            atomic_store(&g_encoder_steps, steps);
        }
        break;
    }

    case MSG_EVENT:
        switch (pay[0]) {
        case EVT_ZERO_BTN:
            atomic_store(&g_current_steps, 0);
            atomic_store(&g_target_steps,  0);
            atomic_store(&g_encoder_steps, 0);
            ESP_LOGW(TAG, "EVT  [NODE=0x%02X] Button zero — system synced to 0",
                     sender_node_id);
            break;
        case EVT_ZERO_SER:
            atomic_store(&g_current_steps,   0);
            atomic_store(&g_target_steps,    0);
            atomic_store(&g_encoder_steps,   0);
            atomic_store(&g_zeroing_pending, 0);
            ESP_LOGW(TAG, "EVT  [NODE=0x%02X] Virtual zero confirmed", sender_node_id);
            break;
        case EVT_MAG_LOST:
            atomic_store(&g_encoder_magnet_ok, 0);
            ESP_LOGE(TAG, "EVT  [NODE=0x%02X] MAGNET LOST — sustained failure",
                     sender_node_id);
            pico_encoder_send_req_status();
            break;
        case EVT_MAG_OK:
            atomic_store(&g_encoder_magnet_ok, 1);
            ESP_LOGW(TAG, "EVT  [NODE=0x%02X] Magnet recovered", sender_node_id);
            pico_encoder_send_req_status();
            break;
        default:
            ESP_LOGW(TAG, "EVT  [NODE=0x%02X] Unknown: 0x%02X",
                     sender_node_id, pay[0]);
            break;
        }
        break;

    case MSG_STATUS: {
        bool     md  = (pay[0] >> 2) & 1;
        bool     mh  = (pay[0] >> 1) & 1;
        bool     ml  =  pay[0]       & 1;
        uint8_t  agc =  pay[1];
        uint16_t mag = ((uint16_t)pay[2] << 8) | pay[3];
        ESP_LOGI(TAG, "STAT [NODE=0x%02X] Magnet: %s%s%s | AGC=%3u MAG=%4u",
                 sender_node_id,
                 md ? "OK" : "NOT detected",
                 mh ? " [too strong]" : "",
                 ml ? " [too weak]"   : "",
                 agc, mag);
        atomic_store(&g_encoder_agc,   agc);
        atomic_store(&g_encoder_mag,   mag);
        atomic_store(&g_encoder_flags, pay[0]);
        /* Magnet usable = detected and not too weak (matches the Pico's own
         * streaming gate). A status heartbeat with this clear means the encoder
         * is not trustworthy even though the node is online. */
        atomic_store(&g_encoder_magnet_ok, (md && !ml) ? 1 : 0);
        break;
    }

    case MSG_CALIB: {
        uint16_t raw_zero = (uint16_t)pay[0] | ((uint16_t)pay[1] << 8);
        uint8_t  src      = pay[2];
        const char *src_str = (src == ZERO_SRC_BTN) ? "BTN"
                            : (src == ZERO_SRC_SER) ? "SER"
                            : (src == ZERO_SRC_NONE) ? "NONE" : "???";
        ESP_LOGI(TAG, "CALIB [NODE=0x%02X] raw_zero=%u source=%s",
                 sender_node_id, raw_zero, src_str);
        atomic_store(&g_encoder_raw_zero,     raw_zero);
        atomic_store(&g_encoder_calib_source, src);
        atomic_store(&g_encoder_calib_valid,  1);
        break;
    }

    default:
        ESP_LOGW(TAG, "Unknown MSG: 0x%02X [NODE=0x%02X]", msg, sender_node_id);
        break;
    }
}

/* ── Public API ──────────────────────────────────────────────────────────── */

bool pico_encoder_usable(void) {
    return atomic_load(&g_encoder_connected) && atomic_load(&g_encoder_magnet_ok);
}

void pico_encoder_send_zero(void) {
    /* Broadcast: the can_id does not encode a target, so every Pico on the bus
     * accepts this frame and zeroes. */
    uint8_t p[4] = {0, 0, 0, 0};
    if (send_frame(MSG_CMD_ZERO, p) == ESP_OK) {
        ESP_LOGI(TAG, "CMD_ZERO broadcast");
    } else {
        ESP_LOGW(TAG, "CMD_ZERO TX fail");
    }
}

/* Installs and starts the TWAI driver (250 kbps, accept-all filter). On
 * failure it logs and returns, leaving the encoder link down. */
void pico_encoder_init(void) {
    ESP_LOGI(TAG, "pico_encoder_init: entering");

    ESP_LOGI(TAG, "pico_encoder_init: TX=GPIO%d RX=GPIO%d",
             (int)CAN_TX_GPIO, (int)CAN_RX_GPIO);
    twai_general_config_t g_cfg = TWAI_GENERAL_CONFIG_DEFAULT(
        CAN_TX_GPIO, CAN_RX_GPIO, TWAI_MODE_NORMAL);
    twai_timing_config_t  t_cfg = CAN_TIMING;
    twai_filter_config_t  f_cfg = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    ESP_LOGI(TAG, "pico_encoder_init: configs prepared");

    esp_err_t r = twai_driver_install(&g_cfg, &t_cfg, &f_cfg);
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "twai_driver_install fail: %s", esp_err_to_name(r));
        return;
    }
    ESP_LOGI(TAG, "pico_encoder_init: driver installed");

    r = twai_start();
    if (r != ESP_OK) {
        ESP_LOGE(TAG, "twai_start fail: %s", esp_err_to_name(r));
        return;
    }
    ESP_LOGI(TAG, "TWAI start OK @ 250 kbps, TX=GPIO%d RX=GPIO%d",
             CAN_TX_GPIO, CAN_RX_GPIO);
}

/* Task body: recovers the bus after BUS_OFF, declares the node disconnected
 * after CONN_TIMEOUT_MS of silence, releases a stuck zeroing after 1 s, then
 * receives one frame (20 ms timeout) and passes it to process_frame. On the
 * first frame after a connection it sends the motor and gear configuration and
 * requests status and calibration. */
void pico_encoder_task(void *pvParameters) {
    /* Serves the first active node of NODE_CONFIG (J1). The can_id carries the
     * sender node id, so more nodes could share the bus without changing it. */
    const node_config_t *node = NULL;
    for (int i = 0; i < 6; i++) {
        if (NODE_CONFIG[i].active) { node = &NODE_CONFIG[i]; break; }
    }
    if (!node) {
        ESP_LOGW(TAG, "No active nodes in NODE_CONFIG — task ending");
        vTaskDelete(NULL);
        return;
    }

    bool     connected     = false;
    bool     first_frame   = false;
    uint32_t last_ms       = 0;
    uint32_t zeroing_ms    = 0;

    ESP_LOGI(TAG, "Waiting for NODE=0x%02X on the CAN bus...", node->node_id);

    while (1) {
        uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);

        /* ── TWAI bus-off auto-recovery ──
         * The legacy driver does not leave BUS_OFF on its own. Mirror the Pico's
         * MCP2515 recovery: on BUS_OFF initiate recovery, and once it returns to
         * STOPPED, restart it. Without this a transient bus fault would leave the
         * encoder link dead until a full reboot. */
        twai_status_info_t tw;
        if (twai_get_status_info(&tw) == ESP_OK) {
            if (tw.state == TWAI_STATE_BUS_OFF) {
                ESP_LOGW(TAG, "TWAI BUS_OFF — initiating recovery");
                twai_initiate_recovery();
                atomic_store(&g_encoder_connected, 0);
                atomic_store(&g_encoder_magnet_ok, 0);
            } else if (tw.state == TWAI_STATE_STOPPED) {
                ESP_LOGW(TAG, "TWAI recovered — restarting");
                twai_start();
            }
        }

        /* ── Disconnection timeout ── */
        if (connected && last_ms > 0 && (now_ms - last_ms) > CONN_TIMEOUT_MS) {
            ESP_LOGE(TAG, "*** NODE=0x%02X DISCONNECTED (no frames >%d ms) ***",
                     node->node_id, CONN_TIMEOUT_MS);
            connected = false;
            first_frame = false;
            atomic_store(&g_encoder_connected, 0);
            atomic_store(&g_encoder_magnet_ok, 0);
        }

        /* ── g_zeroing_pending timeout (1 s without EVT_ZERO_SER) ── */
        if (atomic_load(&g_zeroing_pending)) {
            if (zeroing_ms == 0) zeroing_ms = now_ms;
            if ((now_ms - zeroing_ms) > 1000) {
                ESP_LOGW(TAG, "ZERO timeout — Pico did not confirm EVT_ZERO_SER, releasing POS block");
                atomic_store(&g_zeroing_pending, 0);
                zeroing_ms = 0;
            }
        } else {
            zeroing_ms = 0;
        }

        /* ── Receive one CAN frame with a short timeout ── */
        twai_message_t msg;
        esp_err_t r = twai_receive(&msg, pdMS_TO_TICKS(20));
        if (r != ESP_OK) continue;

        uint8_t sender = CAN_ID_NODE(msg.identifier);
        uint8_t mtype  = CAN_ID_MSG(msg.identifier);

        /* Self-echo: drop frames the ESP32 put on the bus. */
        if (sender == NODE_CTR) continue;

        /* Only the node served by this task is accepted; others are dropped. */
        if (sender != node->node_id) {
            ESP_LOGD(TAG, "frame from NODE=0x%02X dropped (inactive)", sender);
            continue;
        }

        /* Valid frame — update last_seen and process */
        last_ms = now_ms;

        if (!connected) {
            ESP_LOGI(TAG, "*** NODE=0x%02X CONNECTED ***", node->node_id);
            connected   = true;
            first_frame = true;
            atomic_store(&g_encoder_connected, 1);
            send_motor_config(node);
            send_gear_config(node);
            pico_encoder_send_req_status();
            send_req_calib();   /* sync raw_zero+source on connect */
            uint32_t spr = NODE_SPR(*node);
            ESP_LOGI(TAG, "CFG → NODE=0x%02X | base=%d micro=x%d ratio=%.1f | spr=%lu",
                     node->node_id, node->steps_base, node->microsteps,
                     node->gear_ratio, (unsigned long)spr);
        }

        process_frame(sender, mtype, msg.data, &first_frame, node->encoder_dir_invert);
    }
}
