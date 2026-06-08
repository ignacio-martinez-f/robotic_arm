/*
 * pico_encoder.c — Comunicación con nodos Pico via CAN bus (Fase 5)
 *
 * Migrado de UART (fase_4) a CAN nativo (TWAI del ESP32-S3) + transceiver
 * SN65HVD230. Toda la lógica funcional (SYNC, EVT, STATUS, zeroing, conexion
 * por timeout) se conserva — solo cambia el transporte.
 *
 * Esquema can_id (11 bits): (NODE_ID_emisor << 7) | MSG_TYPE
 *   - Frames Pico → ESP32: NODE_ID = 0x01..0x0F (id del Pico que envía)
 *   - Frames ESP32 → Pico: NODE_ID = 0x00 (NODE_CTR)
 *
 * Filtrado por software: el ESP32 acepta cualquier frame y descarta los que
 * tengan NODE_ID = 0x00 (self-echo). En multi-eje, el sender_node_id del
 * can_id identifica qué nodo envió el frame (POS, EVENT, STATUS).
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

/* ── Protocolo: tipos de mensaje (mismos valores que fase_4) ─────────────── */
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

/* Códigos de evento */
#define EVT_ZERO_BTN    0x01
#define EVT_ZERO_SER    0x02
#define EVT_MAG_LOST    0x03
#define EVT_MAG_OK      0x04

/* Códigos de source de calibración (espejo del Pico) */
#define ZERO_SRC_BTN    0x00
#define ZERO_SRC_SER    0x01
#define ZERO_SRC_NONE   0xFF

/* Timeout de desconexión */
#define CONN_TIMEOUT_MS 500

/* Helpers de encoding/decoding can_id (mismos que el Pico) */
#define CAN_ID_FROM(node, msg)  (((uint32_t)(node) << 7) | (uint32_t)((msg) & 0x7F))
#define CAN_ID_NODE(id)         (((id) >> 7) & 0x0F)
#define CAN_ID_MSG(id)          ((id) & 0x7F)

/* ── Variables atómicas compartidas ─────────────────────────────────────── */
_Atomic int32_t g_encoder_steps        = 0;
_Atomic int     g_encoder_connected    = 0;
_Atomic int     g_encoder_agc          = 0;
_Atomic int     g_encoder_mag          = 0;
_Atomic int     g_encoder_flags        = 0;
_Atomic int     g_zeroing_pending      = 0;
_Atomic int     g_encoder_raw_zero     = 0;
_Atomic int     g_encoder_calib_source = ZERO_SRC_NONE;
_Atomic int     g_encoder_calib_valid  = 0;

/* ── Envío de frames al Pico via CAN ─────────────────────────────────────── */
static esp_err_t send_frame(uint8_t msg_type, const uint8_t payload[4]) {
    twai_message_t msg = {0};
    msg.identifier        = CAN_ID_FROM(NODE_CTR, msg_type);
    msg.data_length_code  = 4;
    memcpy(msg.data, payload, 4);
    return twai_transmit(&msg, pdMS_TO_TICKS(50));
}

static void send_motor_config(const node_config_t *cfg) {
    /* El Pico siempre recibe dir=0 — toda corrección de dirección se aplica
     * en el ESP32 (motor.c y process_frame MSG_POS). */
    uint8_t p[4] = {
        (uint8_t)(cfg->steps_base >> 8),
        (uint8_t)(cfg->steps_base & 0xFF),
        cfg->microsteps,
        0
    };
    send_frame(MSG_CFG_MOTOR, p);
    vTaskDelay(pdMS_TO_TICKS(20));
}

static void send_gear_config(const node_config_t *cfg) {
    uint8_t p[4];
    memcpy(p, &cfg->gear_ratio, 4);
    send_frame(MSG_CFG_GEAR, p);
    vTaskDelay(pdMS_TO_TICKS(20));
}

/* Pide al Pico que envie un MSG_STATUS fresco (lectura I2C del AS5600 al
 * momento). Expuesto en pico_encoder.h para que cb_srv_refresh del uros lo
 * llame y el operario reciba siempre datos actuales, no cacheados. */
void pico_encoder_send_req_status(void) {
    uint8_t p[4] = {0, 0, 0, 0};
    send_frame(MSG_REQ_STATUS, p);
}

/* Pide al Pico que envie un MSG_CALIB fresco. */
static void send_req_calib(void) {
    uint8_t p[4] = {0, 0, 0, 0};
    send_frame(MSG_REQ_CALIB, p);
}

/* ── Procesado de frame recibido ─────────────────────────────────────────── */
static void process_frame(uint8_t sender_node_id, uint8_t msg, const uint8_t *pay,
                          bool *first_frame, bool enc_dir_invert) {
    switch (msg) {

    case MSG_POS: {
        int32_t steps;
        memcpy(&steps, pay, 4);

        /* Corrección de montaje físico (encoder y motor invertidos). */
        if (enc_dir_invert) steps = -steps;

        /* Primera vez que llega POS tras (re)conexión: adoptar posición real */
        if (*first_frame) {
            atomic_store(&g_current_steps, steps);
            atomic_store(&g_target_steps,  steps);
            ESP_LOGI(TAG, "SYNC [NODE=0x%02X] posicion adoptada: %+ld steps",
                     sender_node_id, (long)steps);
            *first_frame = false;
        }

        /* Si hay un zero virtual en tránsito, ignorar POS hasta EVT_ZERO_SER. */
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
            ESP_LOGW(TAG, "EVT  [NODE=0x%02X] Zero boton — sistema sincronizado a 0",
                     sender_node_id);
            break;
        case EVT_ZERO_SER:
            atomic_store(&g_current_steps,   0);
            atomic_store(&g_target_steps,    0);
            atomic_store(&g_encoder_steps,   0);
            atomic_store(&g_zeroing_pending, 0);
            ESP_LOGW(TAG, "EVT  [NODE=0x%02X] Zero virtual confirmado", sender_node_id);
            break;
        case EVT_MAG_LOST:
            ESP_LOGE(TAG, "EVT  [NODE=0x%02X] IMAN PERDIDO — fallo sostenido",
                     sender_node_id);
            pico_encoder_send_req_status();
            break;
        case EVT_MAG_OK:
            ESP_LOGW(TAG, "EVT  [NODE=0x%02X] Iman recuperado", sender_node_id);
            pico_encoder_send_req_status();
            break;
        default:
            ESP_LOGW(TAG, "EVT  [NODE=0x%02X] Desconocido: 0x%02X",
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
        ESP_LOGI(TAG, "STAT [NODE=0x%02X] Iman: %s%s%s | AGC=%3u MAG=%4u",
                 sender_node_id,
                 md ? "OK" : "NO detectado",
                 mh ? " [muy fuerte]" : "",
                 ml ? " [muy debil]"  : "",
                 agc, mag);
        atomic_store(&g_encoder_agc,   agc);
        atomic_store(&g_encoder_mag,   mag);
        atomic_store(&g_encoder_flags, pay[0]);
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
        ESP_LOGW(TAG, "MSG desconocido: 0x%02X [NODE=0x%02X]", msg, sender_node_id);
        break;
    }
}

/* ── API pública ─────────────────────────────────────────────────────────── */

void pico_encoder_send_zero(void) {
    /* Broadcast: todos los nodos activos reciben CMD_ZERO. En el esquema
     * actual el can_id no distingue target — todos los Picos del bus van
     * a aceptar este frame y harán zero. Si en el futuro se quiere zerear
     * solo un nodo específico, codificar target en el can_id. */
    uint8_t p[4] = {0, 0, 0, 0};
    if (send_frame(MSG_CMD_ZERO, p) == ESP_OK) {
        ESP_LOGI(TAG, "CMD_ZERO broadcast");
    } else {
        ESP_LOGW(TAG, "CMD_ZERO TX fail");
    }
}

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

void pico_encoder_task(void *pvParameters) {
    /* Por ahora gestiona el primer nodo activo (J1) — el can_id permite
     * extender a multi-eje sin tocar la estructura del bus. */
    const node_config_t *node = NULL;
    for (int i = 0; i < 6; i++) {
        if (NODE_CONFIG[i].active) { node = &NODE_CONFIG[i]; break; }
    }
    if (!node) {
        ESP_LOGW(TAG, "Sin nodos activos en NODE_CONFIG — tarea finalizada");
        vTaskDelete(NULL);
        return;
    }

    bool     connected     = false;
    bool     first_frame   = false;
    uint32_t last_ms       = 0;
    uint32_t zeroing_ms    = 0;

    ESP_LOGI(TAG, "Esperando NODE=0x%02X via CAN bus...", node->node_id);

    while (1) {
        uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);

        /* ── Timeout de desconexión ── */
        if (connected && last_ms > 0 && (now_ms - last_ms) > CONN_TIMEOUT_MS) {
            ESP_LOGE(TAG, "*** NODE=0x%02X DESCONECTADO (sin frames >%dms) ***",
                     node->node_id, CONN_TIMEOUT_MS);
            connected = false;
            first_frame = false;
            atomic_store(&g_encoder_connected, 0);
        }

        /* ── Timeout de g_zeroing_pending (1 s sin EVT_ZERO_SER) ── */
        if (atomic_load(&g_zeroing_pending)) {
            if (zeroing_ms == 0) zeroing_ms = now_ms;
            if ((now_ms - zeroing_ms) > 1000) {
                ESP_LOGW(TAG, "ZERO timeout — Pico no confirmó EVT_ZERO_SER, liberando bloqueo POS");
                atomic_store(&g_zeroing_pending, 0);
                zeroing_ms = 0;
            }
        } else {
            zeroing_ms = 0;
        }

        /* ── Recibir un frame CAN con timeout corto ── */
        twai_message_t msg;
        esp_err_t r = twai_receive(&msg, pdMS_TO_TICKS(20));
        if (r != ESP_OK) continue;

        uint8_t sender = CAN_ID_NODE(msg.identifier);
        uint8_t mtype  = CAN_ID_MSG(msg.identifier);

        /* Self-echo: descartar frames que el ESP32 puso en el bus. */
        if (sender == NODE_CTR) continue;

        /* En banco solo J1, validamos por node_id. Cuando haya multi-eje,
         * cada nodo activo tendrá su propio task o un dispatcher. */
        if (sender != node->node_id) {
            ESP_LOGD(TAG, "frame de NODE=0x%02X descartado (no activo)", sender);
            continue;
        }

        /* Frame válido — actualizar last_seen y procesar */
        last_ms = now_ms;

        if (!connected) {
            ESP_LOGI(TAG, "*** NODE=0x%02X CONECTADO ***", node->node_id);
            connected   = true;
            first_frame = true;
            atomic_store(&g_encoder_connected, 1);
            send_motor_config(node);
            send_gear_config(node);
            pico_encoder_send_req_status();
            send_req_calib();   /* sincroniza raw_zero+source al conectar */
            uint32_t spr = NODE_SPR(*node);
            ESP_LOGI(TAG, "CFG → NODE=0x%02X | base=%d micro=x%d ratio=%.1f | spr=%lu",
                     node->node_id, node->steps_base, node->microsteps,
                     node->gear_ratio, (unsigned long)spr);
        }

        process_frame(sender, mtype, msg.data, &first_frame, node->encoder_dir_invert);
    }
}
