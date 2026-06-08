/*
 * ESP32-S3 — Fase 4: receptor CAN-like + configuración de nodos
 *
 * GP17 (TX) → Pico GP9 (RX)
 * GP18 (RX) ← Pico GP8 (TX)
 *
 * Frames recibidos del Pico (Pico → ESP32):
 *   0x10 POS    — steps int32 LE
 *   0x11 EVENT  — [código, 0, 0, 0]
 *   0x12 STATUS — [MD, MH, ML, raw]
 *
 * Frames enviados al Pico (ESP32 → Pico), NODE_ID=0x00 (controlador):
 *   0x21 CFG_MOTOR — [steps_base_hi, steps_base_lo, microsteps, dir_invert]
 *   0x22 CFG_GEAR  — [gear_ratio float32 LE]
 *   0x30 CMD_ZERO  — [0,0,0,0] (cero virtual)
 *
 * Al detectar conexión de un nodo, envía automáticamente su configuración
 * desde node_config.h. Cuando ROS2 esté operativo, reemplaza esta fuente.
 */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "node_config.h"

#define TAG      "ESP32"
#define UART_NUM UART_NUM_1
#define TX_PIN   17
#define RX_PIN   18
#define BAUD     115200
#define BUF      512

/* Protocolo — Pico → ESP32 */
#define NODE_CTR   0x00   /* ID del controlador (ESP32) */
#define NODE_ID    0x01   /* ID J1 (solo nodo activo por ahora) */
#define MSG_POS    0x10
#define MSG_EVENT  0x11
#define MSG_STATUS 0x12

/* Protocolo — ESP32 → Pico */
#define MSG_CFG_MOTOR  0x21
#define MSG_CFG_GEAR   0x22
#define MSG_CMD_ZERO   0x30
#define MSG_REQ_STATUS 0x40   /* solicita estado completo del sensor al nodo */

#define FRAME_LEN 7

/* Eventos */
#define EVT_ZERO_BTN 0x01
#define EVT_ZERO_SER 0x02
#define EVT_MAG_LOST 0x03
#define EVT_MAG_OK   0x04

/* Conversión */
#define DEG_PER_STEP(spr)  (360.0f / (spr))

/* Timeout desconexión */
#define CONN_TIMEOUT_MS 500

/* CRC8 (polinomio 0x07, SMBUS) */
static uint8_t crc8(const uint8_t *data, uint8_t len) {
    uint8_t crc = 0x00;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++)
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
    return crc;
}

/* ── Envío de frames al Pico ─────────────────────────────── */

static void send_raw_frame(uint8_t msg_type, const uint8_t payload[4]) {
    uint8_t f[7];
    f[0] = NODE_CTR;
    f[1] = msg_type;
    f[2] = payload[0]; f[3] = payload[1];
    f[4] = payload[2]; f[5] = payload[3];
    f[6] = crc8(f, 6);
    uart_write_bytes(UART_NUM, f, 7);
}

static void send_motor_config(const node_config_t *cfg) {
    uint8_t p[4] = {
        (uint8_t)(cfg->steps_base >> 8),
        (uint8_t)(cfg->steps_base & 0xFF),
        cfg->microsteps,
        cfg->dir_invert ? 1 : 0
    };
    send_raw_frame(MSG_CFG_MOTOR, p);
    vTaskDelay(pdMS_TO_TICKS(20));
}

static void send_gear_config(const node_config_t *cfg) {
    uint8_t p[4];
    memcpy(p, &cfg->gear_ratio, 4);
    send_raw_frame(MSG_CFG_GEAR, p);
    vTaskDelay(pdMS_TO_TICKS(20));
}

static void send_cmd_zero(void) {
    uint8_t p[4] = {0, 0, 0, 0};
    send_raw_frame(MSG_CMD_ZERO, p);
}

static void send_req_status(void) {
    uint8_t p[4] = {0, 0, 0, 0};
    send_raw_frame(MSG_REQ_STATUS, p);
}

static void send_config_to_node(uint8_t node_id) {
    for (int i = 0; i < 6; i++) {
        if (NODE_CONFIG[i].node_id == node_id && NODE_CONFIG[i].active) {
            send_motor_config(&NODE_CONFIG[i]);
            send_gear_config(&NODE_CONFIG[i]);
            uint32_t spr = (uint32_t)(NODE_CONFIG[i].steps_base *
                                      NODE_CONFIG[i].microsteps *
                                      NODE_CONFIG[i].gear_ratio);
            ESP_LOGI(TAG, "CFG → NODE=0x%02X | base=%d micro=x%d ratio=%.1f | spr=%lu",
                     node_id,
                     NODE_CONFIG[i].steps_base,
                     NODE_CONFIG[i].microsteps,
                     NODE_CONFIG[i].gear_ratio,
                     (unsigned long)spr);
            return;
        }
    }
    ESP_LOGW(TAG, "CFG: no hay config activa para NODE=0x%02X", node_id);
}

/* ── Tarea de consola ────────────────────────────────────── */

static void console_task(void *arg) {
    ESP_LOGI(TAG, "Consola: 'z' = zero virtual | 's' = solicitar estado sensor");
    while (1) {
        uint8_t b;
        int n = uart_read_bytes(UART_NUM_0, &b, 1, pdMS_TO_TICKS(50));
        if (n <= 0) continue;
        if (b == 'z' || b == 'Z') {
            send_cmd_zero();
            ESP_LOGI(TAG, "CMD → Pico: zero virtual enviado");
        } else if (b == 's' || b == 'S') {
            send_req_status();
            ESP_LOGI(TAG, "CMD → Pico: solicitando estado sensor");
        }
    }
}

/* ── app_main ────────────────────────────────────────────── */

void app_main(void) {
    const uart_config_t cfg = {
        .baud_rate = BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    uart_param_config(UART_NUM, &cfg);
    uart_set_pin(UART_NUM, TX_PIN, RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_driver_install(UART_NUM, BUF, BUF, 0, NULL, 0);

    ESP_LOGI(TAG, "=== Fase 4 — receptor CAN-like @ %d baud ===", BAUD);

    uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0);
    xTaskCreate(console_task, "console", 4096, NULL, 3, NULL);

    uint8_t  buf[FRAME_LEN];
    int      filled       = 0;
    int32_t  prev_steps   = 0;
    uint32_t spr_active   = 1600;   /* steps_per_joint_rev del nodo conectado */
    bool     connected    = false;
    uint32_t last_ms      = 0;

    while (1) {
        /* ── Detección de desconexión ── */
        uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        if (connected && last_ms > 0 && (now_ms - last_ms) > CONN_TIMEOUT_MS) {
            ESP_LOGE(TAG, "*** PICO DESCONECTADO (sin frames >%dms) ***", CONN_TIMEOUT_MS);
            connected = false;
            filled    = 0;
        }

        /* ── Leer byte ── */
        uint8_t b;
        if (uart_read_bytes(UART_NUM, &b, 1, pdMS_TO_TICKS(20)) <= 0) continue;

        buf[filled++] = b;
        if (filled < FRAME_LEN) continue;

        /* ── Validar frame ── */
        if (buf[0] != NODE_ID || crc8(buf, 6) != buf[6]) {
            memmove(buf, buf + 1, FRAME_LEN - 1);
            filled = FRAME_LEN - 1;
            continue;
        }

        now_ms  = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        last_ms = now_ms;

        if (!connected) {
            ESP_LOGI(TAG, "*** PICO CONECTADO (NODE=0x%02X) ***", buf[0]);
            connected = true;
            /* Enviar configuración del nodo recién conectado */
            send_config_to_node(buf[0]);
            /* Guardar spr para cálculo de grados */
            for (int i = 0; i < 6; i++) {
                if (NODE_CONFIG[i].node_id == buf[0] && NODE_CONFIG[i].active) {
                    spr_active = (uint32_t)(NODE_CONFIG[i].steps_base *
                                            NODE_CONFIG[i].microsteps *
                                            NODE_CONFIG[i].gear_ratio);
                    break;
                }
            }
        }

        uint8_t msg  = buf[1];
        uint8_t *pay = &buf[2];
        filled = 0;

        switch (msg) {

        case MSG_POS: {
            int32_t steps;
            memcpy(&steps, pay, 4);
            float   deg   = (spr_active > 0) ? (steps * 360.0f / (float)spr_active) : 0.0f;
            int32_t delta = steps - prev_steps;
            const char *dir = (delta > 0) ? "CW " : (delta < 0) ? "CCW" : "---";
            ESP_LOGI(TAG, "POS  [NODE=0x%02X] steps=%+6ld  deg=%+8.2f  %s",
                     buf[0], (long)steps, deg, dir);
            prev_steps = steps;
            break;
        }

        case MSG_EVENT:
            switch (pay[0]) {
            case EVT_ZERO_BTN: ESP_LOGW(TAG, "EVT  [NODE=0x%02X] Zero manual confirmado (boton)",   buf[0]); break;
            case EVT_ZERO_SER: ESP_LOGW(TAG, "EVT  [NODE=0x%02X] Zero virtual confirmado (serial)", buf[0]); break;
            case EVT_MAG_LOST: ESP_LOGE(TAG, "EVT  [NODE=0x%02X] IMAN PERDIDO — fallo sostenido",   buf[0]); break;
            case EVT_MAG_OK:   ESP_LOGW(TAG, "EVT  [NODE=0x%02X] Iman recuperado",                  buf[0]); break;
            default:           ESP_LOGW(TAG, "EVT  [NODE=0x%02X] Desconocido: 0x%02X", buf[0], pay[0]);      break;
            }
            break;

        case MSG_STATUS: {
            /* payload: [flags(MD/MH/ML), AGC, MAG_H, MAG_L] */
            bool     md  = (pay[0] >> 2) & 1;
            bool     mh  = (pay[0] >> 1) & 1;
            bool     ml  =  pay[0]       & 1;
            uint8_t  agc =  pay[1];
            uint16_t mag = ((uint16_t)pay[2] << 8) | pay[3];
            ESP_LOGI(TAG, "STAT [NODE=0x%02X] Iman: %s%s%s | AGC=%3u MAG=%4u",
                     buf[0],
                     md ? "OK" : "NO detectado",
                     mh ? " [muy fuerte]" : "",
                     ml ? " [muy debil]"  : "",
                     agc, mag);
            break;
        }

        default:
            ESP_LOGW(TAG, "MSG desconocido: 0x%02X", msg);
            break;
        }
    }
}
