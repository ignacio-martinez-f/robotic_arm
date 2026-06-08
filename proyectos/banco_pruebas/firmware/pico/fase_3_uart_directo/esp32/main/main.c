/*
 * ESP32-S3 — comunicación UART directa con Pico (sin módulo RS-485)
 * GP17 (TX) → Pico GP9 (RX)
 * GP18 (RX) ← Pico GP8 (TX)
 * GND común obligatorio
 * Envía comandos 'A'-'D'/'a'-'d' cada 2s y espera ACK del Pico
 */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_log.h"

#define TAG       "ESP32"
#define UART_NUM  UART_NUM_1
#define TX_PIN    17
#define RX_PIN    18
#define BAUD      115200
#define BUF       256

static const char cmds[] = {'A','B','C','D','a','b','c','d'};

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

    ESP_LOGI(TAG, "=== UART directo GPIO%d(TX)/GPIO%d(RX) @ %d baud ===",
             TX_PIN, RX_PIN, BAUD);

    int i = 0;
    while (1) {
        char cmd = cmds[i % 8];

        // Enviar comando
        uart_write_bytes(UART_NUM, &cmd, 1);
        ESP_LOGI(TAG, "TX: '%c'", cmd);

        // Vaciar buffer RX antes de leer ACK (evita desfase por bytes acumulados)
        uart_flush_input(UART_NUM);

        // Esperar ACK del Pico (hasta 500ms)
        uint8_t ack = 0;
        int len = uart_read_bytes(UART_NUM, &ack, 1, pdMS_TO_TICKS(500));
        if (len > 0) {
            ESP_LOGI(TAG, "ACK: '%c' %s", ack, ack == cmd ? "OK" : "ERROR");
        } else {
            ESP_LOGW(TAG, "ACK: timeout");
        }

        i++;
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}
