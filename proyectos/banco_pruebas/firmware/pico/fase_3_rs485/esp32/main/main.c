/*
 * ESP32-S3 — envía comandos estilo Arduino ('A','B','C','D') cada 2 s
 * Protocolo: A/B/C/D enciende led, a/b/c/d apaga led (igual que ejemplo Arduino)
 */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_log.h"

#define TAG        "ESP32"
#define UART_NUM   UART_NUM_1
#define TX_PIN     17
#define RX_PIN     18
#define BAUD       9600
#define BUF        256

static const char cmds[] = {'A', 'B', 'C', 'D', 'a', 'b', 'c', 'd'};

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

    ESP_LOGI(TAG, "=== ESP32 TX @ %d baud — comandos estilo Arduino ===", BAUD);

    int i = 0;
    while (1) {
        char cmd = cmds[i % 8];
        uart_write_bytes(UART_NUM, &cmd, 1);
        ESP_LOGI(TAG, "TX: '%c' (0x%02X)", cmd, (uint8_t)cmd);
        i++;
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}
