/*
 * Pico — comunicación UART directa con ESP32-S3 (sin módulo RS-485)
 * GP8 (TX) y GP9 (RX) — UART1
 * GP4 (SDA) y GP5 (SCL) — reservados para I2C AS5600 (fase siguiente)
 * Protocolo: recibe char del ESP32, imprime respuesta y devuelve ACK
 */

#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/gpio.h"

#define UART_ID     uart1
#define TX_PIN      8   /* GP8 — pin físico 11 */
#define RX_PIN      9   /* GP9 — pin físico 12 */
#define BAUD        115200

int main(void) {
    stdio_init_all();
    sleep_ms(2000);

    uart_init(UART_ID, BAUD);
    gpio_set_function(TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(RX_PIN, GPIO_FUNC_UART);

    printf("[PICO] UART directo GP%d/GP%d @ %d baud\n", TX_PIN, RX_PIN, BAUD);
    printf("[PICO] GP4/GP5 reservados I2C (AS5600)\n");
    printf("[PICO] esperando comandos del ESP32...\n");

    uint32_t rx_count = 0;

    while (true) {
        if (!uart_is_readable(UART_ID)) continue;

        uint8_t b = uart_getc(UART_ID);
        rx_count++;

        // Respuesta por USB serial
        switch (b) {
            case 'A': printf("[%lu] 'A' → led1 on\n",  rx_count); break;
            case 'B': printf("[%lu] 'B' → led2 on\n",  rx_count); break;
            case 'C': printf("[%lu] 'C' → led3 on\n",  rx_count); break;
            case 'D': printf("[%lu] 'D' → led4 on\n",  rx_count); break;
            case 'a': printf("[%lu] 'a' → led1 off\n", rx_count); break;
            case 'b': printf("[%lu] 'b' → led2 off\n", rx_count); break;
            case 'c': printf("[%lu] 'c' → led3 off\n", rx_count); break;
            case 'd': printf("[%lu] 'd' → led4 off\n", rx_count); break;
            default:  printf("[%lu] 0x%02X\n", rx_count, b);      break;
        }

        // ACK de vuelta al ESP32
        uart_putc(UART_ID, b);
    }
}
