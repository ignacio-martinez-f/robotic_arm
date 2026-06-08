/*
 * Pico — recibe comandos estilo Arduino por RS-485 y responde por USB serial
 * Protocolo: A/B/C/D = led on, a/b/c/d = led off (igual que ejemplo Arduino)
 */

#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/gpio.h"

#define RS485_UART  uart1
#define TX_PIN      4   /* GP4 — pin físico 6 */
#define RX_PIN      5   /* GP5 — pin físico 7 */
#define BAUD        9600

int main(void) {
    stdio_init_all();
    sleep_ms(2000);

    uart_init(RS485_UART, BAUD);
    gpio_set_function(TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(RX_PIN, GPIO_FUNC_UART);

    printf("[PICO] GP%d @ %d baud — esperando comandos\n", RX_PIN, BAUD);

    uint32_t last_hb = to_ms_since_boot(get_absolute_time());
    uint32_t rx_count = 0;
    uint8_t  last_byte = 0;

    while (true) {
        // Heartbeat cada 5 s para confirmar que el Pico sigue vivo
        uint32_t now = to_ms_since_boot(get_absolute_time());
        if (now - last_hb >= 5000) {
            printf("[DBG] t=%lus rx=%lu last=0x%02X\n",
                   (unsigned long)(now / 1000), (unsigned long)rx_count, last_byte);
            last_hb = now;
        }

        if (!uart_is_readable(RS485_UART)) continue;

        uint8_t b = uart_getc(RS485_UART);
        last_byte = b;
        rx_count++;

        // Respuesta estilo Arduino
        switch (b) {
            case 'A': printf("led1 on\n");  break;
            case 'B': printf("led2 on\n");  break;
            case 'C': printf("led3 on\n");  break;
            case 'D': printf("led4 on\n");  break;
            case 'a': printf("led1 off\n"); break;
            case 'b': printf("led2 off\n"); break;
            case 'c': printf("led3 off\n"); break;
            case 'd': printf("led4 off\n"); break;
            default:  printf("RX 0x%02X '%c'\n", b, (b >= 0x20 && b < 0x7F) ? b : '.'); break;
        }
    }
}
