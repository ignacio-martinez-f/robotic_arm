/*
 * Escaner I2C continuo CON TIMEOUT (debug de cableado MPU6050).
 * Nunca se cuelga: si un bus esta trabado, las lecturas hacen timeout y reporta (nada).
 * i2c0 (GP4/GP5, AS5600 0x36) | i2c1 (GP6/GP7, MPU 0x68).
 */
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/gpio.h"

#define TMO_US 2000

static void scan(i2c_inst_t *bus, const char *name) {
    printf("%-12s: ", name);
    int found = 0;
    for (uint8_t a = 0x08; a < 0x78; a++) {
        uint8_t d;
        if (i2c_read_timeout_us(bus, a, &d, 1, false, TMO_US) >= 0) { printf("0x%02X ", a); found++; }
    }
    if (!found) printf("(nada)");
    printf("\n");
}

int main(void) {
    stdio_init_all();
    i2c_init(i2c0, 100000);
    gpio_set_function(4, GPIO_FUNC_I2C); gpio_set_function(5, GPIO_FUNC_I2C);
    gpio_pull_up(4); gpio_pull_up(5);
    i2c_init(i2c1, 100000);
    gpio_set_function(6, GPIO_FUNC_I2C); gpio_set_function(7, GPIO_FUNC_I2C);
    gpio_pull_up(6); gpio_pull_up(7);

    sleep_ms(2000);
    printf("\n=== Scanner I2C continuo (timeout, no se cuelga) ===\n");
    printf("Esperado: i2c0 -> 0x36 (AS5600) [+0x68 si MPU ahi]  |  i2c1 -> 0x68 (MPU)\n\n");

    while (true) {
        scan(i2c0, "i2c0 GP4/5");
        scan(i2c1, "i2c1 GP6/7");
        printf("----\n");
        sleep_ms(700);
    }
}
