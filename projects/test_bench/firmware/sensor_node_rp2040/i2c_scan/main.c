#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"

#define I2C_PORT    i2c0
#define SDA_PIN     4
#define SCL_PIN     5
#define I2C_FREQ    100000  // 100 kHz

int main(void) {
    stdio_init_all();
    sleep_ms(2000);  // Esperar a que el monitor serial se conecte

    // Inicializar I2C
    i2c_init(I2C_PORT, I2C_FREQ);
    gpio_set_function(SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(SDA_PIN);  // Pull-up interno (respaldo)
    gpio_pull_up(SCL_PIN);

    printf("\n=== Escaner I2C ===\n");
    printf("SDA: GP%d  SCL: GP%d  Freq: %d Hz\n\n", SDA_PIN, SCL_PIN, I2C_FREQ);

    int encontrados = 0;

    for (int addr = 0x08; addr < 0x78; addr++) {
        uint8_t buf;
        int ret = i2c_read_blocking(I2C_PORT, addr, &buf, 1, false);

        if (ret >= 0) {
            printf("Dispositivo encontrado en: 0x%02X", addr);
            if (addr == 0x36) printf("  <-- AS5600");
            printf("\n");
            encontrados++;
        }
    }

    if (encontrados == 0) {
        printf("No se encontraron dispositivos.\n");
        printf("Verifica: VCC, GND, SDA/SCL, y pull-ups.\n");
    } else {
        printf("\nTotal: %d dispositivo(s) encontrado(s).\n", encontrados);
    }

    // Repetir cada 3 segundos
    while (true) {
        sleep_ms(3000);
        printf("\n--- Reescaneo ---\n");
        encontrados = 0;
        for (int addr = 0x08; addr < 0x78; addr++) {
            uint8_t buf;
            if (i2c_read_blocking(I2C_PORT, addr, &buf, 1, false) >= 0) {
                printf("0x%02X", addr);
                if (addr == 0x36) printf(" (AS5600)");
                printf("\n");
                encontrados++;
            }
        }
        if (encontrados == 0) printf("Sin dispositivos.\n");
    }

    return 0;
}
