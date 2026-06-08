#include <stdio.h>
#include "pico/stdlib.h"

// LED integrado del Pico (GP25 en Pico original RP2040)
#define LED_PIN     PICO_DEFAULT_LED_PIN
#define BLINK_MS    500

int main(void) {
    // Inicializar USB serial (para monitor)
    stdio_init_all();

    gpio_init(LED_PIN);
    gpio_set_dir(LED_PIN, GPIO_OUT);

    int ciclo = 0;

    while (true) {
        gpio_put(LED_PIN, 1);
        sleep_ms(BLINK_MS);
        gpio_put(LED_PIN, 0);
        sleep_ms(BLINK_MS);

        ciclo++;
        printf("Ciclo %d — Pico funcionando correctamente\n", ciclo);
    }

    return 0;
}
