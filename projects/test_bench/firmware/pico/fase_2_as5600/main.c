#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/flash.h"
#include "hardware/sync.h"

// ── Pines ────────────────────────────────────────────────────────────────────
#define I2C_PORT    i2c0
#define SDA_PIN     4       // GP4  (pin 6)
#define SCL_PIN     5       // GP5  (pin 7)
#define BTN_PIN     22      // GP22 (pin 29) — botón Set 0, activo LOW
#define LED_PIN     PICO_DEFAULT_LED_PIN
#define I2C_FREQ    400000  // 400 kHz

// ── AS5600 ───────────────────────────────────────────────────────────────────
#define AS5600_ADDR     0x36
#define REG_CONF_H      0x07
#define REG_STATUS      0x0B
#define REG_RAW_ANGLE_H 0x0C

#define HYST_3LSB   0x30

// ── Flash — almacenamiento del offset de calibración ─────────────────────────
// Último sector de la flash (evita solapar el programa)
#define FLASH_CALIB_OFFSET  (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)
#define CALIB_MAGIC         0xA55600CA  // identificador de datos válidos

typedef struct {
    uint32_t magic;
    uint16_t raw_zero;  // lectura absoluta del AS5600 en el cero máquina
    uint8_t  source;    // 0=manual (botón), 1=virtual (por serial)
    uint8_t  _pad;
} CalibData;

// ── Botón ────────────────────────────────────────────────────────────────────
#define BTN_HOLD_MS     5000  // tiempo de presión para confirmar
#define LED_FLASHES     5
#define LED_FLASH_MS    500

// ─────────────────────────────────────────────────────────────────────────────

static bool as5600_read16(uint8_t reg, uint16_t *out) {
    uint8_t buf[2];
    if (i2c_write_blocking(I2C_PORT, AS5600_ADDR, &reg, 1, true)  < 0) return false;
    if (i2c_read_blocking (I2C_PORT, AS5600_ADDR, buf,  2, false) < 0) return false;
    *out = ((uint16_t)buf[0] << 8) | buf[1];
    return true;
}

static bool as5600_read_status(uint8_t *status) {
    uint8_t reg = REG_STATUS;
    if (i2c_write_blocking(I2C_PORT, AS5600_ADDR, &reg, 1, true)  < 0) return false;
    return i2c_read_blocking(I2C_PORT, AS5600_ADDR, status, 1, false) >= 0;
}

static void as5600_set_hysteresis(uint8_t hyst) {
    uint8_t reg = REG_CONF_H, current;
    i2c_write_blocking(I2C_PORT, AS5600_ADDR, &reg, 1, true);
    i2c_read_blocking (I2C_PORT, AS5600_ADDR, &current, 1, false);
    uint8_t buf[2] = { REG_CONF_H, (current & 0xCF) | hyst };
    i2c_write_blocking(I2C_PORT, AS5600_ADDR, buf, 2, false);
}

// Guarda calibración en el último sector de flash
static void calib_save(uint16_t raw_zero, uint8_t source) {
    CalibData data = {
        .magic    = CALIB_MAGIC,
        .raw_zero = raw_zero,
        .source   = source,
    };
    // El buffer debe ser múltiplo de FLASH_PAGE_SIZE (256 bytes)
    uint8_t buf[FLASH_PAGE_SIZE];
    memset(buf, 0xFF, sizeof(buf));
    memcpy(buf, &data, sizeof(data));

    uint32_t ints = save_and_disable_interrupts();
    flash_range_erase  (FLASH_CALIB_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(FLASH_CALIB_OFFSET, buf, FLASH_PAGE_SIZE);
    restore_interrupts(ints);
}

// Carga calibración desde flash; devuelve true si hay datos válidos
static bool calib_load(uint16_t *raw_zero, uint8_t *source) {
    const CalibData *d = (const CalibData *)(XIP_BASE + FLASH_CALIB_OFFSET);
    if (d->magic != CALIB_MAGIC) return false;
    *raw_zero = d->raw_zero;
    *source   = d->source;
    return true;
}

// Parpadeo de confirmación bloqueante (se ejecuta solo una vez al confirmar)
static void led_confirm(void) {
    for (int i = 0; i < LED_FLASHES; i++) {
        gpio_put(LED_PIN, 1); sleep_ms(LED_FLASH_MS);
        gpio_put(LED_PIN, 0); sleep_ms(LED_FLASH_MS);
    }
}

// ─────────────────────────────────────────────────────────────────────────────

int main(void) {
    stdio_init_all();
    sleep_ms(2000);

    // I2C
    i2c_init(I2C_PORT, I2C_FREQ);
    gpio_set_function(SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(SDA_PIN);
    gpio_pull_up(SCL_PIN);

    // LED
    gpio_init(LED_PIN);
    gpio_set_dir(LED_PIN, GPIO_OUT);

    // Botón Set 0 — pull-up interno, activo LOW
    gpio_init(BTN_PIN);
    gpio_set_dir(BTN_PIN, GPIO_IN);
    gpio_pull_up(BTN_PIN);

    printf("\n=== AS5600 — Encoder con cero maquina persistente ===\n");

    as5600_set_hysteresis(HYST_3LSB);

    // Verificar imán
    uint8_t status;
    if (as5600_read_status(&status)) {
        uint8_t md = (status >> 5) & 1;
        uint8_t mh = (status >> 3) & 1;
        uint8_t ml = (status >> 4) & 1;
        printf("Iman: %s\n", md ? "OK" : "NO detectado");
        if (mh) printf("AVISO: iman demasiado fuerte\n");
        if (ml) printf("AVISO: iman demasiado debil\n");
    } else {
        printf("ERROR: AS5600 no responde\n");
        while (true) tight_loop_contents();
    }

    // Lectura inicial
    uint16_t raw_prev = 0;
    as5600_read16(REG_RAW_ANGLE_H, &raw_prev);
    raw_prev &= 0x0FFF;

    // Cargar calibración desde flash o usar posición actual como cero
    uint16_t raw_zero;
    uint8_t  calib_source;
    int32_t  acum;

    if (calib_load(&raw_zero, &calib_source)) {
        // Calcular posición actual relativa al cero guardado
        int16_t init_rel = (int16_t)raw_prev - (int16_t)raw_zero;
        if (init_rel >  2048) init_rel -= 4096;
        if (init_rel < -2048) init_rel += 4096;
        acum = init_rel;
        printf("Offset cargado desde flash (%s)\n",
               calib_source == 0 ? "manual" : "virtual");
    } else {
        raw_zero = raw_prev;
        acum     = 0;
        printf("Sin calibracion guardada — posicion actual = cero\n");
    }

    printf("Presiona 'z' + Enter para cero virtual\n");
    printf("Mantener BTN (GP%d) 5s para cero manual persistente\n\n", BTN_PIN);

    const char *dir = "---";
    uint32_t btn_press_ms    = 0;
    bool     btn_was_pressed = false;
    bool     btn_saved       = false;  // bloquea re-guardado hasta soltar

    while (true) {
        // ── Leer serial (cero virtual con 'z') ───────────────────────────────
        int c = getchar_timeout_us(0);
        if (c == 'z' || c == 'Z') {
            uint16_t raw_now;
            as5600_read16(REG_RAW_ANGLE_H, &raw_now);
            raw_now  &= 0x0FFF;
            raw_zero  = raw_now;
            acum      = 0;
            calib_save(raw_zero, 1);  // source=1 (virtual)
            gpio_put(LED_PIN, 1); sleep_ms(200);
            gpio_put(LED_PIN, 0);
            printf("\n[CERO VIRTUAL guardado en flash]\n");
        }

        // ── Leer botón (cero manual persistente) ─────────────────────────────
        bool btn = !gpio_get(BTN_PIN);  // activo LOW
        uint32_t now_ms = to_ms_since_boot(get_absolute_time());

        if (btn && !btn_was_pressed) {
            btn_press_ms = now_ms;
            btn_saved    = false;   // nueva presión — habilitar guardado
        }
        if (!btn) {
            btn_press_ms = 0;
            btn_saved    = false;   // soltar siempre resetea
        }
        btn_was_pressed = btn;

        uint32_t btn_held_ms = (btn && btn_press_ms > 0) ? (now_ms - btn_press_ms) : 0;

        if (btn_press_ms > 0 && btn_held_ms >= BTN_HOLD_MS && !btn_saved) {
            uint16_t raw_now;
            as5600_read16(REG_RAW_ANGLE_H, &raw_now);
            raw_now  &= 0x0FFF;
            raw_zero  = raw_now;
            acum      = 0;
            calib_save(raw_zero, 0);  // source=0 (manual)
            printf("\n[GUARDANDO...]\n");
            led_confirm();
            printf("[CERO MAQUINA MANUAL guardado en flash]\n");
            btn_press_ms = 0;
            btn_saved    = true;   // bloquear hasta que se suelte el botón
        }

        // ── Leer ángulo ───────────────────────────────────────────────────────
        uint16_t raw;
        if (!as5600_read16(REG_RAW_ANGLE_H, &raw)) {
            printf("Error de lectura\r");
            sleep_ms(20);
            continue;
        }
        raw &= 0x0FFF;

        int16_t diff = (int16_t)raw - (int16_t)raw_prev;
        if (diff >  2048) diff -= 4096;
        if (diff < -2048) diff += 4096;

        acum += diff;

        if      (diff >  2) dir = "CW  >>>";
        else if (diff < -2) dir = "CCW <<<";

        float abs_deg = (float)raw      * 360.0f / 4096.0f;
        float rel_rad = (float)acum     * 6.2832f / 4096.0f;  // 2π
        int32_t vueltas = acum / 4096;

        // Indicador de progreso del botón
        char btn_str[16] = "";
        if (btn_held_ms > 0) {
            int seg = (BTN_HOLD_MS - btn_held_ms) / 1000 + 1;
            snprintf(btn_str, sizeof(btn_str), " [BTN %ds]", seg);
        }

        printf("Abs:%7.2f deg | Rel:%+8.4f rad | V:%4d | %-7s%s          \r",
               abs_deg, rel_rad, vueltas, dir, btn_str);
        fflush(stdout);

        raw_prev = raw;
        sleep_ms(20);  // 50 Hz
    }

    return 0;
}
