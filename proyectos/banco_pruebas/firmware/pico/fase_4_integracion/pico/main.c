/*
 * Pico — Fase 4: AS5600 → pasos junta → frames CAN-like por UART
 *
 * I2C:   GP4 (SDA, pin 6)  / GP5 (SCL, pin 7)  → AS5600
 * UART:  GP8 (TX,  pin 11) / GP9 (RX,  pin 12) → ESP32
 * Botón: GP22 (pin 29) — mantener 5s → zero manual persistente
 * LED:   integrado         — parpadea al confirmar zero
 *
 * Frames enviados al ESP32 (NODE_ID=0x01):
 *   0x10 POS    — steps int32 LE           — 145Hz continuo
 *   0x11 EVENT  — [código, 0, 0, 0]        — al ocurrir
 *   0x12 STATUS — [MD, MH, ML, raw_st]     — al arranque
 *
 * Frames recibidos del ESP32 (NODE_ID=0x00):
 *   0x21 CFG_MOTOR — [steps_base_hi, steps_base_lo, microsteps, dir_invert]
 *   0x22 CFG_GEAR  — [gear_ratio float32 LE] → persiste config completa en flash
 *   0x30 CMD_ZERO  — cero virtual
 *
 * steps_per_joint_rev = steps_base × microsteps × gear_ratio
 * Por defecto: 200 × 8 × 1.0 = 1600 (J1 banco de prueba)
 *
 * Flash (último sector, 4KB):
 *   Persiste raw_zero + source + steps_per_joint_rev + cfg_dir_invert (v2, magic 0xA55601CA)
 *   El zero se recupera en cada boot; la config mecánica se restaura antes de recibir CFG del ESP32.
 */

#include <string.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/uart.h"
#include "hardware/gpio.h"
#include "hardware/flash.h"
#include "hardware/sync.h"

/* ── UART ─────────────────────────────────────────────── */
#define UART_ID     uart1
#define TX_PIN      8
#define RX_PIN      9
#define BAUD        115200
#define FRAME_LEN   7

/* ── I2C / AS5600 ─────────────────────────────────────── */
#define I2C_PORT    i2c0
#define SDA_PIN     4
#define SCL_PIN     5
#define AS5600_ADDR 0x36
#define REG_CONF_H  0x07
#define REG_STATUS  0x0B
#define REG_ANGLE_H 0x0E

/* ── GPIO ─────────────────────────────────────────────── */
#define BTN_PIN      22
#define LED_PIN      PICO_DEFAULT_LED_PIN
#define BTN_HOLD_MS  5000
#define LED_FLASHES  5
#define LED_FLASH_MS 200

/* ── Conversión (dinámicos, actualizados por config del ESP32) ── */
#define COUNTS_PER_REV 4096
static uint32_t steps_per_joint_rev = 1600;  /* default J1: 200×8×1.0 */
static bool     cfg_dir_invert      = false;

/* ── Protocolo saliente (Pico → ESP32) ───────────────── */
#define NODE_ID       0x01
#define MSG_POS       0x10
#define MSG_EVENT     0x11
#define MSG_STATUS    0x12

#define EVT_ZERO_BTN  0x01
#define EVT_ZERO_SER  0x02
#define EVT_MAG_LOST  0x03
#define EVT_MAG_OK    0x04

/* ── Protocolo entrante (ESP32 → Pico) ───────────────── */
#define NODE_CTR        0x00
#define MSG_CFG_MOTOR   0x21
#define MSG_CFG_GEAR    0x22
#define MSG_CMD_ZERO    0x30
#define MSG_REQ_STATUS  0x40

/* ── Flash ────────────────────────────────────────────── */
#define FLASH_OFFSET (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)
#define MAGIC_WORD   0xA55601CA   /* v2: incluye config motor/gear */

typedef struct {
    uint32_t magic;
    uint16_t raw_zero;
    uint8_t  source;
    uint8_t  _pad;
    /* v2 — configuración mecánica del nodo */
    uint32_t steps_per_joint_rev;  /* sb × microsteps × gear_ratio */
    uint8_t  cfg_dir_invert;       /* 1 = dirección invertida */
    uint8_t  _pad2[3];
} CalibData;

/* ── Timing ───────────────────────────────────────────── */
#define PERIOD_US        6897
#define MAG_CHECK_FRAMES 145

/* ─────────────────────────────────────────────────────── */

static uint8_t crc8(const uint8_t *data, uint8_t len) {
    uint8_t crc = 0x00;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++)
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
    return crc;
}

static bool as5600_read_angle(uint16_t *out) {
    uint8_t reg = REG_ANGLE_H, buf[2];
    if (i2c_write_blocking(I2C_PORT, AS5600_ADDR, &reg, 1, true)  < 0) return false;
    if (i2c_read_blocking (I2C_PORT, AS5600_ADDR, buf, 2, false)  < 0) return false;
    *out = (uint16_t)((buf[0] & 0x0F) << 8) | buf[1];
    return true;
}

static bool as5600_read_status(uint8_t *st) {
    uint8_t reg = REG_STATUS;
    if (i2c_write_blocking(I2C_PORT, AS5600_ADDR, &reg, 1, true)  < 0) return false;
    return i2c_read_blocking(I2C_PORT, AS5600_ADDR, st, 1, false) >= 0;
}

static bool as5600_read_agc_mag(uint8_t *agc, uint16_t *mag) {
    uint8_t reg = 0x1A, buf[3];
    if (i2c_write_blocking(I2C_PORT, AS5600_ADDR, &reg, 1, true)  < 0) return false;
    if (i2c_read_blocking (I2C_PORT, AS5600_ADDR, buf, 3, false)  < 0) return false;
    *agc = buf[0];
    *mag = (uint16_t)((buf[1] & 0x0F) << 8) | buf[2];
    return true;
}

/* Graba zero + config mecánica actual en flash (una sola escritura). */
static void calib_save(uint16_t raw_zero, uint8_t source) {
    static uint8_t buf[FLASH_SECTOR_SIZE];
    memset(buf, 0xFF, FLASH_SECTOR_SIZE);
    CalibData d = {
        .magic               = MAGIC_WORD,
        .raw_zero            = raw_zero,
        .source              = source,
        .steps_per_joint_rev = steps_per_joint_rev,
        .cfg_dir_invert      = cfg_dir_invert ? 1 : 0,
    };
    memcpy(buf, &d, sizeof(d));
    uint32_t ints = save_and_disable_interrupts();
    flash_range_erase  (FLASH_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(FLASH_OFFSET, buf, FLASH_SECTOR_SIZE);
    restore_interrupts(ints);
}

/* Restaura zero y config mecánica desde flash.
 * Debe llamarse ANTES del loop principal (modifica steps_per_joint_rev y cfg_dir_invert). */
static bool calib_load(uint16_t *raw_zero, uint8_t *source) {
    const CalibData *d = (const CalibData *)(XIP_BASE + FLASH_OFFSET);
    if (d->magic != MAGIC_WORD) return false;
    *raw_zero = d->raw_zero;
    *source   = d->source;
    if (d->steps_per_joint_rev > 0) {
        steps_per_joint_rev = d->steps_per_joint_rev;
        cfg_dir_invert      = d->cfg_dir_invert != 0;
    }
    return true;
}

/* Guarda config mecánica conservando el zero ya persistido.
 * Llamar tras recibir CFG_GEAR (steps_per_joint_rev finalizado). */
static void calib_save_config(void) {
    const CalibData *cur = (const CalibData *)(XIP_BASE + FLASH_OFFSET);
    uint16_t raw_zero = (cur->magic == MAGIC_WORD) ? cur->raw_zero : 0;
    uint8_t  source   = (cur->magic == MAGIC_WORD) ? cur->source   : 1;
    calib_save(raw_zero, source);
}

static void led_confirm(void) {
    for (int i = 0; i < LED_FLASHES; i++) {
        gpio_put(LED_PIN, 1); sleep_ms(LED_FLASH_MS);
        gpio_put(LED_PIN, 0); sleep_ms(LED_FLASH_MS);
    }
}

static void apply_zero(uint16_t raw_now, uint16_t *zero, int32_t *acum,
                       uint16_t *raw_prev, uint8_t source) {
    *zero     = raw_now & 0x0FFF;
    *acum     = 0;
    *raw_prev = *zero;
    calib_save(*zero, source);
}

static void send_frame(uint8_t msg_type, const uint8_t payload[4]) {
    uint8_t f[7];
    f[0] = NODE_ID;
    f[1] = msg_type;
    f[2] = payload[0]; f[3] = payload[1];
    f[4] = payload[2]; f[5] = payload[3];
    f[6] = crc8(f, 6);
    uart_write_blocking(UART_ID, f, 7);
}

static void send_pos(int32_t steps) {
    uint8_t p[4] = {
        (uint8_t)(steps         & 0xFF),
        (uint8_t)((steps >>  8) & 0xFF),
        (uint8_t)((steps >> 16) & 0xFF),
        (uint8_t)((steps >> 24) & 0xFF)
    };
    send_frame(MSG_POS, p);
}

static void send_event(uint8_t code) {
    uint8_t p[4] = { code, 0, 0, 0 };
    send_frame(MSG_EVENT, p);
}

static void send_status(uint8_t md, uint8_t mh, uint8_t ml) {
    uint8_t agc = 0; uint16_t mag = 0;
    as5600_read_agc_mag(&agc, &mag);
    uint8_t flags = (uint8_t)((md ? 0x04 : 0) | (mh ? 0x02 : 0) | (ml ? 0x01 : 0));
    uint8_t p[4]  = { flags, agc, (uint8_t)(mag >> 8), (uint8_t)(mag & 0xFF) };
    send_frame(MSG_STATUS, p);
}

/* ── Parser de frames entrantes (ESP32 → Pico) ────────── */
static void process_rx_frame(const uint8_t *f, int32_t *acum,
                              uint16_t *raw_prev, uint16_t *zero,
                              bool *zero_cmd) {
    if (f[0] != NODE_CTR || crc8(f, 6) != f[6]) return;

    uint8_t msg = f[1];
    const uint8_t *pay = &f[2];

    switch (msg) {

    case MSG_CFG_MOTOR: {
        uint16_t sb = ((uint16_t)pay[0] << 8) | pay[1];
        uint8_t  ms = pay[2];
        bool     di = pay[3] != 0;
        if (sb > 0 && ms > 0) {
            cfg_dir_invert      = di;
            steps_per_joint_rev = (uint32_t)sb * ms;  /* parcial; CFG_GEAR lo finaliza */
        }
        break;
    }

    case MSG_CFG_GEAR: {
        float gr;
        memcpy(&gr, pay, 4);
        if (gr > 0.0f) {
            steps_per_joint_rev = (uint32_t)(steps_per_joint_rev * gr);
            calib_save_config();  /* config completa → persistir */
        }
        break;
    }

    case MSG_CMD_ZERO:
        *zero_cmd = true;
        break;

    case MSG_REQ_STATUS: {
        uint8_t st = 0;
        as5600_read_status(&st);
        bool md = (st >> 5) & 1;
        bool mh = (st >> 3) & 1;
        bool ml = (st >> 4) & 1;
        send_status(md, mh, ml);
        break;
    }

    default:
        break;
    }
}

static void check_uart_rx(int32_t *acum, uint16_t *raw_prev,
                           uint16_t *zero, bool *zero_cmd) {
    static uint8_t rx_buf[FRAME_LEN];
    static int     rx_filled = 0;

    while (uart_is_readable(UART_ID)) {
        rx_buf[rx_filled++] = uart_getc(UART_ID);
        if (rx_filled == FRAME_LEN) {
            if (rx_buf[0] == NODE_CTR && crc8(rx_buf, 6) == rx_buf[6]) {
                /* Frame valido */
                process_rx_frame(rx_buf, acum, raw_prev, zero, zero_cmd);
                rx_filled = 0;
            } else {
                /* Frame invalido — ventana deslizante para re-sincronizar */
                memmove(rx_buf, rx_buf + 1, FRAME_LEN - 1);
                rx_filled = FRAME_LEN - 1;
            }
        }
    }
}

/* ─────────────────────────────────────────────────────── */

int main(void) {
    uart_init(UART_ID, BAUD);
    gpio_set_function(TX_PIN, GPIO_FUNC_UART);
    gpio_set_function(RX_PIN, GPIO_FUNC_UART);

    i2c_init(I2C_PORT, 400000);
    gpio_set_function(SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(SDA_PIN);
    gpio_pull_up(SCL_PIN);

    gpio_init(LED_PIN); gpio_set_dir(LED_PIN, GPIO_OUT);
    gpio_init(BTN_PIN); gpio_set_dir(BTN_PIN, GPIO_IN); gpio_pull_up(BTN_PIN);

    uint8_t conf[3] = { REG_CONF_H, 0x0C, 0x02 };
    i2c_write_blocking(I2C_PORT, AS5600_ADDR, conf, 3, false);

    /* Verificar imán antes de arrancar */
    uint8_t mag_st = 0;
    as5600_read_status(&mag_st);
    bool mag_ok = (mag_st >> 5) & 1;
    bool mag_mh = (mag_st >> 3) & 1;
    bool mag_ml = (mag_st >> 4) & 1;
    send_status(mag_ok, mag_mh, mag_ml);
    if (!mag_ok) {
        /* Sin imán: doble pulso corto + pausa larga (distinto al confirm del botón).
         * Patrón: ·· _ _ _ (2×100ms + 700ms pausa) */
        while (true) {
            gpio_put(LED_PIN, 1); sleep_ms(100);
            gpio_put(LED_PIN, 0); sleep_ms(100);
            gpio_put(LED_PIN, 1); sleep_ms(100);
            gpio_put(LED_PIN, 0); sleep_ms(700);
        }
    }

    /* Posición inicial */
    uint16_t raw_prev = 0;
    as5600_read_angle(&raw_prev);

    uint16_t zero; uint8_t src; int32_t acum;
    if (calib_load(&zero, &src)) {
        /* Restauró zero y config mecánica desde flash */
        int16_t init_rel = (int16_t)raw_prev - (int16_t)zero;
        if (init_rel >  2048) init_rel -= 4096;
        if (init_rel < -2048) init_rel += 4096;
        acum = init_rel;
    } else {
        /* Sin calibración — posición actual es el zero */
        zero = raw_prev; acum = 0;
    }

    uint32_t btn_press_ms    = 0;
    bool     btn_was_pressed = false;
    bool     btn_saved       = false;
    uint32_t frame_count     = 0;
    uint8_t  mag_bad_count   = 0;
    uint8_t  mag_good_count  = 0;
    bool     mag_alert       = false;

    uint64_t next = time_us_64();

    while (true) {
        next += PERIOD_US;

        bool zero_cmd = false;

        /* ── Frames entrantes del ESP32 (config + CMD_ZERO) ── */
        check_uart_rx(&acum, &raw_prev, &zero, &zero_cmd);

        if (zero_cmd) {
            uint16_t raw_now;
            as5600_read_angle(&raw_now);
            apply_zero(raw_now, &zero, &acum, &raw_prev, 1);
            send_event(EVT_ZERO_SER);
            gpio_put(LED_PIN, 1); sleep_ms(200); gpio_put(LED_PIN, 0);
        }

        /* ── Leer ángulo ── */
        uint16_t raw;
        if (!as5600_read_angle(&raw)) raw = raw_prev;

        int16_t diff = (int16_t)raw - (int16_t)raw_prev;
        if (diff >  2048) diff -= 4096;
        if (diff < -2048) diff += 4096;
        acum += diff;

        /* Conversión con signo, overflow-safe, dirección aplicada */
        int64_t acum64 = acum;
        int32_t spr    = (int32_t)steps_per_joint_rev;
        int32_t raw_steps = (int32_t)((acum64 * spr +
                            (acum64 >= 0 ? COUNTS_PER_REV/2 : -COUNTS_PER_REV/2))
                            / COUNTS_PER_REV);
        int32_t steps = cfg_dir_invert ? -raw_steps : raw_steps;

        send_pos(steps);
        raw_prev = raw;
        frame_count++;

        /* ── Verificación periódica del imán con debounce ── */
        if (frame_count % MAG_CHECK_FRAMES == 0) {
            uint8_t st = 0;
            as5600_read_status(&st);
            bool md = (st >> 5) & 1;
            bool mh = (st >> 3) & 1;
            bool ml = (st >> 4) & 1;
            bool bad = !md || ml;

            if (bad) {
                mag_bad_count  = (mag_bad_count < 255) ? mag_bad_count + 1 : 255;
                mag_good_count = 0;
                if (!mag_alert && mag_bad_count >= 3) {
                    mag_alert = true;
                    send_event(EVT_MAG_LOST);
                }
            } else {
                mag_bad_count = 0;
                if (mag_alert) {
                    mag_good_count++;
                    if (mag_good_count >= 2) {
                        mag_alert = false; mag_good_count = 0;
                        send_event(EVT_MAG_OK);
                    }
                }
            }
        }

        /* ── Botón zero manual (mantener BTN_HOLD_MS) ── */
        bool     btn    = !gpio_get(BTN_PIN);
        uint32_t now_ms = to_ms_since_boot(get_absolute_time());

        if (btn && !btn_was_pressed) { btn_press_ms = now_ms; btn_saved = false; }
        if (!btn)                    { btn_press_ms = 0;      btn_saved = false; }
        btn_was_pressed = btn;

        uint32_t held_ms = (btn && btn_press_ms > 0) ? (now_ms - btn_press_ms) : 0;

        if (held_ms >= BTN_HOLD_MS && !btn_saved) {
            uint16_t raw_now;
            as5600_read_angle(&raw_now);
            apply_zero(raw_now, &zero, &acum, &raw_prev, 0);
            send_event(EVT_ZERO_BTN);
            led_confirm();
            btn_press_ms = 0; btn_saved = true;
        }

        int64_t wait = (int64_t)(next - time_us_64());
        if (wait > 0) sleep_us((uint32_t)wait);
    }
}
