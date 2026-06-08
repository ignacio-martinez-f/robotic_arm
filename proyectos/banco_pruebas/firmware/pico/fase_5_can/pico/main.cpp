/*
 * Pico — Fase 5 (CAN bus): AS5600 → pasos junta → frames CAN al ESP32
 *
 * Migración de fase_4 (UART CAN-like) a CAN bus real con MCP2515 + SN65HVD230.
 * Toda la logica de encoder/zero/calibracion/boton se conserva intacta —
 * solo cambia el transporte: UART -> SPI/MCP2515/CAN @ 250 kbps.
 *
 * I2C:   GP4 (SDA, pin 6)  / GP5 (SCL, pin 7)  → AS5600
 * SPI1:  GP10 SCK, GP11 MOSI, GP12 MISO, GP13 CS → MCP2515
 * Botón: GP22 (pin 29) — mantener 5s → zero manual persistente
 * LED:   integrado         — parpadea al confirmar zero
 *
 * Esquema can_id (11 bits std): (NODE_ID << 7) | MSG_TYPE
 *   NODE_ID 4 bits (0=controller, 1=J1, ..., 7=TOOL)
 *   MSG_TYPE 7 bits (mismos valores que fase_4)
 *
 * Frames TX (NODE_ID=0x01, J1 → controller=0x00):
 *   id=0x090 POS    — steps int32 LE           — 145Hz continuo
 *   id=0x091 EVENT  — [código, 0, 0, 0]        — al ocurrir
 *   id=0x092 STATUS — [flags, agc, mag_h, mag_l] — al arranque + bajo demanda
 *   id=0x093 CALIB  — [raw_zero_lo, raw_zero_hi, source, 0]
 *                       — al arranque, tras cualquier do_zero, y bajo demanda (REQ_CALIB)
 *
 * Frames RX (esperados con NODE_ID=0x00 controller):
 *   id=0x021 CFG_MOTOR — [steps_base_hi, steps_base_lo, microsteps, dir_invert]
 *   id=0x022 CFG_GEAR  — [gear_ratio float32 LE] → persiste config completa en flash
 *   id=0x030 CMD_ZERO  — cero virtual
 *   id=0x040 REQ_STATUS — solicitud de diagnóstico sensor
 *   id=0x041 REQ_CALIB  — solicitud de raw_zero+source actuales
 *
 * Convención `source` (campo en flash y en MSG_CALIB):
 *   0    = ZERO_SRC_BTN  — calibrado por botón GP22
 *   1    = ZERO_SRC_SER  — calibrado por CMD_ZERO desde controller
 *   0xFF = ZERO_SRC_NONE — sin calibrar (no hay magic en flash)
 */

#include <string.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/spi.h"
#include "hardware/gpio.h"
#include "hardware/flash.h"
#include "hardware/sync.h"
#include "mcp2515_lib/mcp2515.h"

/* ── CAN bus / MCP2515 ────────────────────────────────────── */
#define SPI_PORT  spi1
#define PIN_SCK   10
#define PIN_MOSI  11
#define PIN_MISO  12
#define PIN_CS    13
#define PIN_INT   14   /* no usado, polling */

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

/* ── Protocolo (mismos MSG_TYPE que fase_4 — solo cambia el transporte) ── */
#define NODE_ID         0x01    /* J1 */
#define NODE_CTR        0x00    /* controller (ESP32) */

#define MSG_POS         0x10
#define MSG_EVENT       0x11
#define MSG_STATUS      0x12
#define MSG_CALIB       0x13
#define MSG_CFG_MOTOR   0x21
#define MSG_CFG_GEAR    0x22
#define MSG_CMD_ZERO    0x30
#define MSG_REQ_STATUS  0x40
#define MSG_REQ_CALIB   0x41

#define EVT_ZERO_BTN    0x01
#define EVT_ZERO_SER    0x02
#define EVT_MAG_LOST    0x03
#define EVT_MAG_OK      0x04

#define ZERO_SRC_BTN    0x00
#define ZERO_SRC_SER    0x01
#define ZERO_SRC_NONE   0xFF

/* Helpers de encoding/decoding can_id */
#define CAN_ID_FROM(node, msg)  (((uint32_t)(node) << 7) | (uint32_t)((msg) & 0x7F))
#define CAN_ID_NODE(id)         (((id) >> 7) & 0x0F)
#define CAN_ID_MSG(id)          ((id) & 0x7F)

/* ── Flash ────────────────────────────────────────────── */
#define FLASH_OFFSET (PICO_FLASH_SIZE_BYTES - FLASH_SECTOR_SIZE)
#define MAGIC_WORD   0xA55601CA   /* v2: incluye config motor/gear */

typedef struct {
    uint32_t magic;
    uint16_t raw_zero;
    uint8_t  source;
    uint8_t  _pad;
    /* v2 — configuración mecánica del nodo */
    uint32_t steps_per_joint_rev;
    uint8_t  cfg_dir_invert;
    uint8_t  _pad2[3];
} CalibData;

/* ── Timing ───────────────────────────────────────────── */
#define PERIOD_US        6897
#define MAG_CHECK_FRAMES 145

/* ─────────────────────────────────────────────────────── */

/* MCP2515 instance (global, así send_frame y check_can_rx la usan) */
static MCP2515 *g_mcp = nullptr;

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
        ._pad                = 0,
        .steps_per_joint_rev = steps_per_joint_rev,
        .cfg_dir_invert      = (uint8_t)(cfg_dir_invert ? 1 : 0),
        ._pad2               = {0,0,0},
    };
    memcpy(buf, &d, sizeof(d));
    uint32_t ints = save_and_disable_interrupts();
    flash_range_erase  (FLASH_OFFSET, FLASH_SECTOR_SIZE);
    flash_range_program(FLASH_OFFSET, buf, FLASH_SECTOR_SIZE);
    restore_interrupts(ints);
}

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

static void calib_save_config(void) {
    const CalibData *cur = (const CalibData *)(XIP_BASE + FLASH_OFFSET);
    uint16_t raw_zero = (cur->magic == MAGIC_WORD) ? cur->raw_zero : 0;
    uint8_t  source   = (cur->magic == MAGIC_WORD) ? cur->source   : ZERO_SRC_SER;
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

/* ── TX por CAN ────────────────────────────────────────── */
/* Counter de fallos consecutivos del MCP2515 (incrementado por send_frame,
 * reseteado a 0 en TX exitoso). Si llega a 4+, el recovery del main loop
 * fuerza un reset del chip (trigger más sensible que TEC>100, capta casos
 * donde el chip queda en estado raro: ALLTXBUSY, brown-out, glitch). */
static uint32_t g_consecutive_fails = 0;

static MCP2515::ERROR send_frame(uint8_t msg_type, const uint8_t payload[4]) {
    can_frame f = {0};
    f.can_id  = CAN_ID_FROM(NODE_ID, msg_type);
    f.can_dlc = 4;
    memcpy(f.data, payload, 4);
    MCP2515::ERROR r = g_mcp->sendMessage(&f);
    if (r == MCP2515::ERROR_OK) g_consecutive_fails = 0;
    else                        g_consecutive_fails++;
    return r;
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

/* Envia el raw_zero+source actuales (lee de flash; si no hay magic, source=0xFF). */
static void send_calib_from_flash(void) {
    const CalibData *d = (const CalibData *)(XIP_BASE + FLASH_OFFSET);
    uint16_t rz = (d->magic == MAGIC_WORD) ? d->raw_zero : 0;
    uint8_t  sr = (d->magic == MAGIC_WORD) ? d->source   : ZERO_SRC_NONE;
    uint8_t p[4] = { (uint8_t)(rz & 0xFF), (uint8_t)((rz >> 8) & 0xFF), sr, 0 };
    send_frame(MSG_CALIB, p);
}

/* ── Parser de frames entrantes (controller → este Pico) ──── */
static void process_rx_frame(uint8_t msg, const uint8_t *pay,
                             int32_t *acum, uint16_t *raw_prev,
                             uint16_t *zero, bool *zero_cmd) {
    switch (msg) {

    case MSG_CFG_MOTOR: {
        uint16_t sb = ((uint16_t)pay[0] << 8) | pay[1];
        uint8_t  ms = pay[2];
        bool     di = pay[3] != 0;
        if (sb > 0 && ms > 0) {
            cfg_dir_invert      = di;
            steps_per_joint_rev = (uint32_t)sb * ms;
        }
        break;
    }

    case MSG_CFG_GEAR: {
        float gr;
        memcpy(&gr, pay, 4);
        if (gr > 0.0f) {
            steps_per_joint_rev = (uint32_t)(steps_per_joint_rev * gr);
            calib_save_config();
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

    case MSG_REQ_CALIB:
        send_calib_from_flash();
        break;

    default:
        break;
    }
}

/* Drena el buffer RX del MCP2515; descarta frames cuyo NODE_ID emisor
 * no sea NODE_CTR (no son para nosotros). */
static void check_can_rx(int32_t *acum, uint16_t *raw_prev,
                         uint16_t *zero, bool *zero_cmd) {
    can_frame f;
    while (g_mcp->readMessage(&f) == MCP2515::ERROR_OK) {
        uint8_t sender = CAN_ID_NODE(f.can_id);
        uint8_t msg    = CAN_ID_MSG(f.can_id);
        if (sender != NODE_CTR) continue;  /* descarta no-controller (futuro multi-eje) */
        process_rx_frame(msg, f.data, acum, raw_prev, zero, zero_cmd);
    }
}

/* ─────────────────────────────────────────────────────── */

int main(void) {
    stdio_init_all();  /* USB CDC para reflasheo remoto via 1200-baud trick */

    /* I2C, GPIO, LED, BTN: igual que fase_4 */
    i2c_init(I2C_PORT, 400000);
    gpio_set_function(SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(SDA_PIN);
    gpio_pull_up(SCL_PIN);

    gpio_init(LED_PIN); gpio_set_dir(LED_PIN, GPIO_OUT);
    gpio_init(BTN_PIN); gpio_set_dir(BTN_PIN, GPIO_IN); gpio_pull_up(BTN_PIN);

    /* SPI1 + MCP2515: bus a 250 kbps con cristal 8 MHz */
    spi_init(SPI_PORT, 1 * 1000 * 1000);
    gpio_set_function(PIN_SCK,  GPIO_FUNC_SPI);
    gpio_set_function(PIN_MOSI, GPIO_FUNC_SPI);
    gpio_set_function(PIN_MISO, GPIO_FUNC_SPI);
    gpio_init(PIN_INT); gpio_set_dir(PIN_INT, GPIO_IN); gpio_pull_up(PIN_INT);

    MCP2515 mcp(SPI_PORT, PIN_CS);
    g_mcp = &mcp;
    mcp.reset();
    /* 250 kbps (alineado con TWAI del ESP32) */
    mcp.setBitrate(CAN_250KBPS, MCP_8MHZ);
    mcp.setNormalMode();

    /* Config inicial AS5600 */
    uint8_t conf[3] = { REG_CONF_H, 0x0C, 0x02 };
    i2c_write_blocking(I2C_PORT, AS5600_ADDR, conf, 3, false);

    /* Verificar imán antes de arrancar */
    uint8_t mag_st = 0;
    as5600_read_status(&mag_st);
    bool mag_ok = (mag_st >> 5) & 1;
    bool mag_mh = (mag_st >> 3) & 1;
    bool mag_ml = (mag_st >> 4) & 1;
    send_status(mag_ok, mag_mh, mag_ml);
    send_calib_from_flash();   /* Pico autoritativo: notifica raw_zero+source desde el inicio */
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
        int16_t init_rel = (int16_t)raw_prev - (int16_t)zero;
        if (init_rel >  2048) init_rel -= 4096;
        if (init_rel < -2048) init_rel += 4096;
        acum = init_rel;
    } else {
        zero = raw_prev; acum = 0;
    }

    uint32_t btn_press_ms    = 0;
    bool     btn_was_pressed = false;
    bool     btn_saved       = false;
    uint32_t frame_count     = 0;
    uint8_t  mag_bad_count   = 0;
    uint8_t  mag_good_count  = 0;
    bool     mag_alert       = false;
    /* Fix MCP2515 auto-recovery: si TEC>100, EFLG.TXBO o consecutive_fails>=4,
     * resetear el chip. Portado de fase_5_can_test. Sin esto, el Pico puede
     * quedar en bus-off tras un reset del ESP32 (nadie ACK los TX → TEC sube
     * → muerto). El check es time-based (no frame-based) porque en bus-off
     * el send_pos bloquea y frame_count puede no avanzar. */
    uint32_t mcp_recoveries        = 0;
    uint64_t next_recovery_check_us = 0;
    /* Fix MSG_STATUS doble: el primer status (justo tras init I2C del AS5600)
     * puede llegar antes que el sensor estabilice y reportar ML=1 transitorio
     * que queda cacheado en el ESP32. Reenviamos a ~2s con lectura estable. */
    bool     status_resent   = false;

    uint64_t next = time_us_64();

    while (true) {
        next += PERIOD_US;

        bool zero_cmd = false;

        /* ── Frames entrantes del ESP32 (config + CMD_ZERO + REQ_STATUS) ── */
        check_can_rx(&acum, &raw_prev, &zero, &zero_cmd);

        if (zero_cmd) {
            uint16_t raw_now;
            as5600_read_angle(&raw_now);
            apply_zero(raw_now, &zero, &acum, &raw_prev, ZERO_SRC_SER);
            send_event(EVT_ZERO_SER);
            send_calib_from_flash();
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

        /* ── Auto-recovery MCP2515 ──
         * Mismo periodo que el check del imán (~1s). Si TEC > 100 estamos
         * cerca de error-passive (umbral 127). EFLG.TXBO (bit 5) → ya en
         * bus-off, requiere reset para salir. consecutive_fails >= 4 →
         * el chip queda atascado en estado raro (ALLTXBUSY estable,
         * brown-out, glitch). Limpiar RX overflow flags (bits 6,7).
         *
         * IMPORTANTE: trigger por TIEMPO REAL (no por frame_count). En bus-off
         * mcp.sendMessage puede tardar/bloquearse → frame_count NO avanza →
         * un check basado en frame_count nunca se ejecuta. Usamos time_us_64
         * para asegurar que el recovery corre cada ~1s pase lo que pase. */
        if (next_recovery_check_us == 0 ||
            (int64_t)(time_us_64() - next_recovery_check_us) >= 0) {
            next_recovery_check_us = time_us_64() + 1000000;   /* cada 1s */
            uint8_t tec  = g_mcp->errorCountTX();
            uint8_t eflg = g_mcp->getErrorFlags();
            if (eflg & 0xC0) g_mcp->clearRXnOVRFlags();
            if (tec > 100 || (eflg & 0x20) || g_consecutive_fails >= 4) {
                g_mcp->reset();
                g_mcp->setBitrate(CAN_250KBPS, MCP_8MHZ);
                g_mcp->setNormalMode();
                g_consecutive_fails = 0;
                mcp_recoveries++;
            }
        }

        /* ── MSG_STATUS de re-confirmación ── (una sola vez, ~2s post-boot)
         * El primer send_status() del init() se hizo ~0ms después de configurar
         * el I2C del AS5600. El sensor puede no haber estabilizado los flags
         * todavía (ML/MH transitorios) y reportar "imán no detectado" aunque
         * físicamente sí esté. Reenviamos a los ~2s con lectura ya estable. */
        if (frame_count == 300 && !status_resent) {
            uint8_t st = 0;
            as5600_read_status(&st);
            bool md = (st >> 5) & 1;
            bool mh = (st >> 3) & 1;
            bool ml = (st >> 4) & 1;
            send_status(md, mh, ml);
            status_resent = true;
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
            apply_zero(raw_now, &zero, &acum, &raw_prev, ZERO_SRC_BTN);
            send_event(EVT_ZERO_BTN);
            send_calib_from_flash();
            led_confirm();
            btn_press_ms = 0; btn_saved = true;
        }

        int64_t wait = (int64_t)(next - time_us_64());
        if (wait > 0) sleep_us((uint32_t)wait);
    }
}
