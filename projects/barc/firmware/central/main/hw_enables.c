// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * hw_enables.c - the six drivers' ENABLE lines through the 74HC595 (U1) of
 * PCB-Central (hw_io.h). Ported from ~/pruebas/pcb_central_test/
 * t1_enable_drivers (hc595_write, apply_enables), which t2_lazo_abierto,
 * t3_can and t4_pasarela reuse unchanged.
 *
 * The 595's /OE is tied to GND and /SRCLR to +5 V (t1_enable_drivers/
 * README.md): it powers up with random outputs and there is no way to clear
 * it in hardware, so hw_enables_init latches "all disabled" first thing.
 * Its three lines pass through the TXS0108E P2 (3.3 V -> 5 V), which is why
 * every edge is held a few microseconds, as t1 does.
 *
 * There is no readback of the 595's outputs on this board: hw_enables_ok
 * only says the last write went out whole (every GPIO write succeeded).
 * Called from arm_hw.c's control task only (and once from app_main before
 * it starts), so it needs no lock.
 */
#include "hw_io.h"

#include "arm_default.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"

/* The 595's control lines (t1_enable_drivers/main/main.c and README.md,
 * "74HC595: SER=GPIO26, SRCLK=GPIO22, RCLK=GPIO23 (via TXS0108E P2)";
 * the same in t2_lazo_abierto, t3_can and t4_pasarela). */
#define EN_PIN_SER   GPIO_NUM_26 /* serial data, U1 pin 14 (t1) */
#define EN_PIN_SRCLK GPIO_NUM_22 /* shift clock, U1 pin 11 (t1) */
#define EN_PIN_RCLK  GPIO_NUM_23 /* latch (storage) clock, U1 pin 12 (t1) */

/* Each edge held this long: t1/t2 use 5 us ("slow on purpose: the
 * TXS0108E needs no more"), t3/t4 use 2 us; the slower one is kept. */
#define EN_EDGE_US 5

/* Which bit of the byte shifted out (MSB first: bit 7 ends in QH, bit 0
 * in QA) is each connector's EN line, M1..M6: QD, QC, QB, QE, QF, QG
 * (t1_enable_drivers/main/main.c EN_BIT, README.md pinout table; the same
 * in t2_lazo_abierto). QA and QH are unused and kept at 0. */
static const uint8_t EN_BIT[ARM_JOINT_COUNT] = { 3, 2, 1, 4, 5, 6 };

/* The DM542 (ENA+ = EN, ENA- = GND, common cathode): EN HIGH = driver
 * disabled (red LED), EN LOW = enabled (t1_enable_drivers/main/main.c,
 * "Polaridad DM542"; README.md "DM542: EN HIGH = deshabilitado"). With
 * every EN high the byte is 0x7E, the one t3_can and t4_pasarela latch to
 * keep the drivers off. The DM556 on J6 is wired the same way
 * (it was a TB6600 when TRABAJO_FUTURO_PCB_CENTRAL.md, 2026-11-17, was
 * written; the owner, 2026-12-09: J6 is on a DM556). */
#define EN_LEVEL_DISABLED 1

/* Joint j drives connector drv_conn[j] (0-based M1..M6): the active
 * configuration's, fixed from boot (config_store.h); before it is read, the
 * defaults. Only a mask with drivers on depends on it: 0 sets every EN. */
#include "config_store.h"

static uint8_t s_applied;  /* the joint mask last latched */
static bool    s_ok;       /* the last write went out whole */

static bool en_out(gpio_num_t pin, int level)
{
    bool ok = gpio_set_level(pin, (uint32_t)level) == ESP_OK;
    esp_rom_delay_us(EN_EDGE_US);
    return ok;
}

/* Shift a byte out MSB first and latch it on RCLK's rising edge
 * (t1_enable_drivers hc595_write). */
static bool hc595_write(uint8_t v)
{
    bool ok = en_out(EN_PIN_RCLK, 0);
    for (int b = 7; b >= 0; --b) {
        ok &= en_out(EN_PIN_SRCLK, 0);
        ok &= en_out(EN_PIN_SER, (v >> b) & 1);
        ok &= en_out(EN_PIN_SRCLK, 1);
    }
    ok &= en_out(EN_PIN_SRCLK, 0);
    ok &= en_out(EN_PIN_RCLK, 1);
    ok &= en_out(EN_PIN_RCLK, 0);
    return ok;
}

static uint8_t byte_of_mask(uint8_t mask)
{
    uint8_t v = 0;
    for (int j = 0; j < ARM_JOINT_COUNT; ++j) {
        bool enabled = (mask >> j) & 1u;
        int level = enabled ? !EN_LEVEL_DISABLED : EN_LEVEL_DISABLED;
        if (level) {
            v |= (uint8_t)(1u << EN_BIT[config_store_drv_conn(j)]);
        }
    }
    return v;
}

esp_err_t hw_enables_init(void)
{
    /* Low before switching to output, so the lines do not glitch (t1). */
    gpio_set_level(EN_PIN_SER, 0);
    gpio_set_level(EN_PIN_SRCLK, 0);
    gpio_set_level(EN_PIN_RCLK, 0);
    gpio_config_t o = {
        .pin_bit_mask = (1ULL << EN_PIN_SER) | (1ULL << EN_PIN_SRCLK) | (1ULL << EN_PIN_RCLK),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&o);
    if (err != ESP_OK) {
        s_ok = false;
        return err;
    }
    hw_enables_apply(0);  /* every driver disabled */
    return s_ok ? ESP_OK : ESP_FAIL;
}

void hw_enables_apply(uint8_t mask)
{
    mask &= (uint8_t)((1u << ARM_JOINT_COUNT) - 1u);
    s_ok = hc595_write(byte_of_mask(mask));
    s_applied = mask;
}

uint8_t hw_enables_applied(void)
{
    return s_applied;
}

bool hw_enables_ok(void)
{
    return s_ok;
}
