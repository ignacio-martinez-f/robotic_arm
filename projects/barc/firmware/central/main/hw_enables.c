// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * hw_enables.c - the six drivers' ENABLE lines through the 74HC595 (U1) of
 * PCB-Central (hw_io.h).
 *
 * The 595's /OE is tied to GND and /SRCLR to +5 V: it powers up with random outputs and there is no way to clear
 * it in hardware, so hw_enables_init latches "all disabled" first thing.
 * Its three lines pass through the TXS0108E P2 (3.3 V -> 5 V), which is why
 * every edge is held a few microseconds.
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

/* The 595's control lines: SER=GPIO26, SRCLK=GPIO22, RCLK=GPIO23 (via the
 * TXS0108E P2). */
#define EN_PIN_SER   GPIO_NUM_26 /* serial data, U1 pin 14 */
#define EN_PIN_SRCLK GPIO_NUM_22 /* shift clock, U1 pin 11 */
#define EN_PIN_RCLK  GPIO_NUM_23 /* latch (storage) clock, U1 pin 12 */

/* Each edge is held this long [us]: slow on purpose, the TXS0108E needs no
 * more. */
#define EN_EDGE_US 5

/* Which bit of the byte shifted out (MSB first: bit 7 ends in QH, bit 0
 * in QA) is each connector's EN line, M1..M6: QD, QC, QB, QE, QF, QG.
 * QA and QH are unused and kept at 0. */
static const uint8_t EN_BIT[ARM_JOINT_COUNT] = { 3, 2, 1, 4, 5, 6 };

/* The DM542 (ENA+ = EN, ENA- = GND, common cathode): EN HIGH = driver
 * disabled (red LED), EN LOW = enabled. With every EN high the byte is
 * 0x7E, the one latched to keep the drivers off. The DM556 on J6 is wired
 * the same way. */
#define EN_LEVEL_DISABLED 1

/* Joint j drives connector drv_conn[j] (0-based M1..M6): the active
 * configuration's, fixed from boot (config_store.h); before it is read, the
 * defaults. Only a mask with drivers on depends on it: 0 sets every EN. */
#include "config_store.h"

/* State of the last write; only the control task touches it. */
static uint8_t s_applied;  /* the joint mask last latched */
static bool    s_ok;       /* the last write went out whole */

/* Drives one 595 control line and holds the edge EN_EDGE_US. Returns false
 * when the GPIO write failed. */
static bool en_out(gpio_num_t pin, int level)
{
    bool ok = gpio_set_level(pin, (uint32_t)level) == ESP_OK;
    esp_rom_delay_us(EN_EDGE_US);
    return ok;
}

/* Shifts a byte out MSB first and latches it on RCLK's rising edge. Returns
 * false if any GPIO write failed. */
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

/* Turns a joint mask (bit j = joint j enabled) into the byte for the 595:
 * each joint's EN bit goes to the level of its state, at the position of the
 * connector the joint is wired to. */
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

/* Configures the three 595 lines as outputs and latches "every driver
 * disabled". Called first thing at boot. */
esp_err_t hw_enables_init(void)
{
    /* Low before switching to output, so the lines do not glitch. */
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

/* Latches the joint mask (bit j = joint j enabled; a zero bit disables it). */
void hw_enables_apply(uint8_t mask)
{
    mask &= (uint8_t)((1u << ARM_JOINT_COUNT) - 1u);
    s_ok = hc595_write(byte_of_mask(mask));
    s_applied = mask;
}

/* The joint mask last latched. */
uint8_t hw_enables_applied(void)
{
    return s_applied;
}

/* True when the last write went out whole. */
bool hw_enables_ok(void)
{
    return s_ok;
}
