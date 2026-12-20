// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

#include "as5600.h"
#include "config.h"
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/gpio.h"

/* AS5600 I2C address and registers. */
#define AS5600_ADDR 0x36
#define REG_CONF_H  0x07   /* configuration (high byte) */
#define REG_STATUS  0x0B   /* MD/ML/MH magnet flags */
#define REG_ANGLE_H 0x0E   /* scaled angle (high byte) */
#define REG_AGC     0x1A   /* AGC + magnitude block */

/* Per-transfer I2C timeout. Bounds every access so a stuck bus (e.g. a shorted
 * line from another device on I2C0) returns an error instead of blocking the
 * main loop forever. */
#define I2C_TIMEOUT_US 2000

void as5600_init(void) {
    i2c_init(I2C_PORT, 400000);
    gpio_set_function(SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(SDA_PIN);
    gpio_pull_up(SCL_PIN);
    /* CONF = 0x0C02: slow filter / hysteresis for steady readings. */
    uint8_t conf[3] = { REG_CONF_H, 0x0C, 0x02 };
    i2c_write_timeout_us(I2C_PORT, AS5600_ADDR, conf, 3, false, I2C_TIMEOUT_US);
}

bool as5600_read_angle(uint16_t *out) {
    uint8_t reg = REG_ANGLE_H, buf[2];
    if (i2c_write_timeout_us(I2C_PORT, AS5600_ADDR, &reg, 1, true, I2C_TIMEOUT_US)  < 0) return false;
    if (i2c_read_timeout_us (I2C_PORT, AS5600_ADDR, buf, 2, false, I2C_TIMEOUT_US)  < 0) return false;
    *out = (uint16_t)((buf[0] & 0x0F) << 8) | buf[1];
    return true;
}

bool as5600_read_status(uint8_t *st) {
    uint8_t reg = REG_STATUS;
    if (i2c_write_timeout_us(I2C_PORT, AS5600_ADDR, &reg, 1, true, I2C_TIMEOUT_US)  < 0) return false;
    return i2c_read_timeout_us(I2C_PORT, AS5600_ADDR, st, 1, false, I2C_TIMEOUT_US) >= 0;
}

bool as5600_read_agc_mag(uint8_t *agc, uint16_t *mag) {
    uint8_t reg = REG_AGC, buf[3];
    if (i2c_write_timeout_us(I2C_PORT, AS5600_ADDR, &reg, 1, true, I2C_TIMEOUT_US)  < 0) return false;
    if (i2c_read_timeout_us (I2C_PORT, AS5600_ADDR, buf, 3, false, I2C_TIMEOUT_US)  < 0) return false;
    *agc = buf[0];
    *mag = (uint16_t)((buf[1] & 0x0F) << 8) | buf[2];
    return true;
}
