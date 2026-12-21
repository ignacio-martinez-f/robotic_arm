// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_i2c.cpp - software I2C, TCA9548A, AS5600, MPU6050 (node_i2c.h).
 *
 * The bit-banged bus is open drain by switching the pin's direction (output
 * = low, input = released, pulled up), clock stretching waited for up to
 * NODE_I2C_STRETCH_US.
 */
#include "node_i2c.h"

#include <math.h>
#include <stdio.h>

#include "hardware/gpio.h"
#include "pico/stdlib.h"

#include "node_config.h"

/* ══ The bus ═══════════════════════════════════════════════════════════════ */

static uint32_t i2c_err = 0;

/* Half a bit time, the bus's pace. */
static inline void dly(void) { busy_wait_us_32(NODE_I2C_HALF_US); }

/* Releases (hi) or pulls low SDA. */
static inline void sda(bool hi) { gpio_set_dir(NODE_PIN_I2C_SDA, hi ? GPIO_IN : GPIO_OUT); }

/* Releases (hi) or pulls low SCL; releasing waits while a slave stretches it. */
static inline void scl(bool hi)
{
    gpio_set_dir(NODE_PIN_I2C_SCL, hi ? GPIO_IN : GPIO_OUT);
    if (hi) {
        const uint32_t t = time_us_32();
        while (!gpio_get(NODE_PIN_I2C_SCL) && time_us_32() - t < NODE_I2C_STRETCH_US) {
        }
    }
}

/* START condition: SDA falls while SCL is high. */
static void i2c_start(void)
{
    sda(1); dly(); scl(1); dly(); sda(0); dly(); scl(0); dly();
}

/* STOP condition: SDA rises while SCL is high. */
static void i2c_stop(void)
{
    sda(0); dly(); scl(1); dly(); sda(1); dly();
}

/* Sends one byte, MSB first; true when the slave acknowledged it. */
static bool i2c_wbyte(uint8_t b)
{
    for (int i = 7; i >= 0; --i) {
        sda((b >> i) & 1); dly(); scl(1); dly(); scl(0);
    }
    sda(1); dly(); scl(1); dly();
    const bool ack = !gpio_get(NODE_PIN_I2C_SDA);
    scl(0); dly();
    return ack;
}

/* Reads one byte, MSB first; answers with an ACK when `ack` (more bytes
 * to come) or a NACK (the last byte). */
static uint8_t i2c_rbyte(bool ack)
{
    uint8_t b = 0;
    sda(1);
    for (int i = 0; i < 8; ++i) {
        dly(); scl(1); dly();
        b = (uint8_t)((b << 1) | (gpio_get(NODE_PIN_I2C_SDA) ? 1u : 0u));
        scl(0);
    }
    sda(!ack); dly(); scl(1); dly(); scl(0); sda(1); dly();
    return b;
}

void node_i2c_recover(void)
{
    sda(1);
    for (int i = 0; i < 9; ++i) {
        scl(0); dly(); scl(1); dly();
    }
    i2c_start();
    i2c_stop();
}

void node_i2c_init(void)
{
    const unsigned pins[2] = {NODE_PIN_I2C_SDA, NODE_PIN_I2C_SCL};
    for (unsigned p : pins) {
        gpio_init(p);
        gpio_put(p, 0);              /* driven low when an output: open drain */
        gpio_set_dir(p, GPIO_IN);
        gpio_pull_up(p);
    }
    node_i2c_recover();
}

bool node_i2c_lines_idle_high(void)
{
    return gpio_get(NODE_PIN_I2C_SDA) && gpio_get(NODE_PIN_I2C_SCL);
}

uint32_t node_i2c_errors(void)
{
    return i2c_err;
}

/* Whether a slave at 7-bit address `a` acknowledges its address. Not counted
 * as an error. */
static bool i2c_probe(uint8_t a)
{
    i2c_start();
    const bool k = i2c_wbyte((uint8_t)(a << 1));
    i2c_stop();
    return k;
}

/* Writes n bytes to the slave at address `a`; counts a refusal as an error. */
static bool i2c_write(uint8_t a, const uint8_t *d, int n)
{
    i2c_start();
    bool ok = i2c_wbyte((uint8_t)(a << 1));
    for (int i = 0; ok && i < n; ++i) {
        ok = i2c_wbyte(d[i]);
    }
    i2c_stop();
    if (!ok) {
        i2c_err++;
    }
    return ok;
}

/* Reads n bytes starting at register `reg` of the slave at address `a`
 * (repeated start); counts a refusal as an error. */
static bool i2c_read_reg(uint8_t a, uint8_t reg, uint8_t *d, int n)
{
    i2c_start();
    bool ok = i2c_wbyte((uint8_t)(a << 1)) && i2c_wbyte(reg);
    if (ok) {
        i2c_start();
        ok = i2c_wbyte((uint8_t)((a << 1) | 1));
        for (int i = 0; ok && i < n; ++i) {
            d[i] = i2c_rbyte(i < n - 1);
        }
    }
    i2c_stop();
    if (!ok) {
        i2c_err++;
    }
    return ok;
}

/* ══ TCA9548A ══════════════════════════════════════════════════════════════ */

static int tca = -1;       /* address found, -1 none */
static int tca_cur = -2;   /* channel selected, -1 none, -2 unknown */

/* Selects TCA9548A channel `ch` (-1: none) so the slave behind it is reached;
 * skips the write when it is already selected. False when no TCA was found,
 * the channel is in NODE_TCA_SKIP_MASK or the write failed. */
static bool tca_sel(int ch)
{
    if (tca < 0) {
        return false;
    }
    if (ch >= 0 && ((NODE_TCA_SKIP_MASK >> ch) & 1u)) {
        return false;
    }
    if (ch == tca_cur) {
        return true;
    }
    const uint8_t m = ch < 0 ? 0 : (uint8_t)(1u << ch);
    if (!i2c_write((uint8_t)tca, &m, 1)) {
        tca_cur = -2;
        return false;
    }
    tca_cur = ch;
    return true;
}

bool node_tca_find(void)
{
    tca = -1;
    tca_cur = -2;
    for (unsigned a = NODE_TCA_ADDR_FIRST; a <= NODE_TCA_ADDR_LAST; ++a) {
        if (i2c_probe((uint8_t)a)) {
            tca = (int)a;
            break;
        }
    }
    /* Everything acknowledging: a line held low, not a TCA. */
    if (tca >= 0 && i2c_probe(0x08) && i2c_probe(0x5A)) {
        tca = -1;
    }
    return tca >= 0;
}

int node_tca_addr(void)
{
    return tca;
}

/* ══ AS5600 ════════════════════════════════════════════════════════════════ */

static const uint8_t ENC_CH[6] = NODE_ENC_CHANNELS;

bool node_as5600_raw(unsigned joint, uint16_t *raw)
{
    uint8_t b[2];
    if (joint >= 6 || !tca_sel(ENC_CH[joint]) ||
        !i2c_read_reg(NODE_AS5600_ADDR, NODE_AS5600_RAW_ANGLE, b, 2)) {
        return false;
    }
    *raw = (uint16_t)(((b[0] & 0x0Fu) << 8) | b[1]);
    return true;
}

bool node_as5600_status(unsigned joint, uint8_t *status, uint8_t *agc, uint16_t *magnitude)
{
    uint8_t s, b[3];
    if (joint >= 6 || !tca_sel(ENC_CH[joint]) ||
        !i2c_read_reg(NODE_AS5600_ADDR, NODE_AS5600_STATUS, &s, 1) ||
        !i2c_read_reg(NODE_AS5600_ADDR, NODE_AS5600_AGC, b, 3)) {
        return false;
    }
    *status = s;
    *agc = b[0];
    *magnitude = (uint16_t)(((b[1] & 0x0Fu) << 8) | b[2]);
    return true;
}

/* ══ MPU6050 ═══════════════════════════════════════════════════════════════ */

static struct {
    bool     present;
    bool     referenced;   /* a reference was taken since it was found */
    uint8_t  addr, who;
    float    ax, ay, az, gx, gy, gz, temp_c;
    float    bias[3];
    float    roll, pitch, roll0, pitch0;
    unsigned zero_left;    /* passes left of the reference being taken */
    unsigned zero_n;
    float    zero_sum[5];
    uint8_t  temp_level;
} M;                       /* zeroed: nothing found yet */

/* Reads the MPU6050's accelerometer [g], temperature [C] and gyroscope
 * [deg/s] in one burst from register 0x3B into M. False if it did not answer. */
static bool mpu_raw(void)
{
    uint8_t b[14];
    if (!tca_sel(NODE_MPU_CHANNEL) || !i2c_read_reg(M.addr, 0x3B, b, 14)) {
        return false;
    }
    int16_t v[7];
    for (int i = 0; i < 7; ++i) {
        v[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
    }
    M.ax = v[0] / 16384.0f;          /* +-2 g */
    M.ay = v[1] / 16384.0f;
    M.az = v[2] / 16384.0f;
    M.temp_c = v[3] / 340.0f + 36.53f;
    M.gx = v[4] / 131.0f;            /* +-250 deg/s */
    M.gy = v[5] / 131.0f;
    M.gz = v[6] / 131.0f;
    return true;
}

/* Roll and pitch [deg] from the accelerometer's gravity direction. */
static void acc_angles(float *r, float *p)
{
    *r = atan2f(M.ay, M.az) * 57.29578f;
    *p = atan2f(-M.ax, sqrtf(M.ay * M.ay + M.az * M.az)) * 57.29578f;
}

void node_mpu_tilt_zero(void)
{
    M.zero_left = NODE_TILT_ZERO_PASSES;
    M.zero_n = 0;
    for (float &s : M.zero_sum) {
        s = 0;
    }
}

bool node_mpu_init(void)
{
    M.present = false;
    M.referenced = false;
    if (!tca_sel(NODE_MPU_CHANNEL)) {
        return false;
    }
    for (unsigned a = NODE_MPU_ADDR_FIRST; a <= NODE_MPU_ADDR_LAST; ++a) {
        uint8_t w;
        if (i2c_read_reg((uint8_t)a, 0x75, &w, 1)) {     /* WHO_AM_I */
            M.addr = (uint8_t)a;
            M.who = w;
            M.present = true;
            break;
        }
    }
    if (!M.present) {
        return false;
    }
    /* Clock from the X gyro, 200 Hz sample rate, 44 Hz low pass, +-250 deg/s, +-2 g. */
    const uint8_t cfg[][2] = {{0x6B, 0x01}, {0x19, 0x04}, {0x1A, 0x03}, {0x1B, 0x00}, {0x1C, 0x00}};
    for (const auto &c : cfg) {
        i2c_write(M.addr, c, 2);
    }
    node_mpu_tilt_zero();
    return true;
}

bool node_mpu_present(void)
{
    return M.present;
}

uint8_t node_mpu_who(void)
{
    return M.who;
}

bool node_mpu_update(float dt_s)
{
    if (!M.present) {
        return false;
    }
    if (!mpu_raw()) {
        M.present = false;
        M.referenced = false;
        return false;
    }
    float r, p;
    acc_angles(&r, &p);
    if (M.zero_left > 0) {
        M.zero_sum[0] += M.gx;
        M.zero_sum[1] += M.gy;
        M.zero_sum[2] += M.gz;
        M.zero_sum[3] += r;
        M.zero_sum[4] += p;
        M.zero_n++;
        if (--M.zero_left == 0) {
            const float n = (float)M.zero_n;
            M.bias[0] = M.zero_sum[0] / n;
            M.bias[1] = M.zero_sum[1] / n;
            M.bias[2] = M.zero_sum[2] / n;
            M.roll = M.roll0 = M.zero_sum[3] / n;
            M.pitch = M.pitch0 = M.zero_sum[4] / n;
            M.referenced = true;
            printf("tilt zeroed (gyro bias %.2f %.2f %.2f deg/s)\n",
                   (double)M.bias[0], (double)M.bias[1], (double)M.bias[2]);
            return true;
        }
    }
    const float k = NODE_TILT_ALPHA;
    M.roll = k * (M.roll + (M.gx - M.bias[0]) * dt_s) + (1 - k) * r;
    M.pitch = k * (M.pitch + (M.gy - M.bias[1]) * dt_s) + (1 - k) * p;
    return true;
}

bool node_mpu_ok(void)
{
    return M.present && M.referenced;
}

/* Degrees to hundredths of a degree, saturated to the int16 range. */
static int16_t cdeg(float deg)
{
    const float c = deg * 100.0f;
    if (c > 32767.0f) {
        return 32767;
    }
    if (c < -32768.0f) {
        return -32768;
    }
    return (int16_t)lroundf(c);
}

int16_t node_mpu_roll_cdeg(void)
{
    return node_mpu_ok() ? cdeg(M.roll - M.roll0) : 0;
}

int16_t node_mpu_pitch_cdeg(void)
{
    return node_mpu_ok() ? cdeg(M.pitch - M.pitch0) : 0;
}

float node_mpu_temp_c(void)
{
    return M.temp_c;
}

bool node_mpu_temp_step(uint8_t *level)
{
    *level = M.temp_level;
    if (!M.present) {
        return false;
    }
    const float t = M.temp_c;
    const uint8_t lvl = t >= NODE_TEMP_CRITICAL_C ? 2u : t >= NODE_TEMP_HIGH_C ? 1u : 0u;
    if (lvl < M.temp_level) {
        /* Down only with hysteresis. */
        const float from = M.temp_level == 2 ? NODE_TEMP_CRITICAL_C : NODE_TEMP_HIGH_C;
        if (t > from - NODE_TEMP_HYST_C) {
            return false;
        }
    }
    if (lvl == M.temp_level) {
        return false;
    }
    M.temp_level = lvl;
    *level = lvl;
    return true;
}

uint8_t node_mpu_temp_level(void)
{
    return M.temp_level;
}
