/*
 * Test bus i2c0 GP4/GP5 @ 400 kHz (metodo exacto del AS5600):
 * lee AS5600 (0x36, angulo = salud del bus) + MPU6050 (0x68, WHO/tilt) en el mismo bus.
 * Si el AS5600 sigue dando angulo mientras el MPU cae -> bus OK, MPU defectuoso.
 *
 * Cableado: AS5600 y MPU comparten SDA->GP4 (pin6) / SCL->GP5 (pin7).
 */
#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "hardware/gpio.h"

#define I2C_PORT  i2c0
#define SDA_PIN   4
#define SCL_PIN   5
#define LED_PIN   PICO_DEFAULT_LED_PIN

#define AS5600_ADDR 0x36
#define REG_ANGLE_H 0x0E

#define MPU_ADDR    0x68
#define REG_PWR1    0x6B
#define REG_WHO     0x75
#define REG_ACCEL   0x3B

#define ACCEL_LSB 16384.0f
#define TILT_THR  10.0f
#define R2D       57.29578f
#define TMO       5000

static bool rd(uint8_t addr, uint8_t reg, uint8_t *b, size_t n) {
    if (i2c_write_timeout_us(I2C_PORT, addr, &reg, 1, true, TMO) < 0) return false;
    return i2c_read_timeout_us(I2C_PORT, addr, b, n, false, TMO) >= 0;
}
static void wr(uint8_t addr, uint8_t reg, uint8_t v) {
    uint8_t b[2] = { reg, v };
    i2c_write_timeout_us(I2C_PORT, addr, b, 2, false, TMO);
}

int main(void) {
    stdio_init_all();
    gpio_init(LED_PIN); gpio_set_dir(LED_PIN, GPIO_OUT);

    i2c_init(I2C_PORT, 400000);   /* 400 kHz, igual que el AS5600 operativo */
    gpio_set_function(SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(SDA_PIN);
    gpio_pull_up(SCL_PIN);

    sleep_ms(2000);
    printf("\n=== Bus i2c0 GP4/5 @400k: AS5600(0x36) + MPU6050(0x68) ===\n");

    uint8_t who = 0; rd(MPU_ADDR, REG_WHO, &who, 1);
    printf("MPU WHO_AM_I = 0x%02X\n", who);
    wr(MPU_ADDR, REG_PWR1, 0x00);   /* wake MPU */
    sleep_ms(100);

    uint32_t n = 0;
    while (true) {
        /* --- AS5600: angulo (referencia de salud del bus) --- */
        char as[16];
        uint8_t a[2];
        if (rd(AS5600_ADDR, REG_ANGLE_H, a, 2)) {
            uint16_t ang = (uint16_t)(((a[0] & 0x0F) << 8) | a[1]);
            snprintf(as, sizeof(as), "%4u", ang);
        } else {
            snprintf(as, sizeof(as), "FAIL");
        }

        /* --- MPU: WHO + tilt --- */
        char mp[48];
        uint8_t w = 0; rd(MPU_ADDR, REG_WHO, &w, 1);
        uint8_t r[14];
        if (rd(MPU_ADDR, REG_ACCEL, r, 14)) {
            int16_t ax = (int16_t)((r[0] << 8) | r[1]);
            int16_t ay = (int16_t)((r[2] << 8) | r[3]);
            int16_t az = (int16_t)((r[4] << 8) | r[5]);
            float axg = ax/ACCEL_LSB, ayg = ay/ACCEL_LSB, azg = az/ACCEL_LSB;
            float amag = sqrtf(axg*axg + ayg*ayg + azg*azg);
            float tilt = (amag > 0.01f) ? acosf(azg/amag)*R2D : 0;
            bool alarm = tilt > TILT_THR;
            gpio_put(LED_PIN, alarm);
            snprintf(mp, sizeof(mp), "WHO=0x%02X tilt=%5.1f %s", w, tilt, alarm ? "ALARM" : "ok");
        } else {
            snprintf(mp, sizeof(mp), "WHO=0x%02X read fail", w);
        }

        if (++n % 5 == 0)
            printf("AS5600 ang=%s | MPU %s\n", as, mp);
        sleep_ms(20);
    }
}
