// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * main.cpp — Sensor node of the NEMA test bench (RP2040)
 *
 * WHY IT EXISTS
 *   The joint angle is measured by an AS5600 magnetic encoder on the motor
 *   shaft. This small board sits next to it, converts the angle to joint steps
 *   and sends them to the controller (ESP32-P4), which has no encoder input of
 *   its own. It also owns the zero reference: it stores it in flash, so it
 *   survives a controller reset.
 *
 * WHAT IT RECEIVES (CAN, MCP2515 on SPI1, 250 kbps)
 *   Configuration (CFG_MOTOR, CFG_GEAR), a zero command (CMD_ZERO) and requests
 *   for status and calibration (REQ_STATUS, REQ_CALIB) from the controller.
 *   The frame layouts are in can_protocol.cpp; the ids and codes in config.h.
 *
 * WHAT IT SENDS (CAN)
 *   MSG_POS (joint steps) every PERIOD_US while the magnet is valid; MSG_EVENT
 *   (zero by button, zero by command, magnet lost, magnet recovered);
 *   MSG_STATUS (magnet flags, AGC, magnitude); MSG_CALIB (stored zero and its
 *   source). Same files as above.
 *
 * WHAT IT READS (I2C, AS5600 on I2C0, 400 kHz)
 *   The 12-bit angle every loop, and the magnet status every MAG_CHECK_FRAMES
 *   frames (as5600.cpp).
 *
 * WHAT IT DOES NOT HAVE
 *   No micro-ROS, no WiFi and no UDP reset: the controller handles those. The
 *   only console is USB CDC, kept for flashing; nothing is printed.
 *
 * STEPS OF THE LOOP, EVERY PERIOD_US
 *   1. Poll CAN; apply a zero command if one arrived.
 *   2. Read the angle and add its wrapped change to the accumulator, only while
 *      the magnet is valid.
 *   3. Convert the accumulator to joint steps (steps per rev, direction).
 *   4. Valid magnet: send MSG_POS. Invalid: send a periodic MSG_STATUS instead.
 *   5. Update the LED (two short blinks per second while the magnet is invalid).
 *   6. Every MAG_CHECK_FRAMES frames: read the magnet status and debounce it
 *      (3 bad checks to raise the alert, 2 good ones to clear it).
 *   7. Recover the MCP2515 from bus errors.
 *   8. Once, about 2 s after boot, re-send the status.
 *   9. Zero button: hold it BTN_HOLD_MS to store a new zero.
 *  10. Sleep until the next period.
 */

#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "config.h"
#include "as5600.h"
#include "storage.h"
#include "can_protocol.h"

/* Blinks the LED LED_FLASHES times to confirm a zero was stored. Blocks for
 * 2 * LED_FLASHES * LED_FLASH_MS ms; called after a button zero. */
static void led_confirm(void) {
    for (int i = 0; i < LED_FLASHES; i++) {
        gpio_put(LED_PIN, 1); sleep_ms(LED_FLASH_MS);
        gpio_put(LED_PIN, 0); sleep_ms(LED_FLASH_MS);
    }
}

/* Takes `raw_now` (0..4095 AS5600 counts) as the zero reference: resets the
 * accumulator and the previous raw reading, and persists the zero and its
 * `source` (ZERO_SRC_*) to flash. Called for a button or a command zero. */
static void apply_zero(uint16_t raw_now, uint16_t *zero, int32_t *acum,
                       uint16_t *raw_prev, uint8_t source) {
    *zero     = raw_now & 0x0FFF;
    *acum     = 0;
    *raw_prev = *zero;
    storage_save(*zero, source);
}

/* Entry point: initialises the encoder, GPIO and CAN, reports the boot status,
 * then runs the loop described above. Never returns. */
int main(void) {
    stdio_init_all();   /* USB CDC; enables the 1200-baud reflash trick */

    as5600_init();

    gpio_init(LED_PIN); gpio_set_dir(LED_PIN, GPIO_OUT);
    gpio_init(BTN_PIN); gpio_set_dir(BTN_PIN, GPIO_IN); gpio_pull_up(BTN_PIN);

    can_init();

    /* Report initial magnet status and the stored zero before streaming. */
    uint8_t mag_st = 0;
    as5600_read_status(&mag_st);
    bool boot_md = (mag_st >> 5) & 1;
    bool boot_mh = (mag_st >> 3) & 1;
    bool boot_ml = (mag_st >> 4) & 1;
    can_send_status(boot_md, boot_mh, boot_ml);
    can_send_calib();

    /* Initial position. */
    uint16_t raw_prev = 0;
    as5600_read_angle(&raw_prev);

    uint16_t zero; uint8_t src; int32_t acum;
    if (storage_load(&zero, &src)) {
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
    bool     mag_alert       = !boot_md || boot_ml;  /* current magnet-fault state */
    bool     status_resent   = false;

    uint64_t next = time_us_64();

    while (true) {
        next += PERIOD_US;

        /* Incoming controller frames (config, zero command, status requests). */
        bool zero_cmd = false;
        can_poll_rx(&zero_cmd);

        if (zero_cmd) {
            uint16_t raw_now;
            as5600_read_angle(&raw_now);
            apply_zero(raw_now, &zero, &acum, &raw_prev, ZERO_SRC_SER);
            can_send_event(EVT_ZERO_SER);
            can_send_calib();
            gpio_put(LED_PIN, 1); sleep_ms(200); gpio_put(LED_PIN, 0);
        }

        uint32_t now_ms = to_ms_since_boot(get_absolute_time());

        /* Read angle. A missing magnet yields meaningless angles, so accumulate
         * the wrapped delta only while the magnet is valid; otherwise just track
         * raw so motion resumes cleanly when the magnet returns. */
        uint16_t raw;
        if (!as5600_read_angle(&raw)) raw = raw_prev;
        if (!mag_alert) {
            int16_t diff = (int16_t)raw - (int16_t)raw_prev;
            if (diff >  2048) diff -= 4096;
            if (diff < -2048) diff += 4096;
            acum += diff;
        }
        raw_prev = raw;

        /* Convert to signed joint steps (rounded, direction applied). */
        int64_t acum64 = acum;
        int32_t spr    = (int32_t)config_steps_per_rev();
        int32_t raw_steps = (int32_t)((acum64 * spr +
                            (acum64 >= 0 ? COUNTS_PER_REV/2 : -COUNTS_PER_REV/2))
                            / COUNTS_PER_REV);
        int32_t steps = config_dir_invert() ? -raw_steps : raw_steps;

        /* With a valid magnet, stream position. Without one the angle is
         * unreliable, so do not send position (the controller must not close the
         * loop on it); instead send a periodic status frame so the controller
         * still sees the node as online-but-faulted, with live AGC/MAG for
         * diagnosing the sensor. */
        if (!mag_alert) {
            can_send_pos(steps);
        } else if (frame_count % STATUS_HEARTBEAT_FRAMES == 0) {
            uint8_t st = 0;
            as5600_read_status(&st);
            can_send_status((st >> 5) & 1, (st >> 3) & 1, (st >> 4) & 1);
        }
        frame_count++;

        /* LED reflects the current magnet state without blocking: a missing
         * magnet shows two short blinks + a long pause; a valid magnet stays off. */
        if (mag_alert) {
            uint32_t ph = now_ms % 1000;
            gpio_put(LED_PIN, (ph < 100) || (ph >= 200 && ph < 300));
        } else {
            gpio_put(LED_PIN, 0);
        }

        /* Periodic magnet check with debounce. */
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
                    can_send_event(EVT_MAG_LOST);
                }
            } else {
                mag_bad_count = 0;
                if (mag_alert) {
                    mag_good_count++;
                    if (mag_good_count >= 2) {
                        mag_alert = false; mag_good_count = 0;
                        raw_prev = raw;   /* re-baseline so position resumes without a jump */
                        can_send_event(EVT_MAG_OK);
                        can_send_status(md, mh, ml);
                    }
                }
            }
        }

        /* Recover the CAN controller from bus errors (rate-limited internally). */
        can_recovery_tick();

        /* One-shot status re-send (~2 s after boot): the first status is read
         * right after AS5600 init, before the sensor settles, so a transient
         * ML=1 can get cached by the controller. */
        if (frame_count == 300 && !status_resent) {
            uint8_t st = 0;
            as5600_read_status(&st);
            bool md = (st >> 5) & 1;
            bool mh = (st >> 3) & 1;
            bool ml = (st >> 4) & 1;
            can_send_status(md, mh, ml);
            status_resent = true;
        }

        /* Manual zero: hold the button for BTN_HOLD_MS. */
        bool btn = !gpio_get(BTN_PIN);

        if (btn && !btn_was_pressed) { btn_press_ms = now_ms; btn_saved = false; }
        if (!btn)                    { btn_press_ms = 0;      btn_saved = false; }
        btn_was_pressed = btn;

        uint32_t held_ms = (btn && btn_press_ms > 0) ? (now_ms - btn_press_ms) : 0;

        if (held_ms >= BTN_HOLD_MS && !btn_saved) {
            uint16_t raw_now;
            as5600_read_angle(&raw_now);
            apply_zero(raw_now, &zero, &acum, &raw_prev, ZERO_SRC_BTN);
            can_send_event(EVT_ZERO_BTN);
            can_send_calib();
            led_confirm();
            btn_press_ms = 0; btn_saved = true;
        }

        int64_t wait = (int64_t)(next - time_us_64());
        if (wait > 0) sleep_us((uint32_t)wait);
    }
}
