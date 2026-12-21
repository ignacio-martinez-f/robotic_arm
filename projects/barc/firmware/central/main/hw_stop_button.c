// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * hw_stop_button.c - the STOP button on GPIO27 (hw_io.h).
 *
 * WIRING. The pin is an input with the internal pull-up, the contact
 * taking it to GND through the STOP connector. The button is wired by its
 * NORMALLY CLOSED contact (the LA38-11ZS's NC pair): at rest the contact holds the pin
 * at GND (LOW); pressing it opens the contact and the pull-up takes the pin
 * HIGH. So pressed = HIGH, and a broken wire, a loose connector or a failed
 * button also opens the pin: the arm stops (fail-safe).
 *
 * DEBOUNCE, for a caller polling every 2 ms (arm_hw.c's control task, the
 * only caller, so no lock). Time-based, from esp_timer, so a late poll does
 * not stretch it:
 *  - PRESS is safety and is reported fast: the raw level must read pressed
 *    on consecutive polls spanning STOP_PRESS_MS = 4 ms (3 polls at 2 ms),
 *    so it is reported at most ~6 ms after the contact opens (up to one
 *    poll to see it, 4 ms to confirm). A single noisy sample is ignored.
 *  - RELEASE must read released on every poll for STOP_RELEASE_MS = 50 ms:
 *    a bouncing or chattering contact keeps the stop engaged.
 *  - At boot the button starts as pressed: a released button is reported
 *    released only after 50 ms of released readings.
 */
#include "hw_io.h"

#include "driver/gpio.h"
#include "esp_timer.h"

/* The STOP button's input pin. */
#define STOP_PIN GPIO_NUM_27
/* Normally closed contact to GND: pressed (or a broken wire) = HIGH. */
#define STOP_PRESSED_LEVEL 1

#define STOP_PRESS_MS   4
#define STOP_RELEASE_MS 50

/* Debounce state, touched only by the control task. */
static bool    s_pressed = true;  /* the debounced state */
static bool    s_raw_last = true; /* the raw state at the last poll */
static int64_t s_raw_since_us;    /* when the raw state last changed */

/* Configures GPIO27 as an input with pull-up and starts the debounce in the
 * pressed state, so the arm stays stopped until the button is read released. */
esp_err_t hw_stop_button_init(void)
{
    gpio_config_t in = {
        .pin_bit_mask = 1ULL << STOP_PIN,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,  /* the STOP contact pulls it to GND */
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&in);
    s_pressed = true;
    s_raw_last = true;
    s_raw_since_us = esp_timer_get_time();
    return err;
}

/* Debounced state of the STOP button: true while the stop is engaged.
 * Call it every control tick; a press is confirmed after STOP_PRESS_MS, a
 * release after STOP_RELEASE_MS [ms]. */
bool hw_stop_button_pressed(void)
{
    int64_t now = esp_timer_get_time();
    bool raw = gpio_get_level(STOP_PIN) == STOP_PRESSED_LEVEL;
    if (raw != s_raw_last) {
        s_raw_last = raw;
        s_raw_since_us = now;
    }
    if (raw != s_pressed) {
        int64_t hold_us = (int64_t)(raw ? STOP_PRESS_MS : STOP_RELEASE_MS) * 1000;
        if (now - s_raw_since_us >= hold_us) {
            s_pressed = raw;
        }
    }
    return s_pressed;
}
