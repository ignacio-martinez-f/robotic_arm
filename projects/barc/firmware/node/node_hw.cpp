// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_hw.cpp - LED, buttons, tool ports (node_hw.h).
 */
#include "node_hw.h"

#include <stdio.h>

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/pwm.h"
#include "pico/stdlib.h"

#include "can_protocol.h"
#include "node_config.h"
extern "C" {
#include "node_tool.h"
}

static const uint8_t BTN_PIN[6] = NODE_BUTTON_PINS;

static inline unsigned tool_pin(unsigned port) { return NODE_TOOL_PIN0 + port; }

/* Makes `pin` a GPIO input with the given pull: >0 up, 0 down, <0 none. */
static void pin_input(unsigned pin, int pull)
{
    gpio_init(pin);                            /* SIO, input, low */
    gpio_set_dir(pin, GPIO_IN);
    if (pull > 0) {
        gpio_pull_up(pin);
    } else if (pull == 0) {
        gpio_pull_down(pin);
    } else {
        gpio_disable_pulls(pin);
    }
}

void node_hw_init(void)
{
    gpio_init(NODE_PIN_LED);
    gpio_set_dir(NODE_PIN_LED, GPIO_OUT);
    gpio_put(NODE_PIN_LED, 1);
    for (uint8_t p : BTN_PIN) {
        pin_input(p, 1);
    }
    for (unsigned port = 0; port < CAN_TOOL_PORTS; port++) {
        pin_input(tool_pin(port), -1);
    }
}

void node_hw_led(bool on)
{
    gpio_put(NODE_PIN_LED, on);
}

uint8_t node_hw_buttons(void)
{
    uint8_t m = 0;
    for (unsigned j = 0; j < 6; j++) {
        if (!gpio_get(BTN_PIN[j])) {           /* to GND when pressed */
            m |= (uint8_t)(1u << j);
        }
    }
    return m;
}

/* ── PWM slices ────────────────────────────────────────────────────────────
 * A slice's timebase: the clock divider (8.4 fixed point, div16 = 16 x the
 * divider) and the wrap (period = wrap + 1 ticks). */
typedef struct {
    bool     on;
    uint32_t div16;
    uint32_t wrap;
} timebase_t;

static timebase_t slice_tb[NUM_PWM_SLICES];
static uint8_t applied_mode[CAN_TOOL_PORTS];
static bool applied_once = false;

static bool pwm_mode(uint8_t mode)
{
    return mode == CAN_MODE_SERVO || mode == CAN_MODE_PWM;
}

static uint32_t clamp_u32(uint32_t v, uint32_t lo, uint32_t hi)
{
    return v < lo ? lo : v > hi ? hi : v;
}

static uint32_t effective_hz(uint8_t mode, uint16_t freq)
{
    if (mode == CAN_MODE_SERVO) {
        return clamp_u32(freq ? freq : NODE_SERVO_DEFAULT_HZ, NODE_SERVO_MIN_HZ, NODE_SERVO_MAX_HZ);
    }
    return clamp_u32(freq ? freq : NODE_PWM_DEFAULT_HZ, NODE_PWM_MIN_HZ, NODE_PWM_MAX_HZ);
}

/* The slice timebase for a port in `mode` (SERVO or PWM) at `freq` [Hz]
 * (0 = the mode's default). A servo counts 1 us ticks; a PWM port takes the
 * smallest integer divider whose 16-bit counter reaches the period. */
static timebase_t timebase_for(uint8_t mode, uint16_t freq)
{
    const uint64_t clk = clock_get_hz(clk_sys);
    const uint64_t f = effective_hz(mode, freq);
    timebase_t tb;
    tb.on = true;
    if (mode == CAN_MODE_SERVO) {
        /* 1 us ticks: the pulse is written in microseconds. */
        tb.div16 = (uint32_t)clamp_u32((uint32_t)((clk * 16u + 500000u) / 1000000u), 16u, 4095u);
    } else {
        /* The smallest integer divider that fits the period in 16 bits. */
        const uint64_t per = f * 65535u;
        tb.div16 = clamp_u32((uint32_t)((clk + per - 1u) / per), 1u, 255u) * 16u;
    }
    uint64_t wrap = clk * 16u / (tb.div16 * f);
    wrap = wrap > 0 ? wrap - 1u : 0u;
    tb.wrap = (uint32_t)(wrap > 65534u ? 65534u : wrap);   /* wrap + 1 fits a level */
    return tb;
}

/* The counter level that gives `value` on a slice running `tb`: microseconds
 * of pulse for a servo, per mille of duty for a PWM port; at most the full
 * period. */
static uint16_t level_for(const timebase_t &tb, uint8_t mode, uint16_t value)
{
    uint64_t ticks;
    if (mode == CAN_MODE_SERVO) {
        const uint64_t clk = clock_get_hz(clk_sys);
        ticks = (uint64_t)value * clk * 16u / ((uint64_t)tb.div16 * 1000000u);
    } else {
        const uint32_t permille = value > 1000u ? 1000u : value;
        ticks = (uint64_t)(tb.wrap + 1u) * permille / 1000u;
    }
    return (uint16_t)(ticks > tb.wrap + 1u ? tb.wrap + 1u : ticks);
}

/* Sets up the PWM slice shared by ports `first` and `first` + 1. The first
 * of the two in SERVO or PWM mode owns the slice's timebase; the slice is
 * switched off when neither is, and reprogrammed only when its timebase
 * changes. Warns on the console when the other port asks another frequency. */
static void apply_pair(unsigned first)
{
    const unsigned slice = pwm_gpio_to_slice_num(tool_pin(first));
    int owner = -1;
    for (unsigned p = first; p < first + 2 && p < CAN_TOOL_PORTS; p++) {
        if (owner < 0 && pwm_mode(node_tool_mode(p))) {
            owner = (int)p;
        }
    }
    timebase_t &cur = slice_tb[slice];
    if (owner < 0) {
        if (cur.on) {
            pwm_set_enabled(slice, false);
            cur.on = false;
        }
        return;
    }
    const can_tool_port_t *oc = node_tool_port((unsigned)owner);
    const timebase_t want = timebase_for(oc->mode, oc->frequency_hz);
    if (!cur.on || cur.div16 != want.div16 || cur.wrap != want.wrap) {
        pwm_config c = pwm_get_default_config();
        pwm_config_set_clkdiv_int_frac4(&c, want.div16 >> 4, (uint8_t)(want.div16 & 15u));
        pwm_config_set_wrap(&c, (uint16_t)want.wrap);
        pwm_init(slice, &c, true);
        cur = want;
        const unsigned other = (unsigned)owner == first ? first + 1 : first;
        if (other < CAN_TOOL_PORTS && pwm_mode(node_tool_mode(other))) {
            const can_tool_port_t *xc = node_tool_port(other);
            if (effective_hz(xc->mode, xc->frequency_hz) != effective_hz(oc->mode, oc->frequency_hz)) {
                printf("warning: T%u and T%u share the PWM; T%u runs at %lu Hz, the frequency of T%u is ignored\n",
                       first + 1, first + 2, (unsigned)owner + 1,
                       (unsigned long)effective_hz(oc->mode, oc->frequency_hz), other + 1);
            }
        }
    }
}

void node_hw_tool_apply(void)
{
    for (unsigned first = 0; first < CAN_TOOL_PORTS; first += 2) {
        apply_pair(first);
    }
    for (unsigned p = 0; p < CAN_TOOL_PORTS; p++) {
        const unsigned pin = tool_pin(p);
        const uint8_t mode = node_tool_mode(p);
        const uint16_t value = node_tool_value(p);
        const bool changed = !applied_once || applied_mode[p] != mode;
        switch (mode) {
        case CAN_MODE_DIGITAL_OUT:
            if (changed) {
                gpio_init(pin);
                gpio_put(pin, value != 0);
                gpio_set_dir(pin, GPIO_OUT);
            }
            gpio_put(pin, value != 0);
            break;
        case CAN_MODE_SERVO:
        case CAN_MODE_PWM:
            pwm_set_gpio_level(pin, level_for(slice_tb[pwm_gpio_to_slice_num(pin)], mode, value));
            if (changed) {
                gpio_set_function(pin, GPIO_FUNC_PWM);   /* after its level: no stray pulse */
            }
            break;
        case CAN_MODE_DIGITAL_IN:
            if (changed) {
                pin_input(pin, NODE_TOOL_INPUT_PULL);
            }
            break;
        default:                                         /* OFF, PWM_IN, FREQUENCY_IN, unknown */
            if (changed) {
                pin_input(pin, -1);
            }
            break;
        }
        applied_mode[p] = mode;
    }
    applied_once = true;
}

void node_hw_tool_read_inputs(void)
{
    for (unsigned p = 0; p < CAN_TOOL_PORTS; p++) {
        const uint8_t mode = node_tool_mode(p);
        if (mode == CAN_MODE_DIGITAL_IN) {
            node_tool_set_input(p, gpio_get(tool_pin(p)) ? 1u : 0u);
        } else if (mode == CAN_MODE_PWM_IN || mode == CAN_MODE_FREQUENCY_IN) {
            node_tool_set_input(p, 0);                   /* to come (docs/en/firmware/node.md) */
        }
    }
}
