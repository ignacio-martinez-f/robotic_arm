// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * node_hw.h - the node's own pins: the LED, the six buttons, and the tool's
 * ten ports T1..T10 = GP6..GP15, driven from node_tool's values.
 *
 * Each port by its mode (CAN_MODE_*):
 *   OFF            input, no pull (high impedance), as at power-on
 *   DIGITAL_OUT    0 low, 1 high (3.3 V)
 *   SERVO          a pulse of `value` microseconds at frequency_hz (0 = 50 Hz),
 *                  value 0 = no pulse
 *   PWM            `value` per mille of duty at frequency_hz (0 = 1 kHz)
 *   DIGITAL_IN     the pin's level, 0/1 (pull: NODE_TOOL_INPUT_PULL)
 *   PWM_IN,
 *   FREQUENCY_IN   to come: an input with no pull, read as 0
 * Two ports of a pair (T1/T2, T3/T4, ... T9/T10) share one PWM slice and so
 * one frequency: the pair's first servo/PWM port (the lower number) sets
 * it, and the other's frequency_hz is ignored (a console line says so).
 */
#ifndef BARC_NODE_HW_H
#define BARC_NODE_HW_H

#include <stdbool.h>
#include <stdint.h>

/* LED on, buttons with their pull-ups, every tool port high impedance. */
void node_hw_init(void);

/* Drives the LED pin. */
void node_hw_led(bool on);

/* The buttons pressed now, b0 = E1 (J1) .. b5 = E6 (J6). */
uint8_t node_hw_buttons(void);

/* Drive every port from node_tool (its modes and values). */
void node_hw_tool_apply(void);

/* Read the input ports into node_tool (node_tool_set_input). */
void node_hw_tool_read_inputs(void);

#endif /* BARC_NODE_HW_H */
