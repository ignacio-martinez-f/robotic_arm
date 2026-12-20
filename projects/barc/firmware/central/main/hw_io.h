// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * hw_io.h - the central's board drivers in the hw variant (PLAN.md,
 * Stage 5): the step generator, the drivers' enables (74HC595), the STOP
 * button, the CAN bus (TWAI) and the flash store. Ported from the proven
 * tests in ~/pruebas/pcb_central_test (t1_enable_drivers, t2_lazo_abierto,
 * t3_can). Every joint index here is 0..5 = joint_1..joint_6: the mapping
 * to the board's connectors M1..M6 (ARM_DRV_CONN) is inside the drivers.
 *
 * arm_hw.c is the only caller; it runs them from its 2 ms control task.
 */
#ifndef BARC_HW_IO_H
#define BARC_HW_IO_H

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

/* ── Enables (hw_enables.c) ─────────────────────────────────────────────────
 * The 74HC595 powers up with random outputs: hw_enables_init is the first
 * thing app_main does, and it loads "every driver disabled". */
esp_err_t hw_enables_init(void);
/* Bit j = joint j's driver enabled. Writes the 595 and latches it. */
void hw_enables_apply(uint8_t mask);
/* The mask last latched, and whether the last write went out whole
 * (ExecStatus' CHECK_DRIVERS). */
uint8_t hw_enables_applied(void);
bool hw_enables_ok(void);

/* ── Steps (hw_stepper.c) ───────────────────────────────────────────────────
 * One MCPWM timer per connector, in rate mode: a signed rate in steps/s
 * (the sign sets DIR, with the DIR setup time the drivers need before the
 * next pulse), 0 = no pulses. Every pulse emitted is counted, signed, so the
 * count is the position in open loop. Safe to call from the control task
 * while the pulses run. */
esp_err_t hw_stepper_init(void);
void hw_stepper_set_rate(int joint, double steps_per_s);
int32_t hw_stepper_count(int joint);
void hw_stepper_set_count(int joint, int32_t count);
/* The highest rate the generator takes, steps/s (rates above are clamped). */
double hw_stepper_max_rate(void);

/* ── The STOP button (hw_stop_button.c) ─────────────────────────────────────
 * GPIO27, debounced. Pressed = the stop engaged: the button's normally
 * closed contact holds the pin at GND; pressed, or a broken wire, opens it
 * and the pull-up takes it HIGH (fail-safe). */
esp_err_t hw_stop_button_init(void);
/* Polled from the control task every tick. */
bool hw_stop_button_pressed(void);

/* ── CAN (hw_can.c) ─────────────────────────────────────────────────────────
 * TWAI on GPIO20/21 at CAN_BITRATE_KBPS, standard ids. Sending never
 * blocks: a full queue drops the frame and counts it. Bus-off is recovered
 * by hw_can_service. */
esp_err_t hw_can_init(void);
bool hw_can_send(uint16_t id, const uint8_t *data, uint8_t len);
/* One received frame, waiting at most timeout_ms; false when none. */
bool hw_can_receive(uint16_t *id, uint8_t data[8], uint8_t *len, uint32_t timeout_ms);
/* Once a pass: bus-off recovery, error counters. */
void hw_can_service(void);
typedef struct {
    uint32_t tx_dropped, rx_missed, bus_off;
    uint8_t  tec, rec;
} hw_can_stats_t;
void hw_can_stats(hw_can_stats_t *out);

/* ── The flash store (hw_store.c) ───────────────────────────────────────────
 * NVS, namespace "barc". Each joint's continuous encoder count (J4's turns,
 * joint_unwrap.h): saved only when the arm is still, never per turn. */
esp_err_t hw_store_init(void);
bool hw_store_load_count(int joint, int32_t *count);
void hw_store_save_count(int joint, int32_t count);

#endif /* BARC_HW_IO_H */
