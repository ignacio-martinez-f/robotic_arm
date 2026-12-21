// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * pico_encoder.h — Pico encoder-reader module interface
 *
 * Handles communication with the Pico nodes over the CAN bus, inside the
 * ESP32 digital-twin firmware.
 *
 * The Pico is the position authority:
 *   - On connect    → the first position frame is adopted as g_current_steps
 *                     and g_target_steps
 *   - On disconnect → uros.c and motor.c fall back to g_current_steps (open
 *                     loop / dead-reckoning)
 *   - EVT_ZERO_BTN  → g_current_steps = g_target_steps = 0 are synced
 *
 * The frame layouts are defined on the Pico side, in
 * sensor_node_rp2040/can_protocol.cpp and config.h.
 */

#pragma once
#include <stdint.h>
#include <stdatomic.h>

/*
 * Encoder angular position in steps (same scale as g_current_steps).
 * Written by pico_encoder_task (Core 0). Read by uros_task (Core 0).
 */
extern _Atomic int32_t g_encoder_steps;

/*
 * Node online on the CAN bus: 1 = a frame (position OR status) arrived within
 * the timeout, 0 = no frames (timeout > 500 ms or never connected). This proves
 * the bus and the node work; it does NOT mean the encoder reading is valid.
 * Written by pico_encoder_task. Read by uros_task.
 */
extern _Atomic int g_encoder_connected;

/*
 * Magnet/encoder reading is valid: 1 = the Pico is delivering trustworthy
 * position (a position frame implies a valid magnet, since the Pico only streams
 * position when the AS5600 is healthy), 0 = magnet missing/weak or no position.
 * Written by pico_encoder_task. Read by uros_task and the motor control.
 */
extern _Atomic int g_encoder_magnet_ok;

/*
 * Latest AS5600 diagnostics received via MSG_STATUS.
 * Updated by pico_encoder_task when STATUS arrives from the Pico.
 * Read by uros_task to publish /control_status.
 *   g_encoder_agc   — 0-255 (high = magnet far, low = near). 0 if not received.
 *   g_encoder_mag   — 0-4095, magnetic field. 0 if not received.
 *   g_encoder_flags — (MD<<2)|(MH<<1)|ML from the AS5600 STATUS register.
 */
extern _Atomic int g_encoder_agc;
extern _Atomic int g_encoder_mag;
extern _Atomic int g_encoder_flags;

/*
 * Master calibration (AS5600 raw_zero + source) received via MSG_CALIB.
 * The Pico is authoritative: it persists this in its flash and reports it at
 * boot, after each do_zero, and on demand (REQ_CALIB).
 *   g_encoder_raw_zero      — 0-4095, AS5600 raw that defines zero. 0 default.
 *   g_encoder_calib_source  — 0=BTN, 1=SER, 0xFF=NONE (uncalibrated).
 *   g_encoder_calib_valid   — 1 once MSG_CALIB was received at least once. 0 default.
 */
extern _Atomic int g_encoder_raw_zero;
extern _Atomic int g_encoder_calib_source;
extern _Atomic int g_encoder_calib_valid;

/*
 * Install and start the CAN (TWAI) driver for the nodes in NODE_CONFIG.
 * Call once in app_main() before launching pico_encoder_task.
 */
void pico_encoder_init(void);

/*
 * FreeRTOS task: read frames from the Pico, update g_encoder_steps and
 * g_encoder_connected, and send the configuration on connect.
 * Pin to Core 0 (alongside uros_task).
 *   xTaskCreatePinnedToCore(pico_encoder_task, "PicoEncTask",
 *                           4096, NULL, 5, NULL, 0);
 */
void pico_encoder_task(void *pvParameters);

/*
 * Pending-zeroing flag. Active (=1) from when a serial CMD_ZERO is issued until
 * the Pico replies with EVT_ZERO_SER. While active, pico_encoder_task ignores
 * POS frames so that g_encoder_steps settles at 0.
 * Set by uros.c (cb_srv_zero). Read and cleared by pico_encoder_task.
 */
extern _Atomic int g_zeroing_pending;

/*
 * Send CMD_ZERO to all active nodes (a broadcast on the CAN bus).
 * Called by uros.c (cb_srv_zero) when the operator declares a new origin.
 * The Pico replies with EVT_ZERO_SER confirming the virtual zero.
 */
void pico_encoder_send_zero(void);

/*
 * Ask the Pico for a fresh AS5600 read (sends MSG_REQ_STATUS).
 * The Pico replies with MSG_STATUS, updating g_encoder_agc/mag/flags.
 * Called by cb_srv_refresh so the operator always gets the current magnet
 * status when requesting STATUS, not cached values.
 */
void pico_encoder_send_req_status(void);

/*
 * True only when the encoder reading is usable for closed-loop control:
 * the node is online AND the magnet is valid. The control loop uses this (not
 * g_encoder_connected) so it never closes the loop on stale/invalid feedback.
 */
bool pico_encoder_usable(void);
