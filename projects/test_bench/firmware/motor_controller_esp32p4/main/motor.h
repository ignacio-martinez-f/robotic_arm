// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// ═══════════════════════════════════════════════════════════════════════════════
// motor.h — NEMA23 position/velocity control via RMT/DMA
// ═══════════════════════════════════════════════════════════════════════════════
//
// motor_task (Core 1) runs at a fixed period Ts = 20 ms (50 Hz).
// Each tick computes: steps_this_period = velocity × Ts
//
//   VELOCITY MODE  — g_vel_target_rpm != 0
//     Trapezoidal ramp (460 RPM/s). On release: deferred latch to the encoder.
//
//   POSITION MODE  — g_vel_target_rpm == 0
//     Three-state machine:
//       DEADBAND → SCURVE → PID → DEADBAND
//     SCURVE: online S-curve — accelerate toward RPM_MAX, brake when close,
//             hand over to PID when velocity ≤ SCURVE_HANDOVER.
//     PID:    final correction ~33 steps at ≤20 RPM (pid.c).
//     The dynamic handover guarantees PID always receives ~33 steps / ≤20 RPM
//     regardless of the move size.
//
// Pins: DIR → GPIO23, STEP → GPIO22 (P4)
// Driver: TB6600 1/8 microstepping (200 × 8 = 1600 steps/rev)
// ═══════════════════════════════════════════════════════════════════════════════

#pragma once
#include <stdint.h>
#include <stdatomic.h>

// ─── Position limits ─────────────────────────────────────────────────────────
#define STEPS_PER_REV  1600   // TB6600 1/8 microstepping
#define MAX_STEPS       800   // ±π rad / ±180°

// ─── Velocity limit (shared with uros.c) ─────────────────────────────────────
#define VEL_MAX_RPM     60

// ─── Control period ───────────────────────────────────────────────────────────
#define CTRL_TS_MS   20        // fixed period [ms]
#define CTRL_TS_S    0.020f    // same in seconds

// ─── Deadband (with hysteresis) ──────────────────────────────────────────────
#define DEADBAND_STEPS  2      // enter rest at ±2 steps (±0.45°)
#define DEADBAND_EXIT   6      // leave rest if error > ±6 steps (±1.35°)

// ─── Dynamic S-curve → PID handover ──────────────────────────────────────────
// PID takes over once the S-curve has decelerated to this speed.
// Braking distance to SCURVE_HANDOVER → ~33 steps ≈ ±7° when entering PID.
#define SCURVE_HANDOVER  20.0f   // [RPM]

// ─── State shared between cores ──────────────────────────────────────────────
extern _Atomic int32_t g_target_steps;
extern _Atomic int32_t g_current_steps;
extern _Atomic int32_t g_vel_target_rpm;
extern _Atomic int     g_motor_dir_invert;
extern _Atomic int     g_motor_moving;     // 1 = velocity mode active or braking
extern _Atomic int     g_home_requested;   // 1 = go to 0 after braking (CMD_HOME)
extern _Atomic int     g_estop;            // 1 = safety brake active (full lock)

// ─── API ──────────────────────────────────────────────────────────────────────
void motor_init(void);
void motor_task(void *pvParameters);   // pin to Core 1
void motor_set_pid_gains(float kp, float ki, float kd);
