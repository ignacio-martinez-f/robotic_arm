// ═══════════════════════════════════════════════════════════════════════════════
// motor.h — Control de posición/velocidad NEMA23 vía RMT/DMA
// ═══════════════════════════════════════════════════════════════════════════════
//
// motor_task (Core 1) corre a periodo fijo Ts = 20 ms (50 Hz).
// En cada tick calcula: steps_this_period = velocity × Ts
//
//   MODO VELOCIDAD  — g_vel_target_rpm != 0
//     Rampa trapezoidal (460 RPM/s). Al soltar: latch diferido al encoder.
//
//   MODO POSICIÓN   — g_vel_target_rpm == 0
//     Máquina de tres estados:
//       DEADBAND → SCURVE → PID → DEADBAND
//     SCURVE: S-curve online — acelera hacia RPM_MAX, frena al acercarse,
//             traspasa a PID cuando velocity ≤ SCURVE_HANDOVER.
//     PID:    Corrección final ~33 pasos a ≤20 RPM (pid.c).
//     El traspaso dinámico garantiza que PID siempre recibe
//     ~33 pasos / ≤20 RPM independiente del tamaño del movimiento.
//
// Pines: DIR → GPIO23, STEP → GPIO22 (P4)
// Driver: TB6600 1/8 microstepping (200 × 8 = 1600 pasos/rev)
// ═══════════════════════════════════════════════════════════════════════════════

#pragma once
#include <stdint.h>
#include <stdatomic.h>

// ─── Límites de posición ─────────────────────────────────────────────────────
#define STEPS_PER_REV  1600   // TB6600 1/8 microstepping
#define MAX_STEPS       800   // ±π rad / ±180°

// ─── Límite de velocidad (compartido con uros.c) ─────────────────────────────
#define VEL_MAX_RPM     60

// ─── Periodo de control ───────────────────────────────────────────────────────
#define CTRL_TS_MS   20        // periodo fijo [ms]
#define CTRL_TS_S    0.020f    // mismo en segundos

// ─── Zona muerta (con histéresis) ────────────────────────────────────────────
#define DEADBAND_STEPS  2      // entra en reposo a ±2 pasos (±0.45°)
#define DEADBAND_EXIT   6      // sale del reposo si error > ±6 pasos (±1.35°)

// ─── Traspaso dinámico S-curve → PID ─────────────────────────────────────────
// PID toma el control cuando la S-curve ha desacelerado a este valor.
// Distancia de frenado a SCURVE_HANDOVER → ~33 pasos ≈ ±7° al entrar al PID.
#define SCURVE_HANDOVER  20.0f   // [RPM]

// ─── Estado compartido entre núcleos ─────────────────────────────────────────
extern _Atomic int32_t g_target_steps;
extern _Atomic int32_t g_current_steps;
extern _Atomic int32_t g_vel_target_rpm;
extern _Atomic int     g_motor_dir_invert;
extern _Atomic int     g_motor_moving;     // 1 = modo vel activo o frenando
extern _Atomic int     g_home_requested;   // 1 = ir a 0 al terminar frenado (CMD_HOME)
extern _Atomic int     g_estop;            // 1 = freno de seguridad activo (bloqueo total)

// ─── API ──────────────────────────────────────────────────────────────────────
void motor_init(void);
void motor_task(void *pvParameters);   // pinnear a Core 1
void motor_set_pid_gains(float kp, float ki, float kd);
