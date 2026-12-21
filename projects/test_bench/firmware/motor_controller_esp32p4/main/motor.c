// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// ═══════════════════════════════════════════════════════════════════════════════
// motor.c — NEMA23 control at a fixed period Ts = 20 ms (50 Hz)
// ═══════════════════════════════════════════════════════════════════════════════
//
// Each tick computes: steps = velocity × Ts  (always fits in the period)
// Check: steps × step_period = (rpm/60×SPR×Ts) × (1/(rpm/60×SPR)) = Ts  ✓
//
// VELOCITY MODE  — trapezoidal ramp; steps/period proportional to RPM.
//   On release: deferred latch to the encoder (avoids post-velocity error).
//
// POSITION MODE  — 3-state machine:
//   POS_DEADBAND → POS_SCURVE → POS_PID → POS_DEADBAND
//   - online S-curve: accelerate/cruise/brake based on remaining distance.
//   - dynamic handover when vel ≤ SCURVE_HANDOVER (≈ 33 steps remaining).
//   - small errors (≤ decel_distance(SCURVE_HANDOVER) ≈ 33 steps)
//     go straight to PID from DEADBAND.
// ═══════════════════════════════════════════════════════════════════════════════

#include <math.h>
#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "esp_log.h"
#include "motor.h"
#include "pid.h"
#include "pico_encoder.h"

// ─── Hardware ────────────────────────────────────────────────────────────────
#define PIN_DIR           23
#define PIN_STEP          22
#define RMT_RESOLUTION_HZ  1000000   // 1 tick = 1 µs

#define DIR_CW   0
#define DIR_CCW  1
#define TAG "MOTOR"

// ─── S-curve parameters (position mode) ──────────────────────────────────────
#define RPM_MAX_POS   60.0f    // S-curve top speed [RPM]
#define RPM_START     10.0f    // minimum start speed [RPM]
#define ACCEL_RPM_S  120.0f    // acceleration / deceleration [RPM/s]

// ─── Trapezoidal ramp parameters (velocity mode) ─────────────────────────────
#define ACCEL_VEL_RPM_S  460.0f   // acceleration in velocity mode [RPM/s]
#define RPM_VEL_START     10.0f   // minimum start speed in velocity mode [RPM]

// ─── RMT buffer ───────────────────────────────────────────────────────────────
// Max steps/period at RPM_MAX_POS=60: 60/60×1600×0.02 = 32 steps; + margin
#define MAX_STEPS_PER_PERIOD  64

// ─── Position-mode state machine ─────────────────────────────────────────────
typedef enum { POS_DEADBAND, POS_SCURVE, POS_PID } pos_mode_t;

// ─── State shared between cores ──────────────────────────────────────────────
_Atomic int32_t g_target_steps    = 0;
_Atomic int32_t g_current_steps   = 0;
_Atomic int32_t g_vel_target_rpm  = 0;
_Atomic int     g_motor_dir_invert = 0;
_Atomic int     g_motor_moving    = 0;   // 1 = velocity mode active or braking
_Atomic int     g_home_requested  = 0;   // 1 = go to 0 after braking
_Atomic int     g_estop           = 0;   // 1 = safety brake active (full lock)

// ─── Internal RMT state ──────────────────────────────────────────────────────
static rmt_channel_handle_t s_rmt_chan     = NULL;
static rmt_encoder_handle_t s_copy_encoder = NULL;
static rmt_symbol_word_t    s_buf[MAX_STEPS_PER_PERIOD];

// ─── PID state ───────────────────────────────────────────────────────────────
static pid_state_t s_pid;

// ─── Active direction on the DIR pin (-1 = never set) ────────────────────────
static int s_last_dir = -1;

// ─── Primitives ──────────────────────────────────────────────────────────────

/* Convert RPM to half-pulse delay [µs].
 * One step = high(delay_us) + low(delay_us). */
static inline int rpm_to_delay_us(float rpm) {
    return (int)(30000000.0f / (rpm * STEPS_PER_REV));
}

/* Steps to generate in one period Ts for the given speed.
 * steps = rpm/60 × SPR × Ts */
static inline int steps_from_rpm(float rpm) {
    return (int)(rpm / 60.0f * STEPS_PER_REV * CTRL_TS_S);
}

/* Braking distance from vel down to RPM_START [steps].
 * Kinematics: d_steps = (v0²−vf²) × SPR / (120 × ACCEL)
 * At SCURVE_HANDOVER=20 RPM → ≈33 steps (guarantees the PID handover). */
static inline float decel_distance(float vel) {
    if (vel <= RPM_START) return 0.0f;
    return (vel * vel - RPM_START * RPM_START) * STEPS_PER_REV
           / (120.0f * ACCEL_RPM_S);
}

/* One S-curve tick: update vel based on the remaining distance.
 * Brake if remaining ≤ braking distance; accelerate if there is margin. */
static inline float s_curve_tick(float remaining, float vel) {
    if (remaining <= decel_distance(vel)) {
        vel -= ACCEL_RPM_S * CTRL_TS_S;
        if (vel < RPM_START) vel = RPM_START;
    } else if (vel < RPM_MAX_POS) {
        vel += ACCEL_RPM_S * CTRL_TS_S;
        if (vel > RPM_MAX_POS) vel = RPM_MAX_POS;
    }
    return vel;
}

/* Apply the direction to the DIR pin. Returns true if it changed (skip steps
 * this tick to give the driver settle time before the first pulse). */
static inline bool set_dir(int dir) {
    if (dir == s_last_dir) return false;
    gpio_set_level(PIN_DIR, dir ^ atomic_load(&g_motor_dir_invert));
    s_last_dir = dir;
    return true;
}

/* Build the RMT buffer and transmit n steps at delay_us half-pulse. Blocking.
 * Transmit time = n × 2 × delay_us µs = steps_from_rpm(rpm) × Ts ≤ Ts. */
static void send_steps(int n, int delay_us) {
    static const rmt_transmit_config_t tx_cfg = { .loop_count = 0 };
    for (int k = 0; k < n; k++) {
        s_buf[k].level0    = 1;
        s_buf[k].duration0 = (uint16_t)delay_us;
        s_buf[k].level1    = 0;
        s_buf[k].duration1 = (uint16_t)delay_us;
    }
    ESP_ERROR_CHECK(rmt_transmit(s_rmt_chan, s_copy_encoder,
                                 s_buf, n * sizeof(rmt_symbol_word_t), &tx_cfg));
    ESP_ERROR_CHECK(rmt_tx_wait_all_done(s_rmt_chan, portMAX_DELAY));
}

// ─── Initialization ───────────────────────────────────────────────────────────
void motor_init(void) {
    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_DIR),
        .mode         = GPIO_MODE_OUTPUT,
    };
    gpio_config(&io);

    rmt_tx_channel_config_t chan_cfg = {
        .gpio_num          = PIN_STEP,
        .clk_src           = RMT_CLK_SRC_DEFAULT,
        .resolution_hz     = RMT_RESOLUTION_HZ,
        .mem_block_symbols = 128,
        .trans_queue_depth = 1,
        .flags.with_dma    = true,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&chan_cfg, &s_rmt_chan));

    rmt_copy_encoder_config_t copy_cfg = {};
    ESP_ERROR_CHECK(rmt_new_copy_encoder(&copy_cfg, &s_copy_encoder));
    ESP_ERROR_CHECK(rmt_enable(s_rmt_chan));

    pid_init(&s_pid, 0.0f, 0.0f, 0.0f, (float)VEL_MAX_RPM);
    ESP_LOGI(TAG, "Motor initialized — range ±%d steps (±π rad / ±180°)", MAX_STEPS);
}

void motor_set_pid_gains(float kp, float ki, float kd) {
    pid_init(&s_pid, kp, ki, kd, (float)VEL_MAX_RPM);
    ESP_LOGI(TAG, "PID set — Kp=%.3f Ki=%.3f Kd=%.3f", kp, ki, kd);
}

// ─── Control task — Core 1 ────────────────────────────────────────────────────
// Every CTRL_TS_MS: (1) if g_estop is set, hold still and anchor the target;
// (2) if a velocity is commanded or the motor is still braking, run the
// trapezoidal ramp and emit this period's steps; (3) otherwise run the
// position state machine (DEADBAND, SCURVE, PID) toward g_target_steps.
// send_steps() blocks until the pulses of the period are out.
void motor_task(void *pvParameters) {

    /* ── Velocity-mode state ───────────────────────────────────────────────── */
    float s_vel_rpm = 0.0f;
    int   s_vel_dir = -1;      // active direction in velocity mode (for braking)

    /* ── Position-mode state ───────────────────────────────────────────────── */
    pos_mode_t s_pos_mode     = POS_DEADBAND;
    float      s_curve_vel    = 0.0f;
    bool       s_curve_peaked = false;   // true once the S-curve passed SCURVE_HANDOVER
    int32_t    s_pos_target   = 0;       // previous tick's target (change detection)

    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CTRL_TS_MS));   // fixed 50 Hz

        // ESTOP: brake hard and block all motion until released.
        // Anchor g_target_steps to g_current_steps every tick so that, on
        // release, the error is 0 and the motor does not resume the prior move.
        if (atomic_load(&g_estop)) {
            int32_t cur    = atomic_load(&g_current_steps);
            s_vel_rpm      = 0.0f;
            s_vel_dir      = -1;
            s_curve_vel    = 0.0f;
            s_curve_peaked = false;
            s_pos_mode     = POS_DEADBAND;
            s_pos_target   = cur;   // sync internal copy
            pid_reset(&s_pid);
            atomic_store(&g_target_steps,   cur);   // ← resume without motion on release
            atomic_store(&g_motor_moving,   0);
            atomic_store(&g_home_requested, 0);
            continue;
        }

        int32_t vel_cmd     = atomic_load(&g_vel_target_rpm);
        bool    decelerating = (vel_cmd == 0 && s_vel_rpm > 0.0f);

        // ════════════════════════════════════════════════════════════════════
        // VELOCITY / BRAKING MODE
        // ════════════════════════════════════════════════════════════════════
        if (vel_cmd != 0 || decelerating) {
            atomic_store(&g_motor_moving, 1);   // blocks cb_pos_target until stopped

            /* Reset position state when entering velocity mode */
            s_pos_mode     = POS_DEADBAND;
            s_curve_vel    = 0.0f;
            s_curve_peaked = false;
            pid_reset(&s_pid);

            int   direction;
            float target_rpm;

            if (vel_cmd != 0) {
                direction  = (vel_cmd > 0) ? DIR_CW : DIR_CCW;
                target_rpm = (float)abs((int)vel_cmd);
            } else {
                direction  = s_vel_dir;   // keep direction while braking
                target_rpm = 0.0f;
            }

            if (direction == -1) { s_vel_rpm = 0.0f; continue; }

            /* Direction change: set pin, reset vel, skip one tick */
            if (direction != s_vel_dir) {
                s_vel_rpm = 0.0f;
                set_dir(direction);
                s_vel_dir = direction;
                continue;
            }

            /* Position limit — with overshoot correction.
             * If inertia/braking ramp leaves us outside the operating range,
             * anchor the target to the invaded limit (per side) and let position
             * control (PID + open-loop deadband) correct the small error back.
             * Without this, the deferred latch would accept the overshoot as a
             * valid new target (out of range). */
            int32_t current = atomic_load(&g_current_steps);
            if ((direction == DIR_CW  && current >= MAX_STEPS) ||
                (direction == DIR_CCW && current <= -MAX_STEPS)) {
                s_vel_rpm = 0.0f;
                /* Pin the target to the invaded limit. The deferred latch below
                 * honors this target while current is out of range. */
                int32_t limit_target = (direction == DIR_CW) ? MAX_STEPS : -MAX_STEPS;
                atomic_store(&g_target_steps, limit_target);
                continue;
            }

            /* Trapezoidal ramp — one tick = Ts */
            float delta = ACCEL_VEL_RPM_S * CTRL_TS_S;
            if      (s_vel_rpm < target_rpm) s_vel_rpm = fminf(s_vel_rpm + delta, target_rpm);
            else if (s_vel_rpm > target_rpm) s_vel_rpm = fmaxf(s_vel_rpm - delta, target_rpm);

            /* Full stop */
            if (s_vel_rpm < RPM_VEL_START * 0.5f) {
                s_vel_rpm = 0.0f;
                /* Target priority when stopping velocity:
                 *   1. CMD_HOME → target = 0 (operator asked for it explicitly)
                 *   2. Overshoot out of range → keep the target at the limit set
                 *      by the check above (do NOT latch to the encoder, that would
                 *      accept the overshoot as a valid new target).
                 *   3. Normal case → latch to the encoder (target = real position)
                 *      so the PID inherits no error and the motor stays still. */
                if (atomic_load(&g_home_requested)) {
                    atomic_store(&g_target_steps,   0);
                    atomic_store(&g_home_requested, 0);
                } else if (pico_encoder_usable()) {
                    int32_t enc = atomic_load(&g_encoder_steps);
                    atomic_store(&g_current_steps, enc);  /* always resync open-loop with encoder */
                    /* Latch the target ONLY if we are inside the operating range.
                     * If out of range, the target was already pinned to the limit
                     * by the check above and must be preserved so the PID/deadband
                     * corrects from current → limit. */
                    if (enc <= MAX_STEPS && enc >= -MAX_STEPS) {
                        atomic_store(&g_target_steps, enc);
                    }
                }
                atomic_store(&g_motor_moving, 0);
                continue;
            }

            float   rpm_safe = fmaxf(s_vel_rpm, RPM_VEL_START);
            int     steps    = steps_from_rpm(rpm_safe);
            if (steps <= 0) continue;

            /* Clamp to position headroom */
            int32_t headroom = (direction == DIR_CW)
                               ? (MAX_STEPS - current) : (MAX_STEPS + current);
            if (steps > (int)headroom) steps = (int)headroom;
            if (steps <= 0) continue;

            send_steps(steps, rpm_to_delay_us(rpm_safe));   // dir already set

            int32_t new_pos = current + ((direction == DIR_CW) ? steps : -steps);
            atomic_store(&g_current_steps, new_pos);
            atomic_store(&g_target_steps,  new_pos);   // target follows the motor

        // ════════════════════════════════════════════════════════════════════
        // POSITION MODE — 3-state machine
        // ════════════════════════════════════════════════════════════════════
        } else {
            atomic_store(&g_motor_moving,   0);   // enables cb_pos_target
            atomic_store(&g_home_requested, 0);   // no braking pending
            s_vel_rpm = 0.0f;
            s_vel_dir = -1;

            bool    enc_ok  = pico_encoder_usable();
            bool    pid_ok  = enc_ok && (s_pid.kp != 0.0f);
            int32_t target  = atomic_load(&g_target_steps);
            int32_t actual  = enc_ok ? atomic_load(&g_encoder_steps)
                                     : atomic_load(&g_current_steps);
            int32_t error_s = target - actual;
            float   err_abs = fabsf((float)error_s);

            /* If the target changed externally, restart the state machine */
            if (target != s_pos_target) {
                s_pos_target   = target;
                s_pos_mode     = POS_DEADBAND;
                s_curve_vel    = 0.0f;
                s_curve_peaked = false;
                pid_reset(&s_pid);
            }

            switch (s_pos_mode) {

            // ── DEADBAND: rest with hysteresis ────────────────────────────
            // Enter at ±DEADBAND_STEPS, leave only if error > DEADBAND_EXIT.
            case POS_DEADBAND:
                if (err_abs > (float)DEADBAND_EXIT) {
                    /* Handover threshold: at SCURVE_HANDOVER the braking distance
                     * is ≈33 steps — if the error is already there, go to PID directly. */
                    if (pid_ok && err_abs <= decel_distance(SCURVE_HANDOVER)) {
                        pid_reset(&s_pid);
                        s_pos_mode = POS_PID;
                    } else {
                        s_curve_vel    = RPM_START;
                        s_curve_peaked = false;
                        s_pos_mode     = POS_SCURVE;
                    }
                }
                break;

            // ── SCURVE: acceleration → cruise → online braking ────────────
            // Hands over to PID once deceleration reaches SCURVE_HANDOVER.
            case POS_SCURVE: {
                if (error_s == 0) { s_pos_mode = POS_DEADBAND; break; }

                int direction = (error_s > 0) ? DIR_CW : DIR_CCW;

                s_curve_vel = s_curve_tick(err_abs, s_curve_vel);
                if (s_curve_vel > SCURVE_HANDOVER) s_curve_peaked = true;

                /* Handover: the motor accelerated AND decelerated to SCURVE_HANDOVER.
                 * Guarantee: PID always receives ≈33 steps at ≤20 RPM. */
                if (s_curve_vel <= SCURVE_HANDOVER && s_curve_peaked) {
                    if (pid_ok) { pid_reset(&s_pid); s_pos_mode = POS_PID; }
                    else          s_pos_mode = POS_DEADBAND;
                    break;
                }

                /* Verify target/vel did not change before moving */
                if (atomic_load(&g_target_steps)   != target) break;
                if (atomic_load(&g_vel_target_rpm) != 0)      break;

                int steps = steps_from_rpm(s_curve_vel);
                if (steps <= 0) steps = 1;
                if (steps > (int)err_abs) steps = (int)err_abs;   // do not pass the target
                if (steps <= 0) { s_pos_mode = POS_DEADBAND; break; }

                if (set_dir(direction)) break;   // dir changed: settle one tick
                send_steps(steps, rpm_to_delay_us(s_curve_vel));
                atomic_store(&g_current_steps,
                    atomic_load(&g_current_steps) + ((direction == DIR_CW) ? steps : -steps));
                break;
            }

            // ── PID: final correction ≤33 steps / ≤20 RPM ────────────────
            case POS_PID: {
                if (!pid_ok) { s_pos_mode = POS_DEADBAND; break; }

                if (err_abs <= (float)DEADBAND_STEPS) {
                    pid_reset(&s_pid);
                    s_pos_mode = POS_DEADBAND;
                    break;
                }

                /* Verify target/vel did not change before moving */
                if (atomic_load(&g_target_steps)   != target) break;
                if (atomic_load(&g_vel_target_rpm) != 0)      break;

                float out_rpm = pid_update(&s_pid, (float)error_s, CTRL_TS_S);
                int   pid_dir = (out_rpm >= 0.0f) ? DIR_CW : DIR_CCW;
                float rpm_abs = fmaxf(fabsf(out_rpm), RPM_START);

                int32_t current = atomic_load(&g_current_steps);
                if ((pid_dir == DIR_CW  && current >= MAX_STEPS) ||
                    (pid_dir == DIR_CCW && current <= -MAX_STEPS)) break;

                int steps = steps_from_rpm(rpm_abs);
                if (steps <= 0) steps = 1;
                if (steps > (int)err_abs) steps = (int)err_abs;   // avoid overshoot
                if (steps <= 0) break;

                if (set_dir(pid_dir)) break;   // dir changed: settle one tick
                send_steps(steps, rpm_to_delay_us(rpm_abs));
                atomic_store(&g_current_steps,
                    current + ((pid_dir == DIR_CW) ? steps : -steps));
                break;
            }

            }  // switch s_pos_mode
        }
    }
}
