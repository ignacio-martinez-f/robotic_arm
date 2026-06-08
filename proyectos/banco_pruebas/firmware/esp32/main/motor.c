// ═══════════════════════════════════════════════════════════════════════════════
// motor.c — Control NEMA23 a periodo fijo Ts = 20 ms (50 Hz)
// ═══════════════════════════════════════════════════════════════════════════════
//
// Cada tick calcula: steps = velocity × Ts  (siempre cabe en el periodo)
// Prueba: steps × step_period = (rpm/60×SPR×Ts) × (1/(rpm/60×SPR)) = Ts  ✓
//
// MODO VELOCIDAD  — rampa trapezoidal; steps/periodo proporcionales a RPM.
//   Al soltar: latch diferido al encoder (evita error post-velocidad).
//
// MODO POSICIÓN   — máquina de 3 estados:
//   POS_DEADBAND → POS_SCURVE → POS_PID → POS_DEADBAND
//   - S-curve online: aceleración/crucero/frenado según distancia restante.
//   - Traspaso dinámico cuando vel ≤ SCURVE_HANDOVER (≈ 33 pasos restantes).
//   - Errores pequeños (≤ decel_distance(SCURVE_HANDOVER) ≈ 33 pasos)
//     van directo a PID desde DEADBAND.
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

// ─── Parámetros S-curve (modo posición) ──────────────────────────────────────
#define RPM_MAX_POS   60.0f    // velocidad máxima S-curve [RPM]
#define RPM_START     10.0f    // velocidad mínima de arranque [RPM]
#define ACCEL_RPM_S  120.0f    // aceleración / desaceleración [RPM/s]

// ─── Parámetros rampa trapezoidal (modo velocidad) ───────────────────────────
#define ACCEL_VEL_RPM_S  460.0f   // aceleración en modo vel [RPM/s]
#define RPM_VEL_START     10.0f   // velocidad mínima arranque modo vel [RPM]

// ─── Buffer RMT ───────────────────────────────────────────────────────────────
// Máx pasos/periodo a RPM_MAX_POS=60: 60/60×1600×0.02 = 32 pasos; +margen
#define MAX_STEPS_PER_PERIOD  64

// ─── Máquina de estados modo posición ────────────────────────────────────────
typedef enum { POS_DEADBAND, POS_SCURVE, POS_PID } pos_mode_t;

// ─── Estado compartido entre núcleos ─────────────────────────────────────────
_Atomic int32_t g_target_steps    = 0;
_Atomic int32_t g_current_steps   = 0;
_Atomic int32_t g_vel_target_rpm  = 0;
_Atomic int     g_motor_dir_invert = 0;
_Atomic int     g_motor_moving    = 0;   // 1 = modo vel activo o frenando
_Atomic int     g_home_requested  = 0;   // 1 = ir a 0 al terminar frenado
_Atomic int     g_estop           = 0;   // 1 = freno de seguridad activo (bloqueo total)

// ─── Estado interno RMT ──────────────────────────────────────────────────────
static rmt_channel_handle_t s_rmt_chan     = NULL;
static rmt_encoder_handle_t s_copy_encoder = NULL;
static rmt_symbol_word_t    s_buf[MAX_STEPS_PER_PERIOD];

// ─── Estado PID ──────────────────────────────────────────────────────────────
static pid_state_t s_pid;

// ─── Dirección activa en el pin DIR (-1 = nunca configurado) ─────────────────
static int s_last_dir = -1;

// ─── Primitivas ──────────────────────────────────────────────────────────────

/* Convierte RPM a delay de semipulso [µs].
 * Un paso = nivel_alto(delay_us) + nivel_bajo(delay_us). */
static inline int rpm_to_delay_us(float rpm) {
    return (int)(30000000.0f / (rpm * STEPS_PER_REV));
}

/* Pasos a generar en un periodo Ts para la velocidad dada.
 * steps = rpm/60 × SPR × Ts */
static inline int steps_from_rpm(float rpm) {
    return (int)(rpm / 60.0f * STEPS_PER_REV * CTRL_TS_S);
}

/* Distancia de frenado desde vel hasta RPM_START [pasos].
 * Cinemática: d_steps = (v0²−vf²) × SPR / (120 × ACCEL)
 * A SCURVE_HANDOVER=20 RPM → ≈33 pasos (garantía de traspaso al PID). */
static inline float decel_distance(float vel) {
    if (vel <= RPM_START) return 0.0f;
    return (vel * vel - RPM_START * RPM_START) * STEPS_PER_REV
           / (120.0f * ACCEL_RPM_S);
}

/* Un tick de S-curve: actualiza vel según distancia restante.
 * Frena si remaining ≤ distancia de frenado; acelera si hay margen. */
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

/* Aplica dirección al pin DIR. Devuelve true si cambió (omitir pasos este tick
 * para dar settle time al driver antes del primer pulso). */
static inline bool set_dir(int dir) {
    if (dir == s_last_dir) return false;
    gpio_set_level(PIN_DIR, dir ^ atomic_load(&g_motor_dir_invert));
    s_last_dir = dir;
    return true;
}

/* Construye el buffer RMT y transmite n pasos a delay_us semipulso. Bloqueante.
 * Tiempo de transmisión = n × 2 × delay_us µs = steps_from_rpm(rpm) × Ts ≤ Ts. */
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

// ─── Inicialización ───────────────────────────────────────────────────────────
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
    ESP_LOGI(TAG, "Motor inicializado — rango ±%d pasos (±π rad / ±180°)", MAX_STEPS);
}

void motor_set_pid_gains(float kp, float ki, float kd) {
    pid_init(&s_pid, kp, ki, kd, (float)VEL_MAX_RPM);
    ESP_LOGI(TAG, "PID configurado — Kp=%.3f Ki=%.3f Kd=%.3f", kp, ki, kd);
}

// ─── Tarea de control — Core 1 ────────────────────────────────────────────────
void motor_task(void *pvParameters) {

    /* ── Estado modo velocidad ────────────────────────────────────────────── */
    float s_vel_rpm = 0.0f;
    int   s_vel_dir = -1;      // dirección activa en modo vel (para frenado)

    /* ── Estado modo posición ─────────────────────────────────────────────── */
    pos_mode_t s_pos_mode     = POS_DEADBAND;
    float      s_curve_vel    = 0.0f;
    bool       s_curve_peaked = false;   // true cuando S-curve superó SCURVE_HANDOVER
    int32_t    s_pos_target   = 0;       // target del tick anterior (detección de cambio)

    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CTRL_TS_MS));   // 50 Hz fijo

        // ESTOP: frena en seco y bloquea todo movimiento hasta que se libere.
        // Anclar g_target_steps a g_current_steps en cada tick para que, al
        // liberar, el error sea 0 y el motor no reanude el recorrido anterior.
        if (atomic_load(&g_estop)) {
            int32_t cur    = atomic_load(&g_current_steps);
            s_vel_rpm      = 0.0f;
            s_vel_dir      = -1;
            s_curve_vel    = 0.0f;
            s_curve_peaked = false;
            s_pos_mode     = POS_DEADBAND;
            s_pos_target   = cur;   // sincronizar copia interna
            pid_reset(&s_pid);
            atomic_store(&g_target_steps,   cur);   // ← reanudación sin movimiento al liberar
            atomic_store(&g_motor_moving,   0);
            atomic_store(&g_home_requested, 0);
            continue;
        }

        int32_t vel_cmd     = atomic_load(&g_vel_target_rpm);
        bool    decelerating = (vel_cmd == 0 && s_vel_rpm > 0.0f);

        // ════════════════════════════════════════════════════════════════════
        // MODO VELOCIDAD / FRENADO
        // ════════════════════════════════════════════════════════════════════
        if (vel_cmd != 0 || decelerating) {
            atomic_store(&g_motor_moving, 1);   // bloquea cb_pos_target hasta parar

            /* Reiniciar estado posición al entrar en modo vel */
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
                direction  = s_vel_dir;   // mantener dirección al frenar
                target_rpm = 0.0f;
            }

            if (direction == -1) { s_vel_rpm = 0.0f; continue; }

            /* Cambio de dirección: set pin, resetear vel, saltar un tick */
            if (direction != s_vel_dir) {
                s_vel_rpm = 0.0f;
                set_dir(direction);
                s_vel_dir = direction;
                continue;
            }

            /* Límite de posición — con corrección de overshoot.
             * Si por inercia/rampa de freno terminamos fuera del rango operacional,
             * anclamos target al límite invadido (distinguiendo lado) y dejamos
             * que el control de posición (PID + open-loop deadband) corrija el
             * pequeño error de regreso. Sin esto, el latch diferido aceptaría
             * el overshoot como nuevo target válido (queda fuera de rango). */
            int32_t current = atomic_load(&g_current_steps);
            if ((direction == DIR_CW  && current >= MAX_STEPS) ||
                (direction == DIR_CCW && current <= -MAX_STEPS)) {
                s_vel_rpm = 0.0f;
                /* Marcar target al límite que invadimos. El latch diferido más
                 * abajo respeta este target si current está fuera de rango. */
                int32_t limit_target = (direction == DIR_CW) ? MAX_STEPS : -MAX_STEPS;
                atomic_store(&g_target_steps, limit_target);
                continue;
            }

            /* Rampa trapezoidal — un tick = Ts */
            float delta = ACCEL_VEL_RPM_S * CTRL_TS_S;
            if      (s_vel_rpm < target_rpm) s_vel_rpm = fminf(s_vel_rpm + delta, target_rpm);
            else if (s_vel_rpm > target_rpm) s_vel_rpm = fmaxf(s_vel_rpm - delta, target_rpm);

            /* Parada completa */
            if (s_vel_rpm < RPM_VEL_START * 0.5f) {
                s_vel_rpm = 0.0f;
                /* Prioridades de target al detener velocity:
                 *   1. CMD_HOME → target = 0 (operario lo pidió explícito)
                 *   2. Overshoot fuera de rango → mantener target al límite que fijó
                 *      el check arriba (NO hacer latch al encoder, sería aceptar
                 *      el overshoot como nuevo target válido).
                 *   3. Caso normal → latch al encoder (target = posición real)
                 *      para que el PID no herede error y el motor quede quieto. */
                if (atomic_load(&g_home_requested)) {
                    atomic_store(&g_target_steps,   0);
                    atomic_store(&g_home_requested, 0);
                } else if ((bool)atomic_load(&g_encoder_connected)) {
                    int32_t enc = atomic_load(&g_encoder_steps);
                    atomic_store(&g_current_steps, enc);  /* siempre resync open-loop con encoder */
                    /* Latch del target SOLO si estamos dentro del rango operacional.
                     * Si fuera de rango, el target ya fue anclado al límite por el
                     * check de arriba (motor.c línea ~244) y debe preservarse para
                     * que el PID/deadband corrija de current → límite. */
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

            /* Clamp a headroom de posición */
            int32_t headroom = (direction == DIR_CW)
                               ? (MAX_STEPS - current) : (MAX_STEPS + current);
            if (steps > (int)headroom) steps = (int)headroom;
            if (steps <= 0) continue;

            send_steps(steps, rpm_to_delay_us(rpm_safe));   // dir ya está seteada

            int32_t new_pos = current + ((direction == DIR_CW) ? steps : -steps);
            atomic_store(&g_current_steps, new_pos);
            atomic_store(&g_target_steps,  new_pos);   // target sigue al motor

        // ════════════════════════════════════════════════════════════════════
        // MODO POSICIÓN — máquina de 3 estados
        // ════════════════════════════════════════════════════════════════════
        } else {
            atomic_store(&g_motor_moving,   0);   // habilita cb_pos_target
            atomic_store(&g_home_requested, 0);   // ya no hay frenado pendiente
            s_vel_rpm = 0.0f;
            s_vel_dir = -1;

            bool    enc_ok  = (bool)atomic_load(&g_encoder_connected);
            bool    pid_ok  = enc_ok && (s_pid.kp != 0.0f);
            int32_t target  = atomic_load(&g_target_steps);
            int32_t actual  = enc_ok ? atomic_load(&g_encoder_steps)
                                     : atomic_load(&g_current_steps);
            int32_t error_s = target - actual;
            float   err_abs = fabsf((float)error_s);

            /* Si el target cambió externamente, reiniciar máquina de estados */
            if (target != s_pos_target) {
                s_pos_target   = target;
                s_pos_mode     = POS_DEADBAND;
                s_curve_vel    = 0.0f;
                s_curve_peaked = false;
                pid_reset(&s_pid);
            }

            switch (s_pos_mode) {

            // ── DEADBAND: reposo con histéresis ───────────────────────────
            // Entra a ±DEADBAND_STEPS, sale solo si error > DEADBAND_EXIT.
            case POS_DEADBAND:
                if (err_abs > (float)DEADBAND_EXIT) {
                    /* Umbral de traspaso: a SCURVE_HANDOVER la distancia de
                     * frenado es ≈33 pasos — si el error ya está ahí, PID directo. */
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

            // ── SCURVE: aceleración → crucero → frenado online ────────────
            // Traspasa a PID cuando la desaceleración llega a SCURVE_HANDOVER.
            case POS_SCURVE: {
                if (error_s == 0) { s_pos_mode = POS_DEADBAND; break; }

                int direction = (error_s > 0) ? DIR_CW : DIR_CCW;

                s_curve_vel = s_curve_tick(err_abs, s_curve_vel);
                if (s_curve_vel > SCURVE_HANDOVER) s_curve_peaked = true;

                /* Traspaso: el motor ha acelerado Y desacelerado hasta SCURVE_HANDOVER.
                 * Garantía: PID siempre recibe ≈33 pasos a ≤20 RPM. */
                if (s_curve_vel <= SCURVE_HANDOVER && s_curve_peaked) {
                    if (pid_ok) { pid_reset(&s_pid); s_pos_mode = POS_PID; }
                    else          s_pos_mode = POS_DEADBAND;
                    break;
                }

                /* Verificar que target/vel no cambiaron antes de mover */
                if (atomic_load(&g_target_steps)   != target) break;
                if (atomic_load(&g_vel_target_rpm) != 0)      break;

                int steps = steps_from_rpm(s_curve_vel);
                if (steps <= 0) steps = 1;
                if (steps > (int)err_abs) steps = (int)err_abs;   // no pasar el target
                if (steps <= 0) { s_pos_mode = POS_DEADBAND; break; }

                if (set_dir(direction)) break;   // dir cambió: settle un tick
                send_steps(steps, rpm_to_delay_us(s_curve_vel));
                atomic_store(&g_current_steps,
                    atomic_load(&g_current_steps) + ((direction == DIR_CW) ? steps : -steps));
                break;
            }

            // ── PID: corrección final ≤33 pasos / ≤20 RPM ────────────────
            case POS_PID: {
                if (!pid_ok) { s_pos_mode = POS_DEADBAND; break; }

                if (err_abs <= (float)DEADBAND_STEPS) {
                    pid_reset(&s_pid);
                    s_pos_mode = POS_DEADBAND;
                    break;
                }

                /* Verificar que target/vel no cambiaron antes de mover */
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
                if (steps > (int)err_abs) steps = (int)err_abs;   // evita overshoot
                if (steps <= 0) break;

                if (set_dir(pid_dir)) break;   // dir cambió: settle un tick
                send_steps(steps, rpm_to_delay_us(rpm_abs));
                atomic_store(&g_current_steps,
                    current + ((pid_dir == DIR_CW) ? steps : -steps));
                break;
            }

            }  // switch s_pos_mode
        }
    }
}
