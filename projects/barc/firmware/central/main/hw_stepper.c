// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * hw_stepper.c - the step generator of PCB-Central in rate mode (hw_io.h).
 * One MCPWM timer per connector (2 groups x 3 timers), each counting at 1 MHz;
 * the generator raises PUL at the timer's empty event (TEZ) and lowers it
 * at a comparator PULSE_TICKS later, so every timer cycle can carry one
 * step; the comparator's ISR, at the end of each cycle's pulse, decides the
 * NEXT cycle (its period, and whether it carries a pulse) and loads it with
 * update_period_on_empty: the hardware applies it at the next TEZ, never
 * mid-cycle, whatever the ISR's latency (glitch-free). All six joints can run at
 * once this way, with the real time equal to the programmed one.
 *
 * RATE MODE. The caller (step_follow.c) gives a signed rate every tick and
 * this file only turns it into pulses (it plans no ramps):
 *  - Each joint keeps the time since its last pulse (ns). At each cycle's
 *    decision the next pulse is due when that time reaches 1e9/|rate|: the
 *    next cycle either carries the pulse (with a period that lands on the
 *    pulse after it) or waits without one (the generator forced low, as when
 *    idle). The rounding to the 1 us tick is carried from pulse to
 *    pulse, so the mean rate is exact.
 *  - A new rate takes effect at the next cycle's decision: cycles last at
 *    most CHUNK_TICKS (1 ms), so a change is seen within ~1 ms even at the
 *    lowest rates. A faster rate never makes up "late" pulses.
 *  - 0 = no pulses: the generator stays forced low and the timer turns idle
 *    at CHUNK_TICKS. A cycle already decided when the rate goes to 0 still
 *    runs: at most one pulse follows the call, and it is counted.
 *  - A sign change sets DIR at the end of a pulse, then inserts a cycle
 *    without a pulse of DIR_SETUP_TICKS (50 us) before
 *    the next one can carry a pulse.
 *
 * COUNTING. Every emitted pulse is counted in the same comparator ISR that
 * schedules the cycles: the ISR of a cycle that carried a pulse adds the
 * pulse's sign. No PCNT: the ISR knows exactly which cycles were released.
 * The
 * count, the rate and the ISR state of each joint are behind a spinlock,
 * so hw_stepper_count / hw_stepper_set_count / hw_stepper_set_rate are safe
 * from a task while the pulses run.
 *
 * LIMITS. The ISR must run within the 20 us between a pulse's end and the
 * next TEZ at the fastest rate (13.5 us at most was measured); a longer
 * interrupt latency could miscount one pulse. The ISR is not IRAM-safe
 * (the MCPWM driver's force-level call lives in flash): while the flash
 * cache is off (an NVS write) it waits, and the last decided cycle repeats
 * uncounted if it carried a pulse. hw_store_save_count is only called with
 * the arm still (every rate 0), when the repeated cycle carries no pulse.
 *
 * ARM_DIRECTION is not applied here (step_follow.c applies it to the
 * rate): a positive rate sets DIR high and makes the count go up.
 */
#include "hw_io.h"
#include "config_store.h"

#include <math.h>

#include "arm_default.h"
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "freertos/FreeRTOS.h"

static const char *TAG = "hw_stepper";

/* PUL and DIR GPIO of each connector M1..M6 (with the PCB-Central header
 * pin each goes to). Indexed by connector, not by joint. */
#define STEP_CONNECTORS 6
static const gpio_num_t PUL_PIN[STEP_CONNECTORS] = {
    GPIO_NUM_31, /* M1 PUL, header 4 */
    GPIO_NUM_29, /* M2 PUL, header 6 */
    GPIO_NUM_50, /* M3 PUL, header 9 */
    GPIO_NUM_5,  /* M4 PUL, header 11 */
    GPIO_NUM_7,  /* M5 PUL, header 17 */
    GPIO_NUM_2,  /* M6 PUL, header 15 */
};
static const gpio_num_t DIR_PIN[STEP_CONNECTORS] = {
    GPIO_NUM_30, /* M1 DIR, header 5 */
    GPIO_NUM_28, /* M2 DIR, header 7 */
    GPIO_NUM_49, /* M3 DIR, header 10 */
    GPIO_NUM_4,  /* M4 DIR, header 12 */
    GPIO_NUM_8,  /* M5 DIR, header 16 */
    GPIO_NUM_3,  /* M6 DIR, header 14 */
};

/* Common cathode (PUL-/DIR-/ENA- to GND): PUL rests low and the pulse is
 * high; a positive step sets DIR high. */
#define PUL_IDLE_LEVEL     0
#define DIR_POSITIVE_LEVEL 1

/* The timing. */
#define STEP_RES_HZ      1000000u /* timer resolution [Hz]: 1 tick = 1 us */
#define STEP_TICK_NS     1000
#define PULSE_TICKS      10u      /* PUL high 10 us */
#define MIN_CYCLE_TICKS  (PULSE_TICKS + 20u) /* shortest cycle [ticks] */
#define DIR_SETUP_TICKS  50u      /* DIR set this long before the next pulse */
#define CHUNK_TICKS      1000u    /* longest cycle [ticks] */
#define TIMERS_PER_GROUP 3        /* group = connector / 3 */

/* The highest rate [steps/s]: a 50 us period, 20 kHz. J4 at 20 rpm of the joint needs 14 320 steps/s. */
#define STEP_MAX_RATE 20000.0
/* Below this the rate is 0 (one step every 1000 s). */
#define STEP_MIN_RATE 1e-3
#define SINCE_CAP_NS  (1000LL * 1000 * 1000 * 1000)

typedef struct {
    portMUX_TYPE lock;
    /* The command (set_rate). */
    int64_t interval_ns;  /* 1e9 / |rate| */
    int8_t  sign;         /* +1, -1, 0 = no pulses */
    /* The ISR's state: the cycle now running. */
    int64_t  since_ns;    /* from the last pulse (its ideal time) to this cycle's start */
    uint32_t period;      /* this cycle's period, ticks */
    bool     pulse;       /* this cycle carries a pulse */
    int8_t   pulse_sign;  /* and its sign */
    int8_t   dir_sign;    /* the sign DIR encodes now (0 = not set yet) */
    int8_t   conn;        /* the connector (0-based M1..M6) */
    int32_t  count;       /* every pulse emitted, signed */
} step_chan_t;

static step_chan_t s_ch[ARM_JOINT_COUNT];            /* indexed by joint */
static mcpwm_timer_handle_t s_timer[ARM_JOINT_COUNT];
static mcpwm_oper_handle_t  s_oper[ARM_JOINT_COUNT];
static mcpwm_cmpr_handle_t  s_cmpr[ARM_JOINT_COUNT];
static mcpwm_gen_handle_t   s_gen[ARM_JOINT_COUNT];
static bool s_ready;

/* A cycle's period for a wait of ns: at most CHUNK_TICKS, never under
 * MIN_CYCLE_TICKS, and never leaving a last piece shorter than that. */
static inline uint32_t IRAM_ATTR cycle_ticks(int64_t ns)
{
    int64_t t = (ns + STEP_TICK_NS / 2) / STEP_TICK_NS;
    if (t <= (int64_t)CHUNK_TICKS) {
        return t < (int64_t)MIN_CYCLE_TICKS ? MIN_CYCLE_TICKS : (uint32_t)t;
    }
    if (t - (int64_t)CHUNK_TICKS < (int64_t)MIN_CYCLE_TICKS) {
        return (uint32_t)(t / 2);
    }
    return CHUNK_TICKS;
}

/* The end of each cycle's pulse slot (comparator): count the pulse the
 * cycle carried, decide the next cycle. */
static bool IRAM_ATTR on_cycle(mcpwm_cmpr_handle_t cmpr, const mcpwm_compare_event_data_t *ev, void *ctx)
{
    (void)cmpr;
    (void)ev;
    int j = (int)(intptr_t)ctx;
    step_chan_t *c = &s_ch[j];

    portENTER_CRITICAL_ISR(&c->lock);
    if (c->pulse) {
        c->count += c->pulse_sign;
    }
    /* Time from the last pulse to the next cycle's start. */
    int64_t since = c->since_ns + (int64_t)c->period * STEP_TICK_NS;
    if (since > SINCE_CAP_NS) {
        since = SINCE_CAP_NS;
    }
    bool pulse = false;
    uint32_t period;
    if (c->sign == 0) {
        period = CHUNK_TICKS;
    } else if (c->sign != c->dir_sign) {
        /* This cycle's pulse (if any) has ended: DIR may change now, and
         * the next cycle carries none, so DIR leads the next pulse by at
         * least DIR_SETUP_TICKS. */
        gpio_set_level(DIR_PIN[c->conn], c->sign > 0 ? DIR_POSITIVE_LEVEL : !DIR_POSITIVE_LEVEL);
        c->dir_sign = c->sign;
        period = DIR_SETUP_TICKS;
    } else {
        int64_t rem = c->interval_ns - since;
        if (rem <= STEP_TICK_NS / 2) {
            /* The pulse is due: the next cycle carries it. "since" becomes
             * how late it is against its ideal time (the rounding, carried
             * so the mean rate is exact); a larger lateness (a rate just
             * raised, a DIR setup) is dropped, never caught up. */
            pulse = true;
            since = -rem;
            if (since > STEP_TICK_NS / 2) {
                since = STEP_TICK_NS / 2;
            }
            period = cycle_ticks(c->interval_ns - since);
        } else {
            period = cycle_ticks(rem);
        }
    }
    c->since_ns = since;
    c->period = period;
    c->pulse = pulse;
    c->pulse_sign = c->sign;
    /* Both take effect for the next cycle: the period at the next TEZ
     * (update_period_on_empty); the force now, with the output already low
     * after this cycle's pulse (the generator is released and forced at this point). */
    mcpwm_timer_set_period(s_timer[j], period);
    mcpwm_generator_set_force_level(s_gen[j], pulse ? -1 : PUL_IDLE_LEVEL, true);
    portEXIT_CRITICAL_ISR(&c->lock);
    return false;
}

/* Sets up joint j's pins and its MCPWM timer, operator, comparator and
 * generator (PUL high at the timer's empty event, low at the comparator),
 * registers the ISR and starts the timer. Pulses only flow once a rate is
 * set. */
static esp_err_t init_channel(int j)
{
    /* The active configuration's drv_conn, read after config_store_boot. */
    int conn = config_store_drv_conn(j);
    ESP_RETURN_ON_FALSE(conn >= 0 && conn < STEP_CONNECTORS, ESP_ERR_INVALID_ARG, TAG,
                        "bad drv_conn");
    step_chan_t *c = &s_ch[j];
    portMUX_INITIALIZE(&c->lock);
    c->interval_ns = 0;
    c->sign = 0;
    c->since_ns = SINCE_CAP_NS;
    c->period = CHUNK_TICKS;
    c->pulse = false;
    c->pulse_sign = 0;
    c->dir_sign = 0;
    c->conn = (int8_t)conn;

    /* PUL and DIR low before anything drives them. */
    gpio_set_level(PUL_PIN[conn], PUL_IDLE_LEVEL);
    gpio_set_level(DIR_PIN[conn], 0);
    gpio_config_t o = {
        .pin_bit_mask = (1ULL << PUL_PIN[conn]) | (1ULL << DIR_PIN[conn]),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&o), TAG, "gpio");

    /* The MCPWM chain of this connector. */
    int group = conn / TIMERS_PER_GROUP;
    mcpwm_timer_config_t tc = {
        .group_id = group,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = STEP_RES_HZ,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
        .period_ticks = CHUNK_TICKS,
        .flags.update_period_on_empty = true,
    };
    ESP_RETURN_ON_ERROR(mcpwm_new_timer(&tc, &s_timer[j]), TAG, "timer");
    mcpwm_operator_config_t oc = { .group_id = group };
    ESP_RETURN_ON_ERROR(mcpwm_new_operator(&oc, &s_oper[j]), TAG, "operator");
    ESP_RETURN_ON_ERROR(mcpwm_operator_connect_timer(s_oper[j], s_timer[j]), TAG, "connect");
    mcpwm_comparator_config_t cc = { .flags.update_cmp_on_tez = true };
    ESP_RETURN_ON_ERROR(mcpwm_new_comparator(s_oper[j], &cc, &s_cmpr[j]), TAG, "comparator");
    ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(s_cmpr[j], PULSE_TICKS), TAG, "compare");
    mcpwm_generator_config_t gc = { .gen_gpio_num = PUL_PIN[conn] };
    ESP_RETURN_ON_ERROR(mcpwm_new_generator(s_oper[j], &gc, &s_gen[j]), TAG, "generator");
    ESP_RETURN_ON_ERROR(mcpwm_generator_set_force_level(s_gen[j], PUL_IDLE_LEVEL, true), TAG, "force");
    ESP_RETURN_ON_ERROR(mcpwm_generator_set_action_on_timer_event(s_gen[j],
        MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY,
                                     PUL_IDLE_LEVEL ? MCPWM_GEN_ACTION_LOW : MCPWM_GEN_ACTION_HIGH)),
        TAG, "tez action");
    ESP_RETURN_ON_ERROR(mcpwm_generator_set_action_on_compare_event(s_gen[j],
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, s_cmpr[j],
                                       PUL_IDLE_LEVEL ? MCPWM_GEN_ACTION_HIGH : MCPWM_GEN_ACTION_LOW)),
        TAG, "compare action");
    mcpwm_comparator_event_callbacks_t cb = { .on_reach = on_cycle };
    ESP_RETURN_ON_ERROR(mcpwm_comparator_register_event_callbacks(s_cmpr[j], &cb, (void *)(intptr_t)j),
                        TAG, "callback");
    ESP_RETURN_ON_ERROR(mcpwm_timer_enable(s_timer[j]), TAG, "enable");
    ESP_RETURN_ON_ERROR(mcpwm_timer_start_stop(s_timer[j], MCPWM_TIMER_START_NO_STOP), TAG, "start");
    return ESP_OK;
}

/* Brings up the six channels. Returns ESP_ERR_INVALID_STATE when already
 * up, or the first channel's error. */
esp_err_t hw_stepper_init(void)
{
    if (s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    for (int j = 0; j < ARM_JOINT_COUNT; ++j) {
        ESP_RETURN_ON_ERROR(init_channel(j), TAG, "joint %d", j + 1);
    }
    s_ready = true;
    return ESP_OK;
}

/* Sets joint's step rate [steps/s]. The sign is the direction; a rate
 * above STEP_MAX_RATE is clamped, one below STEP_MIN_RATE or not finite
 * is 0. Takes effect at the next cycle's decision (within ~1 ms). */
void hw_stepper_set_rate(int joint, double steps_per_s)
{
    if (!s_ready || joint < 0 || joint >= ARM_JOINT_COUNT) {
        return;
    }
    int8_t sign = 0;
    int64_t interval = 0;
    if (isfinite(steps_per_s)) {
        double a = fabs(steps_per_s);
        if (a > STEP_MAX_RATE) {
            a = STEP_MAX_RATE;
        }
        if (a >= STEP_MIN_RATE) {
            sign = steps_per_s > 0 ? 1 : -1;
            interval = llround(1e9 / a);
        }
    }
    step_chan_t *c = &s_ch[joint];
    portENTER_CRITICAL(&c->lock);
    c->sign = sign;
    c->interval_ns = interval;
    portEXIT_CRITICAL(&c->lock);
}

/* Signed count of the pulses emitted for joint [steps]; 0 for a bad joint. */
int32_t hw_stepper_count(int joint)
{
    if (!s_ready || joint < 0 || joint >= ARM_JOINT_COUNT) {
        return 0;
    }
    step_chan_t *c = &s_ch[joint];
    portENTER_CRITICAL(&c->lock);
    int32_t n = c->count;
    portEXIT_CRITICAL(&c->lock);
    return n;
}

/* Overwrites joint's pulse count [steps]. */
void hw_stepper_set_count(int joint, int32_t count)
{
    if (!s_ready || joint < 0 || joint >= ARM_JOINT_COUNT) {
        return;
    }
    step_chan_t *c = &s_ch[joint];
    portENTER_CRITICAL(&c->lock);
    c->count = count;
    portEXIT_CRITICAL(&c->lock);
}

/* NOT WIRED IN. Nothing calls this. It is meant to give callers the highest
 * step rate the generator can produce, steps/s (hw_stepper_set_rate clamps
 * to it). Missing: a caller that clamps its rates with it. */
double hw_stepper_max_rate(void)
{
    return STEP_MAX_RATE;
}
