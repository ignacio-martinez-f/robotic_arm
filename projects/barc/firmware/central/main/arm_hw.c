// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * arm_hw.c - the arm in the hw variant: the control task and the session's
 * side of it (arm_hw.h).
 *
 * WHAT IT IS
 *   The code that drives the arm. A control task, woken every PLAYER_TICK_US
 *   (2 ms) by a timer on core 1, plays the player's trajectory into the six
 *   steppers, keeps the stops, talks CAN with the joint node and sends the
 *   central's heartbeat. A small store task writes to flash the encoder
 *   count of each joint whose encoder is on the motor (J4 and J6 by default). This file is the main file of both tasks.
 *
 * WHY IT EXISTS
 *   Safety does not wait for a micro-ROS session. The STOP button, the host's
 *   and the bus's silences, the emergency brake, the following monitor and
 *   the drivers' enables run here whether a session is up or not. The session
 *   (uros.c, uros_v2.c) only hands orders in and reports what this file says.
 *
 * WHAT IT RECEIVES
 *   - CAN frames from the node (ids and layouts in common/can_protocol.h, not
 *     restated): NODE_STATUS, ANGLES_A and ANGLES_B, TILT, EVENT and
 *     TOOL_STATUS. DIAG and the rest are drained and dropped.
 *   - The session's orders, through the functions of arm_hw.h: the drivers
 *     (arm_hw_order_drives), the host's heartbeat and Estop release, a zero
 *     (arm_hw_zero), the tool's configuration and outputs, a calibration test
 *     (arm_hw_cal). The STOP button comes in through hw_stop_button.
 *
 * WHAT IT SENDS
 *   - CAN: CENTRAL_HEARTBEAT every HEARTBEAT_MS, TOOL_PORT_A and TOOL_PORT_B
 *     with TOOL_CONFIG_COMMIT, TOOL_OUTPUTS with TOOL_OUTPUTS_COMMIT, and
 *     CMD_ZERO. The tool frames are sent again when the node says one was
 *     lost and when the link comes back.
 *   - Step rates to hw_stepper, and the enables to the 74HC595 (hw_enables).
 *   - Lines for BARC's log (tell, read with arm_hw_next_line): the STOP
 *     button, the CAN link, the silences, a joint that does not follow, the
 *     brake's end and the node's events in words (node_words.c).
 *   - Calibration lines (cal_put, read with arm_hw_next_cal_line): the test's
 *     header, its configuration, one sample per encoder reading and its end.
 *
 * THE TICK (control_tick, every PLAYER_TICK_US)
 *   1. The player's clock, and the STOP button into the player's latch.
 *   2. The bus: the CAN frames that arrived, the link with the node, the
 *      node's protocol version, the step counts read back.
 *   3. The silences and the following: a following fault forgotten after the
 *      Estop release, counts resynchronised after a zero, the host silent
 *      with a driver on (STOP_HOST_SILENT), the link down with a driver on
 *      (STOP_CAN_SILENT), and the following monitor (STOP_FOLLOWING).
 *   4. The steps: the mode follows the stop and the arming (HOLD, FOLLOW,
 *      BRAKING, CAL), a calibration test is started or ended, and the
 *      rates of the mode are applied. On a stop the emergency brake takes
 *      each joint to rest on its own at its full deceleration; once all are
 *      still, a cutting stop (button or host Estop) disables every driver
 *      but J2, J3 and J5 (drives_on_stop). A silent stop cuts nothing.
 *   5. The enables as drives.c says, the heartbeat, the zero timeout, and
 *      the encoder counts of the motor-side joints to the store task when
 *      the arm is still.
 *
 * WHAT IT DOES NOT DO
 *   - It does not plan: the player (player.c) turns the host's trajectory into
 *     positions; this file only follows them.
 *   - It does not decide whether a zero is wanted: BARC does. The board
 *     refuses only what it cannot do (moving, link down, encoder not read).
 *   - It does not speak micro-ROS or the console; uros.c and console.c do,
 *     through arm_hw.h.
 *   - It does not read the encoders: the node does and sends the angles.
 *
 * WHY ONE FILE
 *   Every block below (log lines, CAN out, CAN in, judgements, the tick,
 *   the calibration, the session's side) reads and writes the one
 *   file-static struct A under s_lock, plus s_cfg and ON_MOTOR. Splitting the
 *   file would turn A into a global shared through a header. The rules that
 *   do not need A already live in their own host-tested files (arm_checks,
 *   following, step_follow, closed_loop, cal_profile, joint_unwrap,
 *   central_link, node_words, drives). The file is kept whole above 600
 *   lines for that reason.
 */
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "arm_checks.h"
#include "arm_default.h"
#include "arm_hw.h"
#include "cal_profile.h"
#include "central_link.h"
#include "closed_loop.h"
#include "config_store.h"
#include "following.h"
#include "hw_io.h"
#include "joint_unwrap.h"
#include "node_words.h"
#include "player.h"
#include "step_follow.h"

#define TAG "arm"

#define JOINTS            CONTRACT_JOINT_COUNT
#define TICK_S            ((double)PLAYER_TICK_US / 1e6)
#define CONTROL_STACK     6144
#define CONTROL_PRIO      (configMAX_PRIORITIES - 2)
#define CONTROL_CORE      1
#define HEARTBEAT_MS      100      /* 10 Hz, can_protocol.h */
#define ANGLES_STALE_MS   200      /* no angles this long: the encoders do not read */
#define TILT_STALE_MS     1000
#define ZERO_TIMEOUT_MS   1000     /* the node did not answer a zero */
#define SAVE_DRIFT        1024     /* J4's count saved once it moved a quarter turn from the
                                      last saved: the restore takes the nearest within half */
#define LINES             8
#define LINE_LEN          96
#define CAL_LINES         32       /* the calibration's samples waiting for the console */
#define PID_DT_MAX_S      0.1      /* a reading after a longer gap: as if this late */
#define CAL_WAIT_MAX_MS   300000   /* a test waiting for a measurement gives up */

static int ON_MOTOR[JOINTS];         /* the boot configuration's encoder_on_motor (J4 and J6:
                                        their turns are counted and saved) */

/* The active configuration as the control task runs it, and the
 * generation it was taken at (config_store.h). */
static arm_config_t s_cfg;
static uint32_t s_cfg_generation;

typedef enum {
    MODE_HOLD,        /* rates 0: disarmed, or armed waiting for a trajectory */
    MODE_FOLLOW,      /* following the player */
    MODE_BRAKING,     /* a stop: each joint to 0 at its full deceleration */
    MODE_CAL,         /* a calibration test moves one joint (cal_profile.h) */
} arm_mode_t;

/* Everything the session and the control task share, under s_lock. The
 * control task also uses it without the lock for what only it touches. */
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
#define LOCK()   taskENTER_CRITICAL(&s_lock)
#define UNLOCK() taskEXIT_CRITICAL(&s_lock)

static struct {
    arm_mode_t mode;
    uint32_t follow_from_id;     /* a trajectory with another id begins the following */
    bool     cut_pending;        /* a cutting stop: cut once the brake is done */
    uint8_t  last_stop;
    uint8_t  last_ordered;
    bool     button;
    double   velocity[JOINTS];   /* rad/s, as the steps run */
    double   target[JOINTS];     /* rad: the setpoint followed (FOLLOW, CAL) */
    double   corr[JOINTS];       /* rad/s: the PID's correction, held between readings */
    bool     new_angles;         /* a reading arrived since the last tick */
    uint32_t last_pid_ms;

    /* the calibration test */
    cal_profile_t cal;
    int      cal_joint;          /* 0-based */
    uint32_t cal_seq, cal_t0_ms;
    const char *cal_end;         /* why it ended, said when the mode leaves CAL */
    bool     cal_request, cal_stop_request, cal_next_request;
    int      cal_announced;      /* the last wait said to the operator */
    uint32_t cal_wait_ms;        /* when it began */
    cal_params_t cal_params;
    int      cal_req_joint;
    uint32_t cal_req_seq;
    struct {
        uint32_t seq;
        char     text[LINE_LEN];
    } cal_line[CAL_LINES];
    unsigned cal_head, cal_tail;
    uint32_t cal_dropped;        /* samples lost to a full queue, this test */
    bool     cal_plain;          /* the tested joint open loop, no backlash offset */
    int32_t  count[JOINTS];

    /* CAN */
    uint32_t last_angles_ms;
    uint32_t last_tilt_ms;
    can_tilt_t tilt;
    uint32_t next_hb_ms;
    uint8_t  hb_seq;
    bool     link_was_up;
    uint16_t told_other_version;

    /* zero */
    uint32_t zero_seq;           /* the ZeroJoint's */
    uint8_t  zero_joint;
    uint8_t  zero_result;
    bool     zero_pending;
    uint32_t zero_sent_ms;
    uint32_t zero_changes;
    uint8_t  zero_can_seq;
    uint8_t  zero_resync;        /* joints zeroed: counts to the encoders when they read again */

    /* tool */
    bool     config_known;
    uint32_t config_seq;
    can_tool_port_t ports[CAN_TOOL_PORTS];
    uint16_t present;
    bool     outputs_known;
    uint32_t outputs_seq;
    uint16_t outputs_mask;
    uint16_t outputs[CAN_TOOL_PORTS];
    can_tool_status_t tool;
    bool     tool_known;
    uint8_t  tool_parts;         /* parts of the set being received */
    uint8_t  tool_set_seq;
    can_tool_status_t tool_rx;

    /* faults */
    int      following_joint;
    bool     following_forget;   /* the stop was released: forget following_joint (next tick) */
    int32_t  saved[JOINTS];      /* the counts in flash */
    bool     have_saved[JOINTS];

    /* lines for BARC's log */
    char     line[LINES][LINE_LEN];
    unsigned line_head, line_tail;
} A;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* ── Lines for the log ───────────────────────────────────────────────────── */

/* Puts one line in the log and in the queue BARC's event log drains. Called
 * from any task; the oldest line goes when the queue is full. */
static void tell(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void tell(const char *fmt, ...)
{
    char text[LINE_LEN];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof text, fmt, ap);
    va_end(ap);
    ESP_LOGI(TAG, "%s", text);
    LOCK();
    memcpy(A.line[A.line_head % LINES], text, LINE_LEN);
    A.line_head++;
    if (A.line_head - A.line_tail > LINES) {
        A.line_tail = A.line_head - LINES;      /* the oldest goes */
    }
    UNLOCK();
}

/* Pops the oldest line of the log queue into `out` (`size` bytes); false when
 * the queue is empty. Called by the session. */
bool arm_hw_next_line(char *out, size_t size)
{
    bool got = false;
    LOCK();
    if (A.line_tail != A.line_head) {
        strlcpy(out, A.line[A.line_tail % LINES], size);
        A.line_tail++;
        got = true;
    }
    UNLOCK();
    return got;
}

/* ── CAN out ─────────────────────────────────────────────────────────────── */

/* Sends the central's heartbeat (CENTRAL_HEARTBEAT) with the protocol version,
 * the flags for armed, stop and moving, and a rolling sequence. Called by the
 * control tick every HEARTBEAT_MS. */
static void send_heartbeat(bool armed, bool stop, bool moving)
{
    can_heartbeat_t hb = {
        .version = CAN_PROTOCOL_VERSION,
        .flags = central_link_hb_flags(armed, stop, moving),
        .seq = A.hb_seq++,
    };
    uint8_t d[8];
    const uint8_t n = can_pack_heartbeat(&hb, d);
    hw_can_send(CAN_ID_CENTRAL_HEARTBEAT, d, n);
}

/* Sends the tool's port configuration (TOOL_PORT_A/B for each port in the
 * `present` mask, then TOOL_CONFIG_COMMIT with `seq`). Called with the tool's
 * copy current; not under the lock (it sends). */
static void send_tool_config(uint32_t seq, const can_tool_port_t *ports, uint16_t present)
{
    uint8_t d[8];
    for (uint8_t p = 0; p < CAN_TOOL_PORTS; p++) {
        if (!(present & (1u << p))) {
            continue;
        }
        hw_can_send(CAN_ID_TOOL_PORT_A, d, can_pack_tool_port_a(p, &ports[p], d));
        hw_can_send(CAN_ID_TOOL_PORT_B, d, can_pack_tool_port_b(p, &ports[p], d));
    }
    hw_can_send(CAN_ID_TOOL_CONFIG_COMMIT, d, can_pack_seq_mask(seq, present, d));
}

/* Sends the tool's output values (TOOL_OUTPUTS, three ports a frame, then
 * TOOL_OUTPUTS_COMMIT with `seq` and the `mask` of ports ordered). */
static void send_tool_outputs(uint32_t seq, uint16_t mask, const uint16_t *value)
{
    uint8_t d[8];
    for (uint8_t first = 0; first < CAN_TOOL_PORTS; first += 3) {
        hw_can_send(CAN_ID_TOOL_OUTPUTS, d,
                    can_pack_tool_outputs((uint8_t)seq, first, &value[first], d));
    }
    hw_can_send(CAN_ID_TOOL_OUTPUTS_COMMIT, d, can_pack_seq_mask(seq, mask, d));
}

/* Sends the last tool configuration again, if the session gave one. Called
 * when the node says it lost a frame and when the link comes back. */
static void resend_tool_config(void)
{
    can_tool_port_t ports[CAN_TOOL_PORTS];
    uint32_t seq;
    uint16_t present;
    LOCK();
    const bool known = A.config_known;
    memcpy(ports, A.ports, sizeof ports);
    seq = A.config_seq;
    present = A.present;
    UNLOCK();
    if (known) {
        send_tool_config(seq, ports, present);
    }
}

/* Sends the last tool outputs again, if the session gave any. Called when the
 * node says it lost a frame. */
static void resend_tool_outputs(void)
{
    uint16_t value[CAN_TOOL_PORTS];
    uint32_t seq;
    uint16_t mask;
    LOCK();
    const bool known = A.outputs_known;
    memcpy(value, A.outputs, sizeof value);
    seq = A.outputs_seq;
    mask = A.outputs_mask;
    UNLOCK();
    if (known) {
        send_tool_outputs(seq, mask, value);
    }
}

/* ── CAN in ──────────────────────────────────────────────────────────────── */

/* Maps the node's refusal reason (CAN_ZREF_*) to the contract's ZeroJoint
 * result. */
static uint8_t zero_result_of(uint8_t zref)
{
    switch (zref) {
    case CAN_ZREF_ARMED:   return CONTRACT_ZERO_REFUSED_ARMED;
    case CAN_ZREF_MOVING:  return CONTRACT_ZERO_REFUSED_ARMED;   /* "moving" */
    case CAN_ZREF_ENCODER: return CONTRACT_ZERO_REFUSED_ENCODER;
    case CAN_ZREF_JOINT:   return CONTRACT_ZERO_REFUSED_JOINT;
    default:               return CONTRACT_ZERO_REFUSED_CAN;
    }
}

/* Handles one EVENT frame of the node: puts it in the log in words, restarts
 * the turn count of a joint that was zeroed, closes a pending ZeroJoint with
 * its result, and sends the tool frames again when the node says it lost
 * some. Called by can_drain. */
static void on_event(const can_event_t *e)
{
    char text[LINE_LEN];
    node_words(e, text, sizeof text);
    tell("%s", text);
    if (e->code == CAN_EV_ZERO_DONE && e->joint >= 1 && e->joint <= JOINTS) {
        /* Counting starts again from the new zero, J4's turns too. */
        unwrap_zeroed(e->joint - 1);
        LOCK();
        A.zero_resync |= (uint8_t)(1u << (e->joint - 1));
        UNLOCK();
    }
    LOCK();
    if (A.zero_pending && (e->code == CAN_EV_ZERO_DONE || e->code == CAN_EV_ZERO_REFUSED) &&
        e->joint == A.zero_joint && e->seq == A.zero_can_seq) {
        A.zero_result = e->code == CAN_EV_ZERO_DONE ? CONTRACT_ZERO_DONE : zero_result_of(e->arg);
        A.zero_pending = false;
        A.zero_changes++;
    }
    UNLOCK();
    if (e->code == CAN_EV_TOOL_REFUSED) {
        if (e->arg == CAN_TREF_CONFIG_INCOMPLETE) {
            resend_tool_config();
        } else if (e->arg == CAN_TREF_OUTPUTS_INCOMPLETE) {
            resend_tool_outputs();
        }
    }
}

/* Collects one part of the node's TOOL_STATUS into a staging copy and
 * publishes the whole set once every part of the same sequence has arrived.
 * Called by can_drain. */
static void on_tool_status(const uint8_t *d, uint8_t len)
{
    uint8_t seq;
    const int part = can_unpack_tool_status(d, len, &seq, &A.tool_rx);
    if (part < 0) {
        return;
    }
    if (seq != A.tool_set_seq) {
        A.tool_set_seq = seq;
        A.tool_parts = 0;
    }
    A.tool_parts |= (uint8_t)(1u << part);
    if (A.tool_parts == (1u << CAN_TOOL_STATUS_PARTS) - 1u) {
        LOCK();
        A.tool = A.tool_rx;
        A.tool_known = true;
        UNLOCK();
        A.tool_parts = 0;
    }
}

/* Empties the CAN receive queue without waiting and hands each frame to its
 * handler: the link's status, the angles into the unwrapper, the tilt, the
 * events and the tool's status. `t` is the tick's time [ms]. Called by the
 * control tick, step 2. */
static void can_drain(uint32_t t)
{
    uint16_t id;
    uint8_t d[8], len;
    while (hw_can_receive(&id, d, &len, 0)) {
        switch (id) {
        case CAN_ID_NODE_STATUS: {
            can_node_status_t s;
            if (can_unpack_node_status(d, len, &s)) {
                central_link_status(&s, t);
            }
            break;
        }
        case CAN_ID_ANGLES_A:
        case CAN_ID_ANGLES_B: {
            can_angles_t a;
            if (!can_unpack_angles(d, len, &a)) {
                break;
            }
            const int first = id == CAN_ID_ANGLES_A ? 0 : 3;
            for (int k = 0; k < 3; k++) {
                unwrap_update(first + k, a.angle[k], (a.valid >> k) & 1u);
            }
            A.last_angles_ms = t;
            if (id == CAN_ID_ANGLES_B) {
                A.new_angles = true;            /* A and B of one pass are in */
            }
            break;
        }
        case CAN_ID_TILT:
            if (can_unpack_tilt(d, len, &A.tilt)) {
                A.last_tilt_ms = t;
            }
            break;
        case CAN_ID_EVENT: {
            can_event_t e;
            if (can_unpack_event(d, len, &e)) {
                on_event(&e);
            }
            break;
        }
        case CAN_ID_TOOL_STATUS:
            on_tool_status(d, len);
            break;
        default:
            break;                              /* DIAG and the rest: not yet */
        }
    }
}

/* ── Judgements ──────────────────────────────────────────────────────────── */

static bool angles_fresh(uint32_t t)
{
    return central_link_up() && t - A.last_angles_ms < ANGLES_STALE_MS;
}

static uint8_t encoders_valid(uint32_t t)
{
    return angles_fresh(t) ? unwrap_valid_mask() : 0;
}

static bool tilt_known(uint32_t t)
{
    return central_link_up() && t - A.last_tilt_ms < TILT_STALE_MS && (A.tilt.flags & 0x01u);
}

/* Takes the active configuration into the modules that hold a copy of it. A
 * new configuration can only be saved disarmed and still, so the tick takes
 * it at its start, when the stored generation differs. */
static void take_config(void)
{
    config_store_active(&s_cfg);
    step_follow_init(&s_cfg);
    unwrap_configure(&s_cfg);
    following_configure(&s_cfg);
    closed_loop_configure(&s_cfg);
    player_set_brake_accel(s_cfg.stop_accel);
}

/* The larger of the roll and the pitch of the last TILT frame, in degrees. */
static double tilt_deg(void)
{
    const double r = fabs(A.tilt.roll_cdeg / 100.0), p = fabs(A.tilt.pitch_cdeg / 100.0);
    return r > p ? r : p;
}

/* The arming checklist as of `t` [ms]: gathers the link, the node's version,
 * the encoders, the drivers, the tilt, the configuration and the stop latch,
 * and returns the mask of the checks that fail (0 when all pass, see
 * arm_checks.h). */
static uint32_t checks_now(uint32_t t)
{
    const arm_checks_in_t in = {
        .link_up = central_link_up(),
        .node_compatible = central_link_accepts_node(),
        .encoders_valid = encoders_valid(t),
        .drivers_as_ordered = hw_enables_ok() && hw_enables_applied() == drives_actual(),
        .tilt_known = tilt_known(t),
        .tilt_deg = tilt_deg(),
        .tilt_warn_deg = s_cfg.tilt_warn_deg,
        .config_valid = !config_store_faulty(),
        .stop_latched = player_stop() != CONTRACT_STOP_NONE,
    };
    return arm_checks(&in);
}

/* Joint `j` (0-based) as its encoder reads it, in radians. */
static double measured(int j)
{
    return unwrap_joint_rad(j);
}

/* ── The control task ────────────────────────────────────────────────────── */

static TaskHandle_t s_task;
bool arm_hw_moving(void);
static QueueHandle_t s_store_queue;

typedef struct {
    int     joint;
    int32_t count;
} store_item_t;

/* Flash writes can take tens of ms: never in the control task. */
static void store_task(void *arg)
{
    (void)arg;
    store_item_t it;
    for (;;) {
        if (xQueueReceive(s_store_queue, &it, portMAX_DELAY) == pdTRUE) {
            hw_store_save_count(it.joint, it.count);
        }
    }
}

/* Timer callback: wakes the control task. Runs every PLAYER_TICK_US. */
static void wake(void *arg)
{
    (void)arg;
    xTaskNotifyGive(s_task);
}

/* Sets every joint's step count to where its encoder says the joint is, and
 * clears what depends on the old count (the follower, the following monitor,
 * the backlash, the PID, the setpoint). Nothing moves: the arming and a zero
 * at rest use it so that the steps and the encoders agree. */
static void sync_counts_to_encoders(void)
{
    for (int j = 0; j < JOINTS; j++) {
        const int32_t c = step_follow_count_of(j, measured(j));
        hw_stepper_set_count(j, c);
        A.count[j] = c;
    }
    step_follow_still();
    following_reset();
    backlash_reset();
    for (int j = 0; j < JOINTS; j++) {
        A.target[j] = step_follow_rad_of(j, A.count[j]);
        A.corr[j] = 0.0;
        pid_reset(j);
    }
}

/* Gives each joint's stepper its step rate [steps/s] and records the joint
 * velocity [rad/s] it makes. */
static void apply_rates(const double rate[JOINTS])
{
    for (int j = 0; j < JOINTS; j++) {
        hw_stepper_set_rate(j, rate[j]);
        A.velocity[j] = rate[j] / step_follow_steps_per_rad(j);
    }
}

/* Holds every joint: rates zero and the follower still. */
static void hold(void)
{
    const double zero[JOINTS] = {0};
    step_follow_still();
    apply_rates(zero);
}

/* One line of the calibration's stream (the console that asked drains it).
 * A sample finds the queue full and is lost (counted, said at the end); the
 * header and the end are never lost: they keep CAL_RESERVED slots. */
#define CAL_RESERVED 3
static void cal_put(bool sample, uint32_t seq, const char *fmt, ...)
    __attribute__((format(printf, 3, 4)));
static void cal_put(bool sample, uint32_t seq, const char *fmt, ...)
{
    char text[LINE_LEN];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof text, fmt, ap);
    va_end(ap);
    LOCK();
    const unsigned used = A.cal_head - A.cal_tail;
    if (used < (sample ? CAL_LINES - CAL_RESERVED : CAL_LINES)) {
        A.cal_line[A.cal_head % CAL_LINES].seq = seq;
        memcpy(A.cal_line[A.cal_head % CAL_LINES].text, text, LINE_LEN);
        A.cal_head++;
    } else if (sample) {
        A.cal_dropped++;
    } else {
        /* An end with the queue full: it replaces the newest sample. */
        A.cal_line[(A.cal_head - 1) % CAL_LINES].seq = seq;
        memcpy(A.cal_line[(A.cal_head - 1) % CAL_LINES].text, text, LINE_LEN);
        A.cal_dropped++;
    }
    UNLOCK();
}
#define cal_say(seq, ...) cal_put(false, (seq), __VA_ARGS__)

/* Radians to degrees. */
static double deg(double rad)
{
    return rad * 180.0 / M_PI;
}

/* FOLLOW and CAL: the setpoints into steps, with the backlash and, on the
 * joints closed and reading with their zero, the PID. */
static void follow_targets(uint32_t t, double rate[JOINTS])
{
    const bool reading = A.new_angles;
    A.new_angles = false;
    double dt = (t - A.last_pid_ms) / 1000.0;
    if (reading) {
        A.last_pid_ms = t;
        dt = dt > PID_DT_MAX_S ? PID_DT_MAX_S : dt;
    }
    const uint8_t valid = encoders_valid(t);
    const bool zeroed = (central_link_node()->flags & CAN_NS_ZEROS_SAVED) != 0;
    double aim[JOINTS];
    for (int j = 0; j < JOINTS; j++) {
        /* The reduction and backlash tests measure the joint as the steps
         * move it: no PID, no offset on the joint under test. */
        const bool plain = A.mode == MODE_CAL && A.cal_plain && j == A.cal_joint;
        const bool closed = !plain && pid_enabled(j) && ((valid >> j) & 1u) && zeroed;
        const double lead = plain ? 0.0 : backlash_offset(j, A.target[j]);
        if (!closed) {
            if (A.corr[j] != 0.0) {
                pid_reset(j);
            }
            A.corr[j] = 0.0;
        } else if (reading) {
            /* Against where the steps put the joint, not the setpoint: the
             * steps' own lag behind a moving setpoint is not an error
             * (closed_loop.h). */
            const double ref = pid_reference(step_follow_rad_of(j, A.count[j]),
                                             step_follow_shift_rad(j), lead);
            A.corr[j] = pid_update(j, ref, measured(j), dt);
        }
        aim[j] = A.target[j] + lead;
    }
    step_follow_tick_corrected(A.count, aim, A.corr, TICK_S, rate);
    if (A.mode == MODE_CAL && reading) {
        const int j = A.cal_joint;
        cal_put(true, A.cal_seq, "cal %lu %.4f %.4f %.4f", (unsigned long)(t - A.cal_t0_ms),
                deg(A.target[j]), deg(measured(j)), deg(step_follow_rad_of(j, A.count[j])));
    }
}

/* Following starts (a calibration test, or the host's trajectory after HOLD)
 * with every joint where it is: the setpoint of a joint in closed loop is
 * what its encoder reads, of the rest where its steps stand (the joint
 * `open`, under a plain test, counts as open), and each shift is what the
 * steps are off from that setpoint, so neither the steps nor the PID move
 * anything. Taking the steps' count as the setpoint with the shift zeroed
 * would move every joint in closed loop by what its steps are off from its
 * encoder: J2, J3 and J5 would rise by their pull against gravity until a
 * limit stopped the arm. */
static void keep_joints_in_place(int open)
{
    step_follow_still();
    backlash_reset();
    const uint8_t valid = encoders_valid(now_ms());
    const bool zeroed = (central_link_node()->flags & CAN_NS_ZEROS_SAVED) != 0;
    for (int k = 0; k < JOINTS; k++) {
        const bool closed = k != open && pid_enabled(k) && ((valid >> k) & 1u) && zeroed;
        A.target[k] = closed ? measured(k) : step_follow_rad_of(k, A.count[k]);
        step_follow_shift_to(k, A.count[k], A.target[k]);
        A.corr[k] = 0.0;
        pid_reset(k);
    }
}

/* A test asked for and still possible: it starts from where the joints are. */
static void cal_begin(uint32_t t)
{
    const int j = A.cal_req_joint;
    const bool plain = A.cal_params.kind == CAL_REDUCTION || A.cal_params.kind == CAL_BACKLASH;
    keep_joints_in_place(plain ? j : -1);
    char why[LINE_LEN];
    if (!cal_profile_start(&A.cal, &A.cal_params, A.target[j], s_cfg.max_vel[j],
                           s_cfg.max_accel[j], why, sizeof why)) {
        cal_say(A.cal_req_seq, "cal aborted: %s", why);
        return;
    }
    A.cal_joint = j;
    A.cal_seq = A.cal_req_seq;
    A.cal_dropped = 0;
    A.cal_announced = 0;
    A.cal_plain = plain;
    A.cal_t0_ms = t;
    A.cal_end = NULL;
    A.mode = MODE_CAL;
    const cal_params_t *q = &A.cal_params;
    cal_say(A.cal_seq, "cal start %s j=%d amp=%g reps=%d f0=%g f1=%g s=%g%s%s",
            cal_kind_name(q->kind), j + 1, q->amp_deg, q->reps, q->f0, q->f1, q->seconds,
            q->wait ? " outside=1" : "", ON_MOTOR[j] ? " enc=motor" : "");
    /* What is in effect for this test (plain: open loop, no compensation). */
    cal_say(A.cal_seq, "cal config red=%.6g closed=%d kp=%.4g ki=%.4g kd=%.4g bu=%.4g bd=%.4g",
            s_cfg.reduction[j], plain ? 0 : (int)s_cfg.closed_loop[j], s_cfg.pid_kp[j],
            s_cfg.pid_ki[j], s_cfg.pid_kd[j], plain ? 0.0 : s_cfg.backlash_up_deg[j],
            plain ? 0.0 : s_cfg.backlash_down_deg[j]);
    tell("calibration: %s test on J%d (%.0f s)", cal_kind_name(q->kind), j + 1,
         cal_profile_duration(&A.cal));
    if (q->kind == CAL_REDUCTION && ON_MOTOR[j]) {
        tell("calibration: J%d's encoder is on the motor: the test checks the steps "
             "against the motor, not the gearbox", j + 1);
    }
}

/* One pass of the control task, in the five steps the header lists. Called by
 * control_task every PLAYER_TICK_US; it must not block. */
static void control_tick(void)
{
    const uint32_t t = now_ms();
    const int64_t t_us = esp_timer_get_time();

    if (config_store_generation() != s_cfg_generation) {
        s_cfg_generation = config_store_generation();
        take_config();
    }

    /* 1. The player's clock, and the button into its latch. */
    player_tick();
    const bool pressed = hw_stop_button_pressed();
    if (pressed != A.button) {
        A.button = pressed;
        player_set_estop(pressed);
        tell("STOP button %s", pressed ? "pressed" : "released");
    }

    /* 2. The bus. */
    can_drain(t);
    hw_can_service();
    const central_link_change_t lc = central_link_step(t);
    if (lc == CENTRAL_LINK_WENT_UP) {
        tell("CAN link with the node up");
        resend_tool_config();                   /* the node may have restarted */
    } else if (lc == CENTRAL_LINK_WENT_DOWN) {
        tell("CAN link with the node lost");
    }
    const uint16_t other = central_link_other_version();
    if (other != A.told_other_version) {
        A.told_other_version = other;
        if (other) {
            tell("the node speaks CAN protocol %u, the central %u: not accepted", other,
                 (unsigned)CAN_PROTOCOL_VERSION);
        }
    }
    for (int j = 0; j < JOINTS; j++) {
        A.count[j] = hw_stepper_count(j);
    }

    /* 3. The silences and the following. */
    /* Releasing the stop forgets the joint, so the alarm clears and the arm
     * says just where it is. Forgetting it also
     * takes every count to its encoder, as the arming does: the joints still
     * holding (J2, J3) keep where they are, and their order becomes where
     * they are, so the stale gap of the stopped move does not trip again.
     * Only at rest: while braking it waits for the next tick. */
    LOCK();
    bool forget = A.following_forget;
    UNLOCK();
    if (forget && (A.mode == MODE_BRAKING || A.mode == MODE_FOLLOW || A.mode == MODE_CAL)) {
        forget = false;                         /* not yet: still moving */
    } else if (forget) {
        LOCK();
        A.following_forget = false;
        UNLOCK();
    }
    if (forget) {
        if (A.following_joint) {
            tell("J%d's following fault forgotten: the stop was released", A.following_joint);
        }
        sync_counts_to_encoders();
        A.following_joint = 0;
    }
    /* A zero set at rest (BARC allows it armed): the joint's reading jumps to the new zero, so the counts go to the
     * encoders again -- as the arming does, nothing moves -- once every
     * zeroed joint reads again. Without it the jump would trip the following
     * monitor, and the next trajectory, starting from the new reading, would
     * move the joint by the whole jump. */
    LOCK();
    const uint8_t resync = A.zero_resync;
    UNLOCK();
    if (resync && !arm_hw_moving() && (unwrap_valid_mask() & resync) == resync) {
        LOCK();
        A.zero_resync &= (uint8_t)~resync;
        UNLOCK();
        sync_counts_to_encoders();
    }
    LOCK();
    const bool host_silent = drives_host_silent(t_us);
    const uint8_t actual = drives_actual();
    const uint8_t ordered = drives_ordered();
    UNLOCK();
    uint8_t stop = player_stop();
    if (host_silent != ((stop & CONTRACT_STOP_HOST_SILENT) != 0)) {
        player_set_stop_source(CONTRACT_STOP_HOST_SILENT, host_silent);
        tell(host_silent ? "host silent for 3 s: silent stop" : "host heard again");
    }
    const bool can_silent = !central_link_up() && actual != 0;
    if (can_silent != ((stop & CONTRACT_STOP_CAN_SILENT) != 0)) {
        player_set_stop_source(CONTRACT_STOP_CAN_SILENT, can_silent);
        tell(can_silent ? "CAN bus silent with a driver on: silent stop" : "CAN link back");
    }
    if (ordered == CONTRACT_DRIVES_ALL && A.mode != MODE_BRAKING) {
        const can_node_status_t *ns = central_link_node();
        const uint8_t zeroed = (ns->flags & CAN_NS_ZEROS_SAVED) ? CONTRACT_DRIVES_ALL : 0;
        double ord[JOINTS], meas[JOINTS];
        for (int j = 0; j < JOINTS; j++) {
            ord[j] = (A.mode == MODE_FOLLOW || A.mode == MODE_CAL)
                     ? A.target[j] : step_follow_rad_of(j, A.count[j]);
            meas[j] = measured(j);
        }
        const int tripped = following_tick(ord, meas, (uint8_t)(actual & encoders_valid(t) & zeroed), t);
        if (tripped) {
            A.following_joint = tripped;
            player_set_stop_source(CONTRACT_STOP_FOLLOWING, true);
            tell("J%d does not follow its order (%.1f deg apart): silent stop", tripped,
                 fabs(following_error(tripped - 1)) * 180.0 / M_PI);
        }
    }
    stop = player_stop();

    /* 4. The steps. */
    const uint8_t cutting = CONTRACT_STOP_BUTTON | CONTRACT_STOP_HOST;
    if ((stop & cutting) && !(A.last_stop & cutting)) {
        A.cut_pending = true;
    }
    if (stop != CONTRACT_STOP_NONE && A.last_stop == CONTRACT_STOP_NONE) {
        A.mode = MODE_BRAKING;
    }
    if (stop != CONTRACT_STOP_NONE && A.mode != MODE_BRAKING && A.cut_pending) {
        A.mode = MODE_BRAKING;                  /* a cutting source joined a silent stop */
    }
    A.last_stop = stop;

    if (ordered == CONTRACT_DRIVES_ALL && A.last_ordered != CONTRACT_DRIVES_ALL) {
        /* Armed: the counts where the encoders say, held until a trajectory. */
        sync_counts_to_encoders();
        player_status_t st;
        player_status(&st);
        A.follow_from_id = st.trajectory_id;
        A.following_joint = 0;
        A.mode = MODE_HOLD;
    } else if (ordered != CONTRACT_DRIVES_ALL && (A.mode == MODE_FOLLOW || A.mode == MODE_CAL)) {
        if (A.mode == MODE_CAL) {
            A.cal_end = "cal aborted: disarmed";
        }
        A.mode = MODE_HOLD;
    }
    A.last_ordered = ordered;

    /* The calibration test: asked for, stopped, or overtaken. */
    LOCK();
    const bool cal_request = A.cal_request, cal_stop = A.cal_stop_request;
    const bool cal_next = A.cal_next_request;
    A.cal_request = A.cal_stop_request = A.cal_next_request = false;
    UNLOCK();
    {
        player_status_t st;
        player_status(&st);
        const bool playing = st.state == CONTRACT_STATE_PLAYING || st.state == CONTRACT_STATE_STOPPING;
        if (A.mode == MODE_CAL) {
            if (cal_stop) {
                A.cal_end = "cal aborted: stopped from the console";
                A.mode = MODE_HOLD;
            } else if (playing) {
                A.cal_end = "cal aborted: a trajectory arrived";
                A.mode = MODE_HOLD;
            } else if (!((encoders_valid(t) >> A.cal_joint) & 1u)) {
                A.cal_end = "cal aborted: the joint's encoder does not read";
                A.mode = MODE_HOLD;
            } else {
                int dir, n;
                if (cal_profile_waiting(&A.cal, &dir, &n)) {
                    if (n != A.cal_announced) {
                        A.cal_announced = n;
                        A.cal_wait_ms = t;
                        cal_say(A.cal_seq, "cal wait %s %d", dir > 0 ? "up" : "down", n);
                    } else if (cal_next) {
                        cal_profile_release(&A.cal);
                    } else if (t - A.cal_wait_ms > CAL_WAIT_MAX_MS) {
                        A.cal_end = "cal aborted: no measurement in 5 min";
                        A.mode = MODE_HOLD;
                    }
                }
            }
        } else if (cal_request) {
            if (!arm_hw_moving() && ordered == CONTRACT_DRIVES_ALL &&
                stop == CONTRACT_STOP_NONE && !playing) {
                cal_begin(t);
            } else {
                cal_say(A.cal_req_seq, "cal aborted: the arm is not armed and at rest");
            }
        }
    }

    if (A.mode == MODE_HOLD && ordered == CONTRACT_DRIVES_ALL && stop == CONTRACT_STOP_NONE &&
        A.follow_from_id != UINT32_MAX) {
        player_status_t st;
        player_status(&st);
        if (st.trajectory_id != A.follow_from_id && st.state == CONTRACT_STATE_PLAYING) {
            keep_joints_in_place(-1);           /* HOLD zeroed the shifts */
            A.mode = MODE_FOLLOW;               /* the host's first trajectory: HOME */
        }
    }

    double rate[JOINTS];
    switch (A.mode) {
    case MODE_BRAKING:
        if (step_follow_brake(TICK_S, rate)) {
            apply_rates(rate);
            A.mode = MODE_HOLD;
            A.follow_from_id = UINT32_MAX;      /* no following until armed again */
            if (A.cut_pending) {
                LOCK();
                drives_on_stop();
                UNLOCK();
                A.cut_pending = false;
                tell("braked: drivers cut but J2, J3 and J5");
            } else {
                tell("braked: the drivers stay as they are");
            }
        } else {
            apply_rates(rate);
        }
        break;
    case MODE_HOLD:
        hold();
        break;
    case MODE_FOLLOW: {
        double pos[JOINTS], vel[JOINTS];
        if (player_output(pos, vel)) {
            for (int j = 0; j < JOINTS; j++) {
                A.target[j] = pos[j];
            }
            follow_targets(t, rate);
            apply_rates(rate);
        } else {
            hold();
        }
        break;
    }
    case MODE_CAL:
        if (cal_profile_next(&A.cal, TICK_S, &A.target[A.cal_joint])) {
            follow_targets(t, rate);
            apply_rates(rate);
        } else {
            A.cal_end = "cal done";
            A.mode = MODE_HOLD;
            hold();
        }
        break;
    }
    if (A.mode != MODE_CAL && A.cal_seq != 0) {
        /* The test is over, one way or another (a stop brakes it). */
        cal_say(A.cal_seq, "%s dropped=%lu", A.cal_end ? A.cal_end : "cal aborted: a stop",
                (unsigned long)A.cal_dropped);
        tell("calibration: %s", A.cal_end ? A.cal_end : "aborted by a stop");
        A.cal_seq = 0;
    }

    /* 5. The enables, the heartbeat, the turns to flash. */
    LOCK();
    const uint8_t want = drives_actual();
    UNLOCK();
    if (want != hw_enables_applied() || !hw_enables_ok()) {
        hw_enables_apply(want);
    }
    if ((int32_t)(t - A.next_hb_ms) >= 0) {
        A.next_hb_ms = t + HEARTBEAT_MS;
        send_heartbeat(ordered == CONTRACT_DRIVES_ALL, stop != CONTRACT_STOP_NONE,
                       arm_hw_moving());
    }
    LOCK();
    if (A.zero_pending && t - A.zero_sent_ms > ZERO_TIMEOUT_MS) {
        A.zero_pending = false;
        A.zero_result = CONTRACT_ZERO_REFUSED_CAN;
        A.zero_changes++;
    }
    UNLOCK();
    /* Only still: the step ISR is not in IRAM and waits out a flash write
     * (hw_stepper.c), so nothing may be about to move. */
    bool still = !arm_hw_moving();
    for (int j = 0; j < JOINTS; j++) {
        still = still && A.velocity[j] == 0.0;
    }
    for (int j = 0; still && j < JOINTS; j++) {
        const int32_t c = unwrap_count(j);
        if (ON_MOTOR[j] && unwrap_valid(j) &&
            (!A.have_saved[j] || c - A.saved[j] > SAVE_DRIFT || A.saved[j] - c > SAVE_DRIFT)) {
            const store_item_t it = {.joint = j, .count = c};
            if (xQueueSend(s_store_queue, &it, 0) == pdTRUE) {
                A.saved[j] = c;
                A.have_saved[j] = true;
                unwrap_mark_saved(j);
            }
        }
    }
}

/* The control task: waits for the timer's notification and runs one tick. */
static void control_task(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        control_tick();
    }
}

/* Brings the arm up in the order the code does: the 595 with all drivers
 * disabled, the STOP button, the flash store, the configuration, the steppers
 * and the CAN controller; then the state, the encoder turns restored from
 * flash, the drives, the link and the player; then the store task, the
 * control task and the timer that wakes it. A failure to start a task leaves
 * the arm disabled. Called first in app_main. */
void arm_hw_boot(void)
{
    /* The 595 powers up random: "all disabled" before anything else. */
    ESP_ERROR_CHECK(hw_enables_init());
    ESP_ERROR_CHECK(hw_stop_button_init());
    ESP_ERROR_CHECK(hw_store_init());
    config_store_boot();            /* drv_conn and the mounting, before the steps */
    ESP_ERROR_CHECK(hw_stepper_init());
    ESP_ERROR_CHECK(hw_can_init());

    memset(&A, 0, sizeof A);
    A.follow_from_id = UINT32_MAX;
    config_store_active(&s_cfg);
    s_cfg_generation = config_store_generation();
    for (int j = 0; j < JOINTS; j++) {
        ON_MOTOR[j] = s_cfg.encoder_on_motor[j];
    }
    step_follow_init(&s_cfg);
    unwrap_init(&s_cfg);
    following_configure(&s_cfg);
    following_reset();
    closed_loop_configure(&s_cfg);
    backlash_reset();
    for (int j = 0; j < JOINTS; j++) {
        int32_t c;
        if (ON_MOTOR[j] && hw_store_load_count(j, &c)) {
            unwrap_restore(j, c);
            A.saved[j] = c;
            A.have_saved[j] = true;
            ESP_LOGI(TAG, "J%d: encoder count %ld from flash", j + 1, (long)c);
        }
    }
    const int64_t t = esp_timer_get_time();
    drives_reset(t);
    central_link_reset((uint32_t)(t / 1000));
    player_reset();
    player_set_brake_accel(s_cfg.stop_accel);
    A.button = hw_stop_button_pressed();
    player_set_estop(A.button);

    s_store_queue = xQueueCreate(JOINTS * 2, sizeof(store_item_t));
    if (s_store_queue == NULL ||
        xTaskCreatePinnedToCore(store_task, "arm_store", 3072, NULL, 2, NULL, 0) != pdPASS) {
        ESP_LOGE(TAG, "could not start the store task: the arm stays disabled");
        return;
    }
    if (xTaskCreatePinnedToCore(control_task, "arm", CONTROL_STACK, NULL, CONTROL_PRIO, &s_task,
                                CONTROL_CORE) != pdPASS) {
        ESP_LOGE(TAG, "could not start the control task: the arm stays disabled");
        return;
    }
    const esp_timer_create_args_t args = {
        .callback = wake,
        .name = "arm_tick",
        .dispatch_method = ESP_TIMER_TASK,
    };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, PLAYER_TICK_US));
    ESP_LOGI(TAG, "control task every %d us; CAN protocol %u; stop button %s", PLAYER_TICK_US,
             (unsigned)CAN_PROTOCOL_VERSION, A.button ? "PRESSED" : "released");
}

/* ── The session's side ──────────────────────────────────────────────────── */

/* The session's order for the drivers (a mask of joints). The control task
 * sees the result at its next tick; the answer says whether it was accepted
 * (drives.h), judged against the checklist as of now. */
drives_result_t arm_hw_order_drives(uint8_t mask, uint32_t seq)
{
    player_status_t st;
    player_status(&st);
    const bool at_rest = st.state != CONTRACT_STATE_PLAYING &&
                         st.state != CONTRACT_STATE_STOPPING && A.mode != MODE_BRAKING &&
                         A.mode != MODE_CAL;
    const uint32_t checks = checks_now(now_ms());
    LOCK();
    const drives_result_t r = drives_order(mask, seq, esp_timer_get_time(), at_rest,
                                           player_stop() != CONTRACT_STOP_NONE, checks);
    UNLOCK();
    return r;
}

/* The session heard the host: restarts the host-silence timer. */
void arm_hw_host_heard(void)
{
    LOCK();
    drives_host_heard(esp_timer_get_time());
    UNLOCK();
}

/* The host released its Estop: the following stop goes with it and the joint
 * that tripped is forgotten at the next tick. */
void arm_hw_host_released(void)
{
    if (player_stop() & CONTRACT_STOP_FOLLOWING) {
        player_set_stop_source(CONTRACT_STOP_FOLLOWING, false);
    }
    LOCK();
    A.following_forget = true;              /* and the fault with it (ArmFault), next tick */
    UNLOCK();
}

/* ZeroJoint: refuses what the board cannot do (a repeated seq is ignored)
 * and otherwise sends CMD_ZERO to the node. The result is read later with
 * arm_hw_encoders. */
void arm_hw_zero(uint8_t joint, uint32_t seq)
{
    uint8_t result = CONTRACT_ZERO_NONE;
    LOCK();
    const bool repeated = A.zero_seq != 0 && seq <= A.zero_seq;
    UNLOCK();
    if (repeated) {
        return;
    }
    if (joint < 1 || joint > JOINTS) {
        result = CONTRACT_ZERO_REFUSED_JOINT;
    } else if (arm_hw_moving()) {
        /* BARC decides whether a zero is wanted; the board only refuses what
         * it physically cannot do: a zero while the joint moves means
         * nothing. */
        result = CONTRACT_ZERO_REFUSED_ARMED;   /* "moving" (EncoderState) */
    } else if (!central_link_up()) {
        result = CONTRACT_ZERO_REFUSED_CAN;
    } else if (!(encoders_valid(now_ms()) & (1u << (joint - 1)))) {
        result = CONTRACT_ZERO_REFUSED_ENCODER;
    }
    LOCK();
    A.zero_seq = seq;
    A.zero_joint = joint;
    if (result != CONTRACT_ZERO_NONE) {
        A.zero_result = result;
        A.zero_pending = false;
        A.zero_changes++;
    } else {
        A.zero_pending = true;
        A.zero_sent_ms = now_ms();
        A.zero_can_seq = (uint8_t)seq;
    }
    UNLOCK();
    if (result == CONTRACT_ZERO_NONE) {
        const can_cmd_zero_t z = {.joint = joint, .seq = (uint8_t)seq};
        uint8_t d[8];
        hw_can_send(CAN_ID_CMD_ZERO, d, can_pack_cmd_zero(&z, d));
    }
}

/* ToolConfig: keeps the ports and sends them to the node. */
void arm_hw_tool_config(uint32_t seq, const can_tool_port_t ports[CAN_TOOL_PORTS],
                        uint16_t present)
{
    LOCK();
    memcpy(A.ports, ports, sizeof A.ports);
    A.config_seq = seq;
    A.present = present;
    A.config_known = true;
    UNLOCK();
    send_tool_config(seq, ports, present);
}

/* ToolOutputs: keeps the values and sends them to the node. */
void arm_hw_tool_outputs(uint32_t seq, uint16_t mask, const uint16_t value[CAN_TOOL_PORTS])
{
    LOCK();
    memcpy(A.outputs, value, sizeof A.outputs);
    A.outputs_seq = seq;
    A.outputs_mask = mask;
    A.outputs_known = true;
    UNLOCK();
    send_tool_outputs(seq, mask, value);
}

/* The drivers the session ordered on (a mask), under the lock. */
static uint8_t arm_hw_drives_ordered(void)
{
    LOCK();
    const uint8_t d = drives_ordered();
    UNLOCK();
    return d;
}

/* The drivers that are on now (a mask): ExecStatus.drives. */
uint8_t arm_hw_drives(void)
{
    LOCK();
    const uint8_t d = drives_actual();
    UNLOCK();
    return d;
}

/* The mask of arming checks that fail now: ExecStatus.checks_failed. */
uint32_t arm_hw_checks_failed(void)
{
    return checks_now(now_ms());
}

/* NOT WIRED IN. Nothing calls this. It was meant to let the session read the
 * STOP button (/estop_button). Missing: a caller, for example the session
 * publishing it. */
bool arm_hw_button_pressed(void)
{
    return A.button;
}

/* /joint_states: each joint as its encoder reads, or where its steps stand
 * when the encoder does not read, and the velocity the steps run at. */
void arm_hw_joint_states(double position[CONTRACT_JOINT_COUNT],
                         double velocity[CONTRACT_JOINT_COUNT])
{
    const uint8_t valid = encoders_valid(now_ms());
    for (int j = 0; j < JOINTS; j++) {
        position[j] = (valid & (1u << j)) ? measured(j) : step_follow_rad_of(j, A.count[j]);
        velocity[j] = A.velocity[j];
    }
}

/* EncoderState: each encoder's own angle in [-pi, pi) [rad], the valid
 * bits, and the last ZeroJoint handled with its result. */
void arm_hw_encoders(float angle[CONTRACT_JOINT_COUNT], uint8_t *valid, uint32_t *zero_seq,
                     uint8_t *zero_result)
{
    *valid = encoders_valid(now_ms());
    for (int j = 0; j < JOINTS; j++) {
        /* The encoder's own angle in one turn, whatever it is mounted on. */
        const int32_t w = ((unwrap_count(j) % (int32_t)CAN_ANGLE_COUNTS) + (int32_t)CAN_ANGLE_COUNTS)
                          % (int32_t)CAN_ANGLE_COUNTS;
        const int32_t s = w >= (int32_t)CAN_ANGLE_COUNTS / 2 ? w - (int32_t)CAN_ANGLE_COUNTS : w;
        angle[j] = (float)(s * 2.0 * M_PI / CAN_ANGLE_COUNTS);
    }
    LOCK();
    *zero_seq = A.zero_seq;
    *zero_result = A.zero_result;
    UNLOCK();
}

/* Counts the zeros answered; the session publishes when it grows. */
uint32_t arm_hw_zero_changes(void)
{
    return A.zero_changes;
}

/* The node's last complete TOOL_STATUS in `out`; false until one arrived. */
bool arm_hw_tool_status(can_tool_status_t *out)
{
    LOCK();
    const bool known = A.tool_known;
    *out = A.tool;
    UNLOCK();
    return known;
}

/* The worst fault now (CONTRACT_FAULT_*, in the order the code tests them)
 * and its joint (1..6, or 0 when none applies). */
void arm_hw_fault(uint8_t *fault, uint8_t *joint)
{
    const uint32_t t = now_ms();
    *joint = 0;
    if (tilt_known(t) && tilt_deg() > s_cfg.tilt_critical_deg) {
        *fault = CONTRACT_FAULT_TILT_CRITICAL;
    } else if (A.following_joint) {
        *fault = CONTRACT_FAULT_FOLLOWING;
        *joint = (uint8_t)A.following_joint;
    } else if (!angles_fresh(t)) {
        *fault = CONTRACT_FAULT_ENCODER_BUS;
    } else if (encoders_valid(t) != CONTRACT_DRIVES_ALL) {
        *fault = CONTRACT_FAULT_ENCODER_LOST;
        const uint8_t v = encoders_valid(t);
        for (int j = 0; j < JOINTS; j++) {
            if (!(v & (1u << j))) {
                *joint = (uint8_t)(j + 1);
                break;
            }
        }
    } else if (!hw_enables_ok()) {
        *fault = CONTRACT_FAULT_DRIVER;
    } else if (tilt_known(t) && tilt_deg() > s_cfg.tilt_warn_deg) {
        *fault = CONTRACT_FAULT_TILT_WARN;
    } else {
        *fault = CONTRACT_FAULT_NONE;
    }
}

/* The console's "show": mode, link, stop sources, drives, checks and the CAN
 * error counters in one line. */
void arm_hw_show(char *out, size_t size)
{
    static const char *modes[] = {"hold", "follow", "braking", "calibrating"};
    hw_can_stats_t cs;
    hw_can_stats(&cs);
    snprintf(out, size, "%s link %s stop %u drives 0x%02X checks 0x%lX tec %u rec %u",
             modes[A.mode], central_link_up() ? "up" : "down", (unsigned)player_stop(),
             arm_hw_drives(), (unsigned long)arm_hw_checks_failed(), cs.tec, cs.rec);
}

/* True while the arm moves or is about to: braking, a test, the player
 * playing or stopping, or a step rate on. */
bool arm_hw_moving(void)
{
    /* After a trajectory the arm holds its last sample in FOLLOW: that is
     * still. Moving is braking, a test, the player playing or stopping, or
     * a step rate on. */
    if (A.mode == MODE_BRAKING || A.mode == MODE_CAL) {
        return true;
    }
    player_status_t st;
    player_status(&st);
    if (st.state == CONTRACT_STATE_PLAYING || st.state == CONTRACT_STATE_STOPPING) {
        return true;
    }
    for (int j = 0; j < JOINTS; j++) {
        if (A.velocity[j] != 0.0) {
            return true;
        }
    }
    return false;
}

/* Whether the console may write the flash now (only when the arm is still);
 * if not, `why` holds the reason. */
bool arm_hw_may_write_flash(char *why, size_t size)
{
    /* No "armed" rule here: BARC decides (master-slave). A flash write holds
     * the step ISR back (hw_stepper.c), so only a still arm is written. */
    if (arm_hw_moving()) {
        snprintf(why, size, "the arm is moving");
        return false;
    }
    return true;
}

/* The console's `cal ARGS`: parses, checks that the arm is armed, still and
 * unstopped and that the joint's encoder reads, checks the parameters against
 * the joint's limits, and asks the control task to start (or stop, or release
 * the wait of) a test. False and the reason in `why` when refused. */
bool arm_hw_cal(uint32_t seq, const char *args, char *why, size_t size)
{
    cal_params_t q;
    int joint;
    bool stop, next;
    if (!cal_parse(args, &q, &joint, &stop, &next, why, size)) {
        return false;
    }
    if (next) {
        int dir, n;
        if (A.mode != MODE_CAL || !cal_profile_waiting(&A.cal, &dir, &n)) {
            snprintf(why, size, "no test is waiting for a measurement");
            return false;
        }
        LOCK();
        A.cal_next_request = true;
        UNLOCK();
        return true;
    }
    if (stop) {
        if (A.mode != MODE_CAL) {
            snprintf(why, size, "no test is running");
            return false;
        }
        LOCK();
        A.cal_stop_request = true;
        UNLOCK();
        return true;
    }
    const int j = joint - 1;
    /* A reduction test on a joint whose encoder is on the motor is allowed
     * (other arms may have a joint at 1:1, like J6 here): the encoder cannot
     * see the gearbox, so the test compares the steps sent with the motor's
     * own turn (lost steps, steps_per_rev). Its header says so (enc=motor)
     * and cal_analyze.py reads it that way. */
    /* J4, J6: the encoder on the motor does not see the backlash; the link
     * is measured from outside at each dwell. */
    q.wait = q.kind == CAL_BACKLASH && ON_MOTOR[j];
    if (arm_hw_drives_ordered() != CONTRACT_DRIVES_ALL || arm_hw_moving() ||
        player_stop() != CONTRACT_STOP_NONE) {
        snprintf(why, size, "every driver must be on, the arm at rest and no stop");
        return false;
    }
    if (!((encoders_valid(now_ms()) >> j) & 1u)) {
        snprintf(why, size, "J%d's encoder does not read", joint);
        return false;
    }
    /* The parameters, checked against the joint's limits now. */
    static cal_profile_t probe;
    if (!cal_profile_start(&probe, &q, 0.0, s_cfg.max_vel[j], s_cfg.max_accel[j], why, size)) {
        return false;
    }
    LOCK();
    A.cal_params = q;
    A.cal_req_joint = j;
    A.cal_req_seq = seq ? seq : 1;      /* 0 is the firmware's own lines */
    A.cal_request = true;
    UNLOCK();
    return true;
}

/* Pops the oldest calibration line into `out` and its test's seq into `seq`;
 * false when none. */
bool arm_hw_next_cal_line(uint32_t *seq, char *out, size_t size)
{
    bool got = false;
    LOCK();
    if (A.cal_tail != A.cal_head) {
        *seq = A.cal_line[A.cal_tail % CAL_LINES].seq;
        strlcpy(out, A.cal_line[A.cal_tail % CAL_LINES].text, size);
        A.cal_tail++;
        got = true;
    }
    UNLOCK();
    return got;
}

/* EncoderState.closed_active: the joints configured closed whose encoder
 * reads and whose zero is saved (a mask). */
uint8_t arm_hw_closed_active(void)
{
    const uint8_t valid = encoders_valid(now_ms());
    const bool zeroed = (central_link_node()->flags & CAN_NS_ZEROS_SAVED) != 0;
    uint8_t m = 0;
    for (int j = 0; zeroed && j < JOINTS; j++) {
        if (pid_enabled(j) && ((valid >> j) & 1u)) {
            m |= (uint8_t)(1u << j);
        }
    }
    return m;
}
