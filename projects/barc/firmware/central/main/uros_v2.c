/*
 * uros_v2.c - the contract's version 2 in the session, both variants.
 *
 * In the hw variant (Stage 5) the arm is arm_hw.c's: the orders go to it
 * and what it says is reported, and its control task, not this session,
 * handles the stops, the silences and the drivers. What follows describes
 * the mock; the hw differences are marked "hw:" in the code.
 *
 * WHY
 *   arm_interfaces version 2 (projects/barc/firmware/PLAN.md, Stage 3) adds
 *   to the link mock's topics: who the firmware is, the drivers one by one,
 *   the arming checklist, the silences, the encoders and their zero, the
 *   tool's ports and the console. The mock is the contract's reference
 *   (PLAN.md): it speaks all of it, with nothing behind what has no sensor.
 *
 * PUBLISHES (all RELIABLE)
 *   ~/firmware_info    FirmwareInfo, TRANSIENT_LOCAL depth 1, at session start
 *   /arm_fault         ArmFault, FAULT_NONE at session start (the mock has no
 *                      sensor to fault)
 *   ~/encoders         EncoderState, 5 Hz and when a zero is handled: the
 *                      played position as the encoders' angles, minus the
 *                      zeros set in this boot (the mock has no flash yet)
 *   ~/tool_status      ToolStatus, 10 Hz: the outputs as ordered, inputs 0
 *   ~/console_out      ConsoleLine, the answers
 *
 * SUBSCRIBES (all RELIABLE)
 *   ~/drives           Drives: drives.c's rules (only reported in the mock)
 *   ~/zero_joint       ZeroJoint: refused while armed
 *   ~/tool_config      ToolConfig: kept, the outputs clamped to it
 *   ~/tool_outputs     ToolOutputs: applied where the mode is an output
 *   ~/control_mode     ControlMode (contract 3): each joint open or closed
 *                      loop, saved to flash, disarmed and at rest only
 *   ~/console_in       ConsoleLine: the console (console.c): help, version,
 *                      show, get, set, defaults, discard, save
 *
 * THE STOPS
 *   The button or the host's Estop cuts every driver but J2 and J3
 *   (drives_on_stop). The host silent for 3 s with a driver on is a SILENT
 *   stop of its own (STOP_HOST_SILENT): it stops, cuts nothing, and clears
 *   when the host is heard again. While any stop holds no Drives order
 *   changes the drivers. The mock has no CAN: STOP_CAN_SILENT never shows. The checklist fails on a
 *   latched stop (CHECK_STOP) and on a bad flash block (CHECK_CONFIG).
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "sdkconfig.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_timer.h"

#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <arm_interfaces/msg/arm_fault.h>
#include <arm_interfaces/msg/console_line.h>
#include <arm_interfaces/msg/control_mode.h>
#include <arm_interfaces/msg/drives.h>
#include <arm_interfaces/msg/encoder_state.h>
#include <arm_interfaces/msg/firmware_info.h>
#include <arm_interfaces/msg/tool_config.h>
#include <arm_interfaces/msg/tool_outputs.h>
#include <arm_interfaces/msg/tool_status.h>
#include <arm_interfaces/msg/zero_joint.h>

#include "can_protocol.h"
#include "contract.h"
#include "config_store.h"
#include "console_port.h"
#include "drives.h"
#include "link.h"
#include "player.h"
#include "uros_v2.h"
#if CONFIG_BARC_VARIANT_HW
#include "arm_hw.h"
#define VARIANT_NAME "hw"
#else
#define VARIANT_NAME "mock"
#endif

#define TAG "uros_v2"

#define NODE_PREFIX "/barc_link_mock/"
#define ENCODERS_HZ     5
#define TOOL_STATUS_HZ  10
#define QUEUE_DEPTH     10
#define TOOL_PORTS      CONTRACT_TOOL_PORTS
#define LINE_MAX        arm_interfaces__msg__ConsoleLine__MAX_LENGTH

#define IGNORE_RC(expr) do { int ignored_rc_ = (int)(expr); (void)ignored_rc_; } while (0)

static rcl_publisher_t    s_pub_info, s_pub_fault, s_pub_encoders, s_pub_tool, s_pub_console;
static rcl_subscription_t s_sub_drives, s_sub_zero, s_sub_config, s_sub_outputs, s_sub_console,
                          s_sub_mode;
static bool s_info_ok, s_fault_ok, s_encoders_ok, s_tool_ok, s_console_ok;
static bool s_drives_ok, s_zero_ok, s_config_ok, s_outputs_ok, s_console_in_ok, s_mode_ok;

static arm_interfaces__msg__FirmwareInfo  s_info;
static arm_interfaces__msg__ArmFault      s_fault;
static arm_interfaces__msg__EncoderState  s_encoders;
static arm_interfaces__msg__ToolStatus    s_tool;
static arm_interfaces__msg__ConsoleLine   s_out;
static arm_interfaces__msg__Drives        s_drives_in;
static arm_interfaces__msg__ZeroJoint     s_zero_in;
static arm_interfaces__msg__ToolConfig    s_config_in;
static arm_interfaces__msg__ToolOutputs   s_outputs_in;
static arm_interfaces__msg__ConsoleLine   s_console_in;
static arm_interfaces__msg__ControlMode   s_mode_in;

/* Kept across sessions, like the player. */
static arm_interfaces__msg__ToolConfig s_config;
static bool     s_config_known;
static double   s_zero_offset[CONTRACT_JOINT_COUNT];
static uint32_t s_zero_seq;
static uint8_t  s_zero_result = arm_interfaces__msg__EncoderState__ZERO_NONE;
static bool     s_zero_news;
#if !CONFIG_BARC_VARIANT_HW
static uint8_t  s_last_stop;     /* hw: the control task's */
#endif
static int64_t  s_next_encoders, s_next_tool;

static void console_say(void *ctx, uint32_t seq, const char *line);

/* ── Helpers ─────────────────────────────────────────────────────────────── */

#if !CONFIG_BARC_VARIANT_HW
static bool at_rest(void)
{
    player_status_t st;
    player_status(&st);
    return st.state != CONTRACT_STATE_PLAYING && st.state != CONTRACT_STATE_STOPPING;
}
#endif

uint8_t uros_v2_drives(void)
{
#if CONFIG_BARC_VARIANT_HW
    return arm_hw_drives();
#else
    return drives_actual();
#endif
}

uint32_t uros_v2_checks_failed(void)
{
#if CONFIG_BARC_VARIANT_HW
    return arm_hw_checks_failed();
#else
    return (player_stop() != CONTRACT_STOP_NONE ? CONTRACT_CHECK_STOP : 0u) |
           (config_store_faulty() ? CONTRACT_CHECK_CONFIG : 0u);
#endif
}

static void say(uint32_t seq, const char *text)
{
    if (!s_console_ok) {
        return;
    }
    const size_t n = strnlen(text, LINE_MAX);
    memset(s_out.text, 0, sizeof(s_out.text));
    memcpy(s_out.text, text, n);
    s_out.length = (uint8_t)n;
    s_out.seq    = seq;
    IGNORE_RC(rcl_publish(&s_pub_console, &s_out, NULL));
}

#if !CONFIG_BARC_VARIANT_HW
static double wrap_pi(double a)
{
    a = fmod(a + M_PI, 2.0 * M_PI);
    if (a < 0.0) {
        a += 2.0 * M_PI;
    }
    return a - M_PI;
}
#endif

/* ── Subscriptions ──────────────────────────────────────────────────────── */

static void on_drives(const void *msg)
{
    const arm_interfaces__msg__Drives *d = msg;
    const uint8_t before = uros_v2_drives();
#if CONFIG_BARC_VARIANT_HW
    const drives_result_t r = arm_hw_order_drives(d->mask, d->seq);
#else
    const drives_result_t r = drives_order(d->mask, d->seq, esp_timer_get_time(), at_rest(),
                                           player_stop() != CONTRACT_STOP_NONE,
                                           uros_v2_checks_failed());
#endif
    if (r == DRIVES_OBEYED && uros_v2_drives() != before) {
        ESP_LOGI(TAG, "drives 0x%02X (seq %lu)", uros_v2_drives(), (unsigned long)d->seq);
    } else if (r == DRIVES_REFUSED_CHECKS || r == DRIVES_REFUSED_MOVING ||
               r == DRIVES_REFUSED_STOP) {
        ESP_LOGW(TAG, "drives 0x%02X refused (%s), seq %lu", d->mask,
                 r == DRIVES_REFUSED_MOVING ? "moving"
                 : r == DRIVES_REFUSED_STOP ? "a stop holds" : "checklist",
                 (unsigned long)d->seq);
    }
}

static void on_zero(const void *msg)
{
    const arm_interfaces__msg__ZeroJoint *z = msg;
#if CONFIG_BARC_VARIANT_HW
    /* hw: the node sets it and answers; arm_hw.c keeps the result. */
    arm_hw_zero(z->joint, z->seq);
    return;
#endif
    if (z->seq <= s_zero_seq && s_zero_seq != 0) {
        return;                                     /* repeated or older */
    }
    s_zero_seq = z->seq;
    if (z->joint < 1 || z->joint > CONTRACT_JOINT_COUNT) {
        s_zero_result = arm_interfaces__msg__EncoderState__ZERO_REFUSED_JOINT;
    } else if (drives_ordered() == CONTRACT_DRIVES_ALL) {
        /* Armed. Disarmed is fine with J2 and J3 still holding after a
         * stop, or drivers on by hand (the owner, 2026-11-30). */
        s_zero_result = arm_interfaces__msg__EncoderState__ZERO_REFUSED_ARMED;
    } else {
        double pos[CONTRACT_JOINT_COUNT], vel[CONTRACT_JOINT_COUNT];
        if (!player_output(pos, vel)) {
            memset(pos, 0, sizeof(pos));
        }
        s_zero_offset[z->joint - 1] = pos[z->joint - 1];
        s_zero_result = arm_interfaces__msg__EncoderState__ZERO_DONE;
    }
    s_zero_news = true;
    ESP_LOGI(TAG, "zero of J%u: result %u", (unsigned)z->joint, (unsigned)s_zero_result);
}

static uint16_t clamp_port(int p, uint16_t v)
{
    if (!s_config_known) {
        return v;
    }
    if (v < s_config.raw_min[p]) {
        return s_config.raw_min[p];
    }
    if (s_config.raw_max[p] != 0 && v > s_config.raw_max[p]) {
        return s_config.raw_max[p];
    }
    return v;
}

static bool is_output(int p)
{
    if (!s_config_known) {
        return false;
    }
    const uint8_t m = s_config.mode[p];
    return m == arm_interfaces__msg__ToolConfig__MODE_DIGITAL_OUT ||
           m == arm_interfaces__msg__ToolConfig__MODE_SERVO ||
           m == arm_interfaces__msg__ToolConfig__MODE_PWM;
}

static void on_config(const void *msg)
{
    memcpy(&s_config, msg, sizeof(s_config));
    s_config_known = true;
#if CONFIG_BARC_VARIANT_HW
    /* hw: to the node, port by port; a port OFF is not sent (it is OFF
     * there: a port not present in the commit is MODE_OFF). */
    can_tool_port_t ports[TOOL_PORTS];
    uint16_t present = 0;
    for (int p = 0; p < TOOL_PORTS; p++) {
        ports[p] = (can_tool_port_t){
            .mode = s_config.mode[p], .frequency_hz = s_config.frequency_hz[p],
            .raw_min = s_config.raw_min[p], .raw_max = s_config.raw_max[p],
            .on_estop = s_config.on_estop[p], .on_can_loss = s_config.on_can_loss[p],
            .safe_mode = s_config.safe_mode[p], .estop_value = s_config.estop_value[p],
            .can_loss_value = s_config.can_loss_value[p], .safe_value = s_config.safe_value[p],
        };
        if (s_config.mode[p] != arm_interfaces__msg__ToolConfig__MODE_OFF) {
            present |= (uint16_t)(1u << p);
        }
    }
    arm_hw_tool_config(s_config.seq, ports, present);
    ESP_LOGI(TAG, "tool configuration %lu to the node", (unsigned long)s_config.seq);
    return;
#endif
    s_tool.config_seq = s_config.seq;
    for (int p = 0; p < TOOL_PORTS; p++) {
        s_tool.value[p] = is_output(p) ? clamp_port(p, s_tool.value[p]) : 0;
    }
    ESP_LOGI(TAG, "tool configuration %lu", (unsigned long)s_config.seq);
}

static void on_outputs(const void *msg)
{
    const arm_interfaces__msg__ToolOutputs *o = msg;
#if CONFIG_BARC_VARIANT_HW
    /* hw: the node clamps them, and refuses them while a stop holds. */
    arm_hw_tool_outputs(o->seq, o->mask, o->value);
    return;
#endif
    if (player_stop() != CONTRACT_STOP_NONE) {
        return;                                     /* on_estop holds them */
    }
    for (int p = 0; p < TOOL_PORTS; p++) {
        if ((o->mask & (1u << p)) && is_output(p)) {
            s_tool.value[p] = clamp_port(p, o->value[p]);
        }
    }
    s_tool.outputs_seq = o->seq;
}

static void on_control_mode(const void *msg)
{
    const arm_interfaces__msg__ControlMode *m = msg;
    console_port_control_mode(m->closed_mask, m->seq);
}

static void console_say(void *ctx, uint32_t seq, const char *line)
{
    (void)ctx;
    say(seq, line);
}

static void on_console(const void *msg)
{
    const arm_interfaces__msg__ConsoleLine *in = msg;
    char line[LINE_MAX + 1];
    const size_t n = in->length < LINE_MAX ? in->length : LINE_MAX;
    memcpy(line, in->text, n);
    line[n] = '\0';
    /* The same console as the serial one in WiFi mode (console.c). */
    console_port_line(in->seq, line, console_say, NULL);
}

/* ── Entities ───────────────────────────────────────────────────────────── */

static bool pub(rcl_publisher_t *p, bool *ok, rcl_node_t *node,
                const rosidl_message_type_support_t *type, const char *topic, bool latched)
{
    rmw_qos_profile_t qos = rmw_qos_profile_default;
    qos.reliability = RMW_QOS_POLICY_RELIABILITY_RELIABLE;
    qos.history     = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
    qos.depth       = latched ? 1 : QUEUE_DEPTH;
    if (latched) {
        qos.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
    }
    if (rclc_publisher_init(p, node, type, topic, &qos) != RCL_RET_OK) {
        ESP_LOGW(TAG, "%s publisher failed", topic);
        return false;
    }
    *ok = true;
    /* Never wait for the agent's confirmation (uros.c, PUBLISH_CONFIRM_MS). */
    IGNORE_RC(rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(p), 0));
    return true;
}

static bool sub(rcl_subscription_t *s, bool *ok, rcl_node_t *node,
                const rosidl_message_type_support_t *type, const char *topic)
{
    rmw_qos_profile_t qos = rmw_qos_profile_default;
    qos.reliability = RMW_QOS_POLICY_RELIABILITY_RELIABLE;
    qos.history     = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
    qos.depth       = QUEUE_DEPTH;
    if (rclc_subscription_init(s, node, type, topic, &qos) != RCL_RET_OK) {
        ESP_LOGW(TAG, "%s subscription failed", topic);
        return false;
    }
    *ok = true;
    return true;
}

void uros_v2_init(void)
{
#if !CONFIG_BARC_VARIANT_HW
    drives_reset(esp_timer_get_time());         /* hw: arm_hw_boot did */
#endif
    memset(&s_tool, 0, sizeof(s_tool));
}

bool uros_v2_create(rcl_node_t *node)
{
    return pub(&s_pub_info, &s_info_ok, node,
               ROSIDL_GET_MSG_TYPE_SUPPORT(arm_interfaces, msg, FirmwareInfo),
               NODE_PREFIX "firmware_info", true) &&
           pub(&s_pub_fault, &s_fault_ok, node,
               ROSIDL_GET_MSG_TYPE_SUPPORT(arm_interfaces, msg, ArmFault), "/arm_fault", false) &&
           pub(&s_pub_encoders, &s_encoders_ok, node,
               ROSIDL_GET_MSG_TYPE_SUPPORT(arm_interfaces, msg, EncoderState),
               NODE_PREFIX "encoders", false) &&
           pub(&s_pub_tool, &s_tool_ok, node,
               ROSIDL_GET_MSG_TYPE_SUPPORT(arm_interfaces, msg, ToolStatus),
               NODE_PREFIX "tool_status", false) &&
           pub(&s_pub_console, &s_console_ok, node,
               ROSIDL_GET_MSG_TYPE_SUPPORT(arm_interfaces, msg, ConsoleLine),
               NODE_PREFIX "console_out", false) &&
           sub(&s_sub_drives, &s_drives_ok, node,
               ROSIDL_GET_MSG_TYPE_SUPPORT(arm_interfaces, msg, Drives), NODE_PREFIX "drives") &&
           sub(&s_sub_zero, &s_zero_ok, node,
               ROSIDL_GET_MSG_TYPE_SUPPORT(arm_interfaces, msg, ZeroJoint),
               NODE_PREFIX "zero_joint") &&
           sub(&s_sub_config, &s_config_ok, node,
               ROSIDL_GET_MSG_TYPE_SUPPORT(arm_interfaces, msg, ToolConfig),
               NODE_PREFIX "tool_config") &&
           sub(&s_sub_outputs, &s_outputs_ok, node,
               ROSIDL_GET_MSG_TYPE_SUPPORT(arm_interfaces, msg, ToolOutputs),
               NODE_PREFIX "tool_outputs") &&
           sub(&s_sub_console, &s_console_in_ok, node,
               ROSIDL_GET_MSG_TYPE_SUPPORT(arm_interfaces, msg, ConsoleLine),
               NODE_PREFIX "console_in") &&
           sub(&s_sub_mode, &s_mode_ok, node,
               ROSIDL_GET_MSG_TYPE_SUPPORT(arm_interfaces, msg, ControlMode),
               NODE_PREFIX "control_mode");
}

bool uros_v2_add_to_executor(rclc_executor_t *executor)
{
    return rclc_executor_add_subscription(executor, &s_sub_drives, &s_drives_in,
                                          on_drives, ON_NEW_DATA) == RCL_RET_OK &&
           rclc_executor_add_subscription(executor, &s_sub_zero, &s_zero_in,
                                          on_zero, ON_NEW_DATA) == RCL_RET_OK &&
           rclc_executor_add_subscription(executor, &s_sub_config, &s_config_in,
                                          on_config, ON_NEW_DATA) == RCL_RET_OK &&
           rclc_executor_add_subscription(executor, &s_sub_outputs, &s_outputs_in,
                                          on_outputs, ON_NEW_DATA) == RCL_RET_OK &&
           rclc_executor_add_subscription(executor, &s_sub_console, &s_console_in,
                                          on_console, ON_NEW_DATA) == RCL_RET_OK &&
           rclc_executor_add_subscription(executor, &s_sub_mode, &s_mode_in,
                                          on_control_mode, ON_NEW_DATA) == RCL_RET_OK;
}

void uros_v2_destroy(rcl_node_t *node)
{
    if (s_mode_ok)       { IGNORE_RC(rcl_subscription_fini(&s_sub_mode, node)); }
    if (s_console_in_ok) { IGNORE_RC(rcl_subscription_fini(&s_sub_console, node)); }
    if (s_outputs_ok)    { IGNORE_RC(rcl_subscription_fini(&s_sub_outputs, node)); }
    if (s_config_ok)     { IGNORE_RC(rcl_subscription_fini(&s_sub_config, node)); }
    if (s_zero_ok)       { IGNORE_RC(rcl_subscription_fini(&s_sub_zero, node)); }
    if (s_drives_ok)     { IGNORE_RC(rcl_subscription_fini(&s_sub_drives, node)); }
    if (s_console_ok)    { IGNORE_RC(rcl_publisher_fini(&s_pub_console, node)); }
    if (s_tool_ok)       { IGNORE_RC(rcl_publisher_fini(&s_pub_tool, node)); }
    if (s_encoders_ok)   { IGNORE_RC(rcl_publisher_fini(&s_pub_encoders, node)); }
    if (s_fault_ok)      { IGNORE_RC(rcl_publisher_fini(&s_pub_fault, node)); }
    if (s_info_ok)       { IGNORE_RC(rcl_publisher_fini(&s_pub_info, node)); }
    s_mode_ok = s_console_in_ok = s_outputs_ok = s_config_ok = s_zero_ok = s_drives_ok = false;
    s_console_ok = s_tool_ok = s_encoders_ok = s_fault_ok = s_info_ok = false;
}

void uros_v2_session_opened(void)
{
    unsigned major = 0, minor = 0, patch = 0;
    (void)sscanf(esp_app_get_description()->version, "%u.%u.%u", &major, &minor, &patch);
    s_info.board          = arm_interfaces__msg__FirmwareInfo__BOARD_CENTRAL;
#if CONFIG_BARC_VARIANT_HW
    s_info.variant        = arm_interfaces__msg__FirmwareInfo__VARIANT_HW;
    s_info.can_protocol_version = CAN_PROTOCOL_VERSION;
#else
    s_info.variant        = arm_interfaces__msg__FirmwareInfo__VARIANT_MOCK;
    s_info.can_protocol_version = 0;                /* the mock speaks no CAN */
#endif
    s_info.version_major  = (uint8_t)major;
    s_info.version_minor  = (uint8_t)minor;
    s_info.version_patch  = (uint8_t)patch;
    s_info.contract_version = CONTRACT_VERSION;
    s_info.transport      = link_transport() == LINK_WIFI
                            ? arm_interfaces__msg__FirmwareInfo__TRANSPORT_WIFI
                            : arm_interfaces__msg__FirmwareInfo__TRANSPORT_USB;
    IGNORE_RC(rcl_publish(&s_pub_info, &s_info, NULL));
#if CONFIG_BARC_VARIANT_HW
    arm_hw_fault(&s_fault.fault, &s_fault.joint);
#else
    s_fault.fault = arm_interfaces__msg__ArmFault__FAULT_NONE;
    s_fault.joint = 0;
#endif
    IGNORE_RC(rcl_publish(&s_pub_fault, &s_fault, NULL));
    uros_v2_host_heard();
    ESP_LOGI(TAG, "session: PCB-Central %u.%u.%u " VARIANT_NAME ", contract %d", major, minor,
             patch,
             CONTRACT_VERSION);
}

void uros_v2_host_heard(void)
{
#if CONFIG_BARC_VARIANT_HW
    arm_hw_host_heard();
#else
    drives_host_heard(esp_timer_get_time());
#endif
}

#if CONFIG_BARC_VARIANT_HW
/* hw: the control task handles the stops; the session reports. */
void uros_v2_tick(int64_t now_us)
{
    static uint32_t seen_zero_changes;
    char line[LINE_MAX + 1];
    while (arm_hw_next_line(line, sizeof(line))) {
        say(0, line);                               /* unsolicited: BARC's event log */
    }
    console_port_poll(console_say);                 /* a calibration test asked from here */

    uint8_t fault, joint;
    arm_hw_fault(&fault, &joint);
    if (fault != s_fault.fault || joint != s_fault.joint) {
        s_fault.fault = fault;
        s_fault.joint = joint;
        IGNORE_RC(rcl_publish(&s_pub_fault, &s_fault, NULL));
    }

    static uint32_t seen_mode_changes;
    const uint32_t zc = arm_hw_zero_changes(), mc = console_port_mode_changes();
    if (now_us >= s_next_encoders || zc != seen_zero_changes || mc != seen_mode_changes) {
        s_next_encoders = now_us + 1000000 / ENCODERS_HZ;
        seen_zero_changes = zc;
        seen_mode_changes = mc;
        arm_hw_encoders(s_encoders.angle, &s_encoders.valid, &s_encoders.zero_seq,
                        &s_encoders.zero_result);
        s_encoders.closed_loop = console_port_closed_configured();
        s_encoders.closed_active = arm_hw_closed_active();
        console_port_mode_state(&s_encoders.mode_seq, &s_encoders.mode_result);
        IGNORE_RC(rcl_publish(&s_pub_encoders, &s_encoders, NULL));
    }

    can_tool_status_t ts;
    if (now_us >= s_next_tool && arm_hw_tool_status(&ts)) {
        s_next_tool = now_us + 1000000 / TOOL_STATUS_HZ;
        memcpy(s_tool.value, ts.value, sizeof(s_tool.value));
        s_tool.situation   = ts.situation;
        s_tool.outputs_seq = ts.outputs_seq;
        s_tool.config_seq  = ts.config_seq;
        IGNORE_RC(rcl_publish(&s_pub_tool, &s_tool, NULL));
    }
}
#else
void uros_v2_tick(int64_t now_us)
{
    /* The button or the host's Estop cuts every driver but J2 and J3; a
     * silent stop (the host or the CAN bus silent) cuts nothing: it is a
     * loss of information, not a physical risk (the owner, 2026-11-30). */
    const uint8_t stop = player_stop();
    const uint8_t cutting = CONTRACT_STOP_BUTTON | CONTRACT_STOP_HOST;
    if ((stop & cutting) && !(s_last_stop & cutting)) {
        drives_on_stop();
        ESP_LOGW(TAG, "stop %u: drivers cut but J2 and J3 (0x%02X)", (unsigned)stop,
                 drives_actual());
    }
    if (s_last_stop == CONTRACT_STOP_NONE && stop != CONTRACT_STOP_NONE) {
        if (!(stop & cutting)) {
            ESP_LOGW(TAG, "silent stop %u: the drivers stay as they are (0x%02X)",
                     (unsigned)stop, drives_actual());
        }
        /* The tool's outputs do what their sheet says on a stop. */
        for (int p = 0; p < TOOL_PORTS; p++) {
            if (!is_output(p)) {
                continue;
            }
            if (s_config.on_estop[p] == arm_interfaces__msg__ToolConfig__ACTION_VALUE) {
                s_tool.value[p] = clamp_port(p, s_config.estop_value[p]);
            } else if (s_config.on_estop[p] == arm_interfaces__msg__ToolConfig__ACTION_OFF) {
                s_tool.value[p] = 0;
            }
        }
    }
    s_last_stop = stop;

    /* The host silent with a driver on: a stop of its own, until heard. */
    const bool silent = drives_host_silent(now_us);
    if (silent != ((stop & CONTRACT_STOP_HOST_SILENT) != 0)) {
        player_set_stop_source(CONTRACT_STOP_HOST_SILENT, silent);
        ESP_LOGW(TAG, "host %s", silent ? "silent for 3 s: stopped" : "heard again");
    }

    static uint32_t seen_mode_changes;
    const uint32_t mc = console_port_mode_changes();
    if (now_us >= s_next_encoders || s_zero_news || mc != seen_mode_changes) {
        s_next_encoders = now_us + 1000000 / ENCODERS_HZ;
        s_zero_news = false;
        seen_mode_changes = mc;
        /* The mock has no loop to close: it reports the configured modes. */
        s_encoders.closed_loop = console_port_closed_configured();
        s_encoders.closed_active = s_encoders.closed_loop;
        console_port_mode_state(&s_encoders.mode_seq, &s_encoders.mode_result);
        double pos[CONTRACT_JOINT_COUNT], vel[CONTRACT_JOINT_COUNT];
        if (!player_output(pos, vel)) {
            memset(pos, 0, sizeof(pos));
        }
        for (int j = 0; j < CONTRACT_JOINT_COUNT; j++) {
            s_encoders.angle[j] = (float)wrap_pi(pos[j] - s_zero_offset[j]);
        }
        s_encoders.valid       = CONTRACT_DRIVES_ALL;   /* six bits: every one reads */
        s_encoders.zero_seq    = s_zero_seq;
        s_encoders.zero_result = s_zero_result;
        IGNORE_RC(rcl_publish(&s_pub_encoders, &s_encoders, NULL));
    }

    if (now_us >= s_next_tool) {
        s_next_tool = now_us + 1000000 / TOOL_STATUS_HZ;
        s_tool.situation = stop != CONTRACT_STOP_NONE
                           ? arm_interfaces__msg__ToolStatus__SITUATION_ESTOP
                           : arm_interfaces__msg__ToolStatus__SITUATION_NORMAL;
        IGNORE_RC(rcl_publish(&s_pub_tool, &s_tool, NULL));
    }
}
#endif /* CONFIG_BARC_VARIANT_HW */
