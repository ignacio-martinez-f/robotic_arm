// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// =============================================================================
// uros.c — micro-ROS node of the controller: topics and services over UDP
// =============================================================================
//
// Implements the interface listed in uros.h. The node is created by uros_task
// once the agent answers; if the agent or the session is lost, every entity is
// destroyed and created again. Motor and encoder state is read from, and
// commands are written to, the atomics declared in motor.h and pico_encoder.h.
// Message and service definitions are in the nema_bench_interfaces package.
// =============================================================================

#include <math.h>
#include <string.h>
#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"  /* esp_restart() for /esp32/soft_reset */

#include <rmw_microros/rmw_microros.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/string.h>
#include <std_msgs/msg/u_int32.h>
#include <std_srvs/srv/empty.h>
#include <std_srvs/srv/trigger.h>
#include <std_srvs/srv/set_bool.h>
#include <sensor_msgs/msg/joint_state.h>
#include <nema_bench_interfaces/srv/esp32_set_position_target.h>
#include <nema_bench_interfaces/msg/control_status.h>

#include "motor.h"
#include "uros.h"
#include "pico_encoder.h"

#define TAG         "UROS"
#define PUBLISH_HZ  25      /* /joint_states rate [Hz]. A low rate keeps the 2.4 GHz
                               WiFi from saturating with packets; a 40 ms refresh
                               is enough for smooth visualization. */
#define PUBLISH_MS  (1000 / PUBLISH_HZ)

// ─── micro-ROS objects ────────────────────────────────────────────────────────
static rcl_allocator_t    s_alloc;
static rclc_support_t     s_support;
static rcl_node_t         s_node;
static rclc_executor_t    s_executor;

// Subscriptions: velocity + ping echo
static rcl_subscription_t s_sub_vel;        // /cmd_vel_target
static rcl_subscription_t s_sub_ping_req;   // /esp32/link_ping_req — watchdog→P4 counter

// Publishers
static rcl_publisher_t    s_pub_joint;      // /joint_states
static rcl_publisher_t    s_pub_ctrl;       // /control_status
static rcl_publisher_t    s_pub_ping_resp;  // /esp32/link_ping_resp — counter echo

// Services exposed to the host.
static rcl_service_t      s_srv_refresh;     // /esp32/refresh_status   (Empty)
static rcl_service_t      s_srv_zero;        // /esp32/zero_encoder     (Trigger)
static rcl_service_t      s_srv_estop;       // /esp32/set_estop        (SetBool)
static rcl_service_t      s_srv_set_pos;     // /esp32/set_position_target (custom)
static rcl_service_t      s_srv_soft_reset;  // /esp32/soft_reset (Trigger)

static std_msgs__msg__Float32       s_msg_vel;
static sensor_msgs__msg__JointState s_msg_joint;
static nema_bench_interfaces__msg__ControlStatus s_msg_ctrl;
static nema_bench_interfaces__msg__ControlStatus s_msg_ctrl_prev;
static std_msgs__msg__UInt32        s_msg_ping;   // echoed-back link-ping counter

// req/resp buffers for each service
static std_srvs__srv__Empty_Request    s_req_refresh;
static std_srvs__srv__Empty_Response   s_resp_refresh;

static std_srvs__srv__Trigger_Request  s_req_zero;
static std_srvs__srv__Trigger_Response s_resp_zero;
static char                            s_zero_msg_buf[64];

static std_srvs__srv__SetBool_Request  s_req_estop;
static std_srvs__srv__SetBool_Response s_resp_estop;
static char                            s_estop_msg_buf[64];

static nema_bench_interfaces__srv__Esp32SetPositionTarget_Request  s_req_setpos;
static nema_bench_interfaces__srv__Esp32SetPositionTarget_Response s_resp_setpos;
static char                            s_setpos_msg_buf[64];

static std_srvs__srv__Trigger_Request  s_req_soft_reset;
static std_srvs__srv__Trigger_Response s_resp_soft_reset;
static char                            s_soft_reset_msg_buf[64];

/* Static buffers: no malloc, and they stay valid across reconnects. */
static bool                        s_ctrl_force     = true;  /* true: publish /control_status next cycle even if unchanged */
static char                        s_frame_id[]     = "base_link";
static char                        s_joint_name[]   = "nema_joint";
static rosidl_runtime_c__String    s_joint_name_str;
static double                      s_joint_pos;

// ─── Helpers ─────────────────────────────────────────────────────────────────

/* Points a ROS string at a caller-owned buffer and copies `src` into it,
 * truncated to cap-1 bytes. Used for service response texts (no malloc). */
static void set_string(rosidl_runtime_c__String *s, char *buf, size_t cap, const char *src) {
    size_t n = strnlen(src, cap - 1);
    memcpy(buf, src, n);
    buf[n] = '\0';
    s->data     = buf;
    s->size     = n;
    s->capacity = cap;
}

// ─── Subscription callbacks ──────────────────────────────────────────────────

// /cmd_vel_target: signed velocity in RPM (+ = CW, - = CCW, 0 = stop), clamped
// to +-VEL_MAX_RPM. Called by the executor on each new message.
static void cb_vel_target(const void *msgin) {
    const std_msgs__msg__Float32 *msg = (const std_msgs__msg__Float32 *)msgin;
    int32_t rpm = (int32_t)msg->data;
    if      (rpm >  VEL_MAX_RPM) rpm =  VEL_MAX_RPM;
    else if (rpm < -VEL_MAX_RPM) rpm = -VEL_MAX_RPM;
    atomic_store(&g_vel_target_rpm, rpm);
}

// /esp32/link_ping_req: echoes the counter on /esp32/link_ping_resp. The PC's
// watchdog measures the round trip from it.
static void cb_ping_req(const void *msgin) {
    const std_msgs__msg__UInt32 *msg = (const std_msgs__msg__UInt32 *)msgin;
    s_msg_ping.data = msg->data;
    rcl_publish(&s_pub_ping_resp, &s_msg_ping, NULL);
}

// ─── Service callbacks ───────────────────────────────────────────────────────

// /esp32/refresh_status — request a fresh read from the Pico + republish
// /control_status (Empty/Empty).
//
// Pipeline:
//   client calls → ESP32 sends MSG_REQ_STATUS to the Pico (CAN)
//   → Pico reads the AS5600 over I2C → sends MSG_STATUS with fresh values
//   → ESP32 updates the g_encoder_agc/mag/flags atomics
//   → the next uros_task tick publishes a fresh /control_status
//     (s_ctrl_force=true forces it even if the fields did not change)
//
// The request to the Pico is needed because the republish otherwise uses the
// cached values, which can be seconds or minutes old when no EVT_MAG_LOST/OK
// arrived; the operator would see a stale STATUS.
static void cb_srv_refresh(const void *req_in, void *resp_out) {
    (void)req_in;
    (void)resp_out;
    pico_encoder_send_req_status();   // request a fresh read from the Pico
    s_ctrl_force = true;              // force a republish when new values arrive
    ESP_LOGI(TAG, "SRV refresh_status — REQ_STATUS to the Pico + republish /control_status");
}

// /esp32/zero_encoder — sends CMD_ZERO to the Pico and sets g_zeroing_pending so
// position frames are ignored until the Pico confirms (Trigger: empty request,
// bool success + message in the response).
static void cb_srv_zero(const void *req_in, void *resp_out) {
    (void)req_in;
    std_srvs__srv__Trigger_Response *resp = (std_srvs__srv__Trigger_Response *)resp_out;
    atomic_store(&g_zeroing_pending, 1);
    pico_encoder_send_zero();
    ESP_LOGI(TAG, "SRV zero_encoder — CMD_ZERO to the Pico");
    resp->success = true;
    set_string(&resp->message, s_zero_msg_buf, sizeof(s_zero_msg_buf), "zero requested");
}

// /esp32/set_estop — engages (data=true) or releases the safety brake. Engaging
// also cancels any velocity target and pending home (SetBool: bool data in,
// bool success + message out).
static void cb_srv_estop(const void *req_in, void *resp_out) {
    const std_srvs__srv__SetBool_Request *req = (const std_srvs__srv__SetBool_Request *)req_in;
    std_srvs__srv__SetBool_Response *resp = (std_srvs__srv__SetBool_Response *)resp_out;
    if (req->data) {
        atomic_store(&g_estop,           1);
        atomic_store(&g_vel_target_rpm,  0);
        atomic_store(&g_home_requested,  0);
        ESP_LOGW(TAG, "SRV set_estop(true) — ESTOP ENGAGED");
        resp->success = true;
        set_string(&resp->message, s_estop_msg_buf, sizeof(s_estop_msg_buf), "engaged");
    } else {
        atomic_store(&g_estop, 0);
        ESP_LOGI(TAG, "SRV set_estop(false) — ESTOP released");
        resp->success = true;
        set_string(&resp->message, s_estop_msg_buf, sizeof(s_estop_msg_buf), "released");
    }
}

// /esp32/set_position_target — sets the position target (target_rad, clamped to
// +-MAX_STEPS) and answers whether it was accepted. If the motor is in velocity
// mode and force=false it is rejected ("rejected_velocity_mode"). If force=true
// it also zeroes g_vel_target_rpm and sets g_home_requested; if the motor was
// still braking from velocity mode, motor.c then ends the brake with target 0
// (the HOME behaviour), whatever target_rad was.
static void cb_srv_set_pos(const void *req_in, void *resp_out) {
    const nema_bench_interfaces__srv__Esp32SetPositionTarget_Request *req =
        (const nema_bench_interfaces__srv__Esp32SetPositionTarget_Request *)req_in;
    nema_bench_interfaces__srv__Esp32SetPositionTarget_Response *resp =
        (nema_bench_interfaces__srv__Esp32SetPositionTarget_Response *)resp_out;

    int32_t steps = (int32_t)(req->target_rad * (float)STEPS_PER_REV / (2.0f * (float)M_PI));
    bool clamped = false;
    if      (steps >  MAX_STEPS) { steps =  MAX_STEPS; clamped = true; }
    else if (steps < -MAX_STEPS) { steps = -MAX_STEPS; clamped = true; }

    if (!req->force && atomic_load(&g_motor_moving)) {
        resp->accepted = false;
        set_string(&resp->reason, s_setpos_msg_buf, sizeof(s_setpos_msg_buf),
                   "rejected_velocity_mode");
        ESP_LOGW(TAG, "SRV set_pos rejected: motor in velocity mode (no force)");
        resp->effective_target_rad = 0.0f;  // not applied
        return;
    }

    if (req->force) {
        // HOME-like behavior: cancel velocity and request priority
        atomic_store(&g_vel_target_rpm, 0);
        atomic_store(&g_home_requested, 1);
    }
    atomic_store(&g_target_steps, steps);

    resp->accepted = true;
    set_string(&resp->reason, s_setpos_msg_buf, sizeof(s_setpos_msg_buf),
               clamped ? "ok_clamped" : "ok");
    resp->effective_target_rad = (float)steps * 2.0f * (float)M_PI / (float)STEPS_PER_REV;
    ESP_LOGI(TAG, "SRV set_pos: steps=%ld force=%d accepted=true",
             (long)steps, req->force);
}

// One-shot task: waits 500 ms, then restarts the chip, so the service response
// reaches the client before the reset. Created by cb_srv_soft_reset.
static void soft_reset_task(void *arg) {
    ESP_LOGW(TAG, "soft_reset: esp_restart in 500 ms...");
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();  /* does not return */
}

// /esp32/soft_reset — schedules esp_restart() 500 ms later. It works over any
// transport, including WiFi where no DTR/RTS line exists to reset the chip.
static void cb_srv_soft_reset(const void *req_in, void *resp_out) {
    (void)req_in;
    std_srvs__srv__Trigger_Response *resp =
        (std_srvs__srv__Trigger_Response *)resp_out;
    resp->success = true;
    set_string(&resp->message, s_soft_reset_msg_buf,
               sizeof(s_soft_reset_msg_buf), "esp_restart in 500 ms");
    /* Spawn a one-shot that waits 500 ms then resets, so we do not die before
     * the service response leaves over the transport. */
    xTaskCreate(soft_reset_task, "SoftReset", 2048, NULL, 10, NULL);
    ESP_LOGW(TAG, "SRV soft_reset: accepted, deferred reset");
}

// ─── UDP transport ─────────────────────────────────────────────────────────────
// The UDP socket is opened inside rclc_support_init_with_options() in
// uros_create_entities(). uros_init_transport() only logs the agent address.
// NOT WIRED IN: nothing calls it (see uros.h).

void uros_init_transport(void) {
    ESP_LOGI(TAG, "transport: UDP %s:%s (socket opened in create_entities)",
             CONFIG_UROS_AGENT_IP, CONFIG_UROS_AGENT_PORT);
}

// ─── Entity management ─────────────────────────────────────────────────────────

/* Creates the rcl support, the node, every subscription, publisher and service,
 * and the executor that dispatches them. Called by uros_task each time a
 * session is (re)built. The ControlStatus and JointState messages use static
 * buffers, so nothing is allocated. */
static void uros_create_entities(void) {
    s_alloc = rcl_get_default_allocator();

    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    rcl_init_options_init(&init_options, s_alloc);
    rmw_init_options_t *rmw_opts = rcl_init_options_get_rmw_init_options(&init_options);
    rmw_uros_options_set_udp_address(CONFIG_UROS_AGENT_IP, CONFIG_UROS_AGENT_PORT, rmw_opts);

    rclc_support_init_with_options(&s_support, 0, NULL, &init_options, &s_alloc);
    rclc_node_init_default(&s_node, "esp32_nema_node", "", &s_support);

    // ── Subscriptions ────────────────────────────────────────────────────────
    rclc_subscription_init_default(&s_sub_vel, &s_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32), "cmd_vel_target");
    rclc_subscription_init_default(&s_sub_ping_req, &s_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32), "esp32/link_ping_req");

    // ── Publishers ───────────────────────────────────────────────────────────
    rclc_publisher_init_default(&s_pub_joint, &s_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), "joint_states");

    static rmw_qos_profile_t ctrl_qos;
    ctrl_qos            = rmw_qos_profile_default;
    ctrl_qos.durability = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
    ctrl_qos.depth      = 1;
    rclc_publisher_init(&s_pub_ctrl, &s_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(nema_bench_interfaces, msg, ControlStatus),
        "control_status", &ctrl_qos);

    rclc_publisher_init_default(&s_pub_ping_resp, &s_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32), "esp32/link_ping_resp");

    // ── Services ─────────────────────────────────────────────────────────────
    rclc_service_init_default(&s_srv_refresh, &s_node,
        ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, Empty), "esp32/refresh_status");
    rclc_service_init_default(&s_srv_zero, &s_node,
        ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, Trigger), "esp32/zero_encoder");
    rclc_service_init_default(&s_srv_estop, &s_node,
        ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, SetBool), "esp32/set_estop");
    rclc_service_init_default(&s_srv_set_pos, &s_node,
        ROSIDL_GET_SRV_TYPE_SUPPORT(nema_bench_interfaces, srv, Esp32SetPositionTarget),
        "esp32/set_position_target");
    rclc_service_init_default(&s_srv_soft_reset, &s_node,
        ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, Trigger), "esp32/soft_reset");

    // ── ControlStatus / JointState (no malloc — POD: scalars + fixed arrays) ──
    // ControlStatus carries fixed arrays for 6 joints; this single-axis bench
    // fills only index 0. memset zeroes the arrays and globals (indices 1..5 =
    // absent) and gives the padding a fixed value for the change-detect memcmp.
    memset(&s_msg_ctrl,      0, sizeof(s_msg_ctrl));
    memset(&s_msg_ctrl_prev, 0, sizeof(s_msg_ctrl_prev));

    s_joint_name_str.data     = s_joint_name;
    s_joint_name_str.size     = sizeof(s_joint_name) - 1;
    s_joint_name_str.capacity = sizeof(s_joint_name);
    s_msg_joint.header.frame_id.data  = s_frame_id;
    s_msg_joint.header.frame_id.size  = sizeof(s_frame_id) - 1;
    s_msg_joint.name.data             = &s_joint_name_str;
    s_msg_joint.name.size             = 1;
    s_msg_joint.position.data         = &s_joint_pos;
    s_msg_joint.position.size         = 1;

    // ── Executor: 2 subscriptions + 5 services = 7 handles ─────────────────
    rclc_executor_init(&s_executor, &s_support.context, 7, &s_alloc);
    rclc_executor_add_subscription(&s_executor, &s_sub_vel,
        &s_msg_vel, &cb_vel_target, ON_NEW_DATA);
    rclc_executor_add_subscription(&s_executor, &s_sub_ping_req,
        &s_msg_ping, &cb_ping_req, ON_NEW_DATA);
    rclc_executor_add_service(&s_executor, &s_srv_refresh,
        &s_req_refresh, &s_resp_refresh, &cb_srv_refresh);
    rclc_executor_add_service(&s_executor, &s_srv_zero,
        &s_req_zero, &s_resp_zero, &cb_srv_zero);
    rclc_executor_add_service(&s_executor, &s_srv_estop,
        &s_req_estop, &s_resp_estop, &cb_srv_estop);
    rclc_executor_add_service(&s_executor, &s_srv_set_pos,
        &s_req_setpos, &s_resp_setpos, &cb_srv_set_pos);
    rclc_executor_add_service(&s_executor, &s_srv_soft_reset,
        &s_req_soft_reset, &s_resp_soft_reset, &cb_srv_soft_reset);

    s_ctrl_force = true;

    ESP_LOGI(TAG, "Entities created — /joint_states @ %d Hz, 5 services active", PUBLISH_HZ);
}

/* Releases everything uros_create_entities built, in reverse order. Called
 * when the agent is lost or the session is stale, before building a new one. */
static void uros_destroy_entities(void) {
    rclc_executor_fini(&s_executor);
    rcl_service_fini(&s_srv_soft_reset, &s_node);
    rcl_service_fini(&s_srv_set_pos, &s_node);
    rcl_service_fini(&s_srv_estop,   &s_node);
    rcl_service_fini(&s_srv_zero,    &s_node);
    rcl_service_fini(&s_srv_refresh, &s_node);
    rcl_subscription_fini(&s_sub_ping_req, &s_node);
    rcl_subscription_fini(&s_sub_vel, &s_node);
    rcl_publisher_fini(&s_pub_ping_resp, &s_node);
    rcl_publisher_fini(&s_pub_ctrl,  &s_node);
    rcl_publisher_fini(&s_pub_joint, &s_node);
    rcl_node_fini(&s_node);
    rclc_support_fini(&s_support);
    ESP_LOGW(TAG, "Entities destroyed");
}

// ─── micro-ROS task — Core 0 ──────────────────────────────────────────────────

void uros_task(void *pvParameters) {
    /* The UDP socket is opened by support_init, so the agent cannot be pinged
     * before that. Go straight to create_entities and, if the agent does not
     * answer afterwards, destroy and retry. */
    for (;;) {
        ESP_LOGI(TAG, "uros: creating entities + opening the UDP socket to the agent...");
        uros_create_entities();

        /* Settling: after create_entities the agent is still processing the
           CREATE_PUBLISHER/SUBSCRIBER/SERVICE requests. Publishing in the same
           ms makes rcl_publish return rc=300 and would trigger a needless
           teardown loop, so wait for the handshake to settle. */
        vTaskDelay(pdMS_TO_TICKS(500));

        /* Verify the handshake before publishing. */
        if (RMW_RET_OK != rmw_uros_ping_agent(500, 3)) {
            ESP_LOGW(TAG, "Agent not responding after create_entities, retrying...");
            uros_destroy_entities();
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }
        ESP_LOGI(TAG, "Handshake OK — entering the publish loop");

        TickType_t       xLastWakeTime = xTaskGetTickCount();
        const TickType_t xPeriod       = pdMS_TO_TICKS(PUBLISH_MS);
        uint32_t         tick          = 0;
        int              consec_fails  = 0;
        int              stale_cycles  = 0;   // publishes failing while the agent still answers pings

        for (;;) {
            uint32_t ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
            s_msg_joint.header.stamp.sec     = ms / 1000;
            s_msg_joint.header.stamp.nanosec = (ms % 1000) * 1000000UL;

            int32_t steps = pico_encoder_usable()
                            ? atomic_load(&g_encoder_steps)
                            : atomic_load(&g_current_steps);
            s_msg_joint.position.data[0] = (double)steps * 2.0 * M_PI / STEPS_PER_REV;
            rcl_ret_t pub_rc = rcl_publish(&s_pub_joint, &s_msg_joint, NULL);

            /* ── ControlStatus: the bench fills index 0 of each array ── */
            s_msg_ctrl.encoder_connected[0] = atomic_load(&g_encoder_connected) != 0;
            s_msg_ctrl.agc[0]               = (uint8_t) atomic_load(&g_encoder_agc);
            s_msg_ctrl.mag[0]               = (uint16_t)atomic_load(&g_encoder_mag);
            s_msg_ctrl.mag_flags[0]         = (uint8_t) atomic_load(&g_encoder_flags);
            s_msg_ctrl.raw_zero[0]          = (int32_t) atomic_load(&g_encoder_raw_zero);
            s_msg_ctrl.calib_source[0]      = (uint8_t) atomic_load(&g_encoder_calib_source);
            /* encoder_lost (bit0): the node is online but the encoder reading is
             * not usable (magnet missing/weak). Lets the GUI show "node OK,
             * encoder fault" — i.e. the CAN bus is fine, the sensor is not. */
            s_msg_ctrl.fault_flags[0]       =
                (atomic_load(&g_encoder_connected) && !atomic_load(&g_encoder_magnet_ok))
                ? 0x01 : 0;
            /* Globals: this bench has no tilt sensor and no hardware E-stop
             * button, so they stay constant. A tilt reading that changes every
             * cycle would defeat the change detection below unless it were
             * quantized or left out of the comparison. */
            s_msg_ctrl.alarm          = false;
            s_msg_ctrl.alarm_source   = 0;
            s_msg_ctrl.estop_physical = false;
            s_msg_ctrl.tilt_deg       = 0.0f;
            /* Tool presence and identity: no tool driver on this board, constant. */
            s_msg_ctrl.tool_present   = false;
            s_msg_ctrl.tool_type      = 0;

            /* publish-on-change: the msg is POD (scalars + fixed arrays, no
             * pointers) → memcmp is reliable; the initial memset fixes the padding. */
            bool ctrl_changed = s_ctrl_force ||
                memcmp(&s_msg_ctrl, &s_msg_ctrl_prev, sizeof(s_msg_ctrl)) != 0;
            if (ctrl_changed) {
                rcl_publish(&s_pub_ctrl, &s_msg_ctrl, NULL);
                s_msg_ctrl_prev = s_msg_ctrl;
                s_ctrl_force = false;
            }

            rclc_executor_spin_some(&s_executor, RCL_MS_TO_NS(10));
            tick++;

            if (pub_rc != RCL_RET_OK) {
                consec_fails++;
                ESP_LOGW(TAG, "Publish failed (rc=%d, consec=%d)", (int)pub_rc, consec_fails);
                /* Act only after several failures in a row, to ride out a single
                   dropped UDP packet. */
                if (consec_fails >= 5) {
                    consec_fails = 0;
                    if (RMW_RET_OK != rmw_uros_ping_agent(200, 3)) {
                        ESP_LOGE(TAG, "Agent unreachable — rebuilding session");
                        break;
                    }
                    /* The agent answers the ping but our publishes keep failing:
                       the session is stale — typically the agent (or the ROS 2
                       nodes) restarted while we stayed up, leaving our client
                       session orphaned. ping checks reachability, not session
                       validity, so rebuild the whole session instead of
                       publishing forever into a dead one. */
                    if (++stale_cycles >= 3) {
                        ESP_LOGE(TAG, "Agent reachable but session stale — rebuilding");
                        break;
                    }
                    ESP_LOGW(TAG, "Agent responding, transient failures — continuing");
                }
            } else {
                consec_fails = 0;
                stale_cycles = 0;
            }

            vTaskDelayUntil(&xLastWakeTime, xPeriod);
        }

        uros_destroy_entities();
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}
