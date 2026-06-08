#include <math.h>
#include <string.h>
#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"  /* esp_restart() para /esp32/soft_reset */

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
#include <my_robot_controller_v2_interfaces/srv/esp32_set_position_target.h>
#include <my_robot_controller_v2_interfaces/msg/control_status.h>

#include "motor.h"
#include "uros.h"
#include "pico_encoder.h"

#define TAG         "UROS"
#define PUBLISH_HZ  25      /* Bajado de 100Hz: WiFi 2.4GHz se satura con pkt/s alto.
                                25 Hz = 40 ms refresh, suficiente para visualizacion fluida. */
#define PUBLISH_MS  (1000 / PUBLISH_HZ)

// ─── Objetos micro-ROS ────────────────────────────────────────────────────────
static rcl_allocator_t    s_alloc;
static rclc_support_t     s_support;
static rcl_node_t         s_node;
static rclc_executor_t    s_executor;

// Subscriptions: velocidad + echo del ping
static rcl_subscription_t s_sub_vel;        // /cmd_vel_target
static rcl_subscription_t s_sub_ping_req;   // /esp32/link_ping_req — counter watchdog→P4

// Publishers
static rcl_publisher_t    s_pub_joint;      // /joint_states
static rcl_publisher_t    s_pub_ctrl;       // /control_status
static rcl_publisher_t    s_pub_ping_resp;  // /esp32/link_ping_resp — echo del counter

// 4 services que reemplazan /cmd_request (Int32 multiplexado) y /cmd_pos_target.
static rcl_service_t      s_srv_refresh;     // /esp32/refresh_status   (Empty)
static rcl_service_t      s_srv_zero;        // /esp32/zero_encoder     (Trigger)
static rcl_service_t      s_srv_estop;       // /esp32/set_estop        (SetBool)
static rcl_service_t      s_srv_set_pos;     // /esp32/set_position_target (custom)
static rcl_service_t      s_srv_soft_reset;  // /esp32/soft_reset (Trigger)

static std_msgs__msg__Float32       s_msg_vel;
static sensor_msgs__msg__JointState s_msg_joint;
static my_robot_controller_v2_interfaces__msg__ControlStatus s_msg_ctrl;
static my_robot_controller_v2_interfaces__msg__ControlStatus s_msg_ctrl_prev;
static std_msgs__msg__UInt32        s_msg_ping;   // contador echo-back link ping

// Buffers req/resp para cada service
static std_srvs__srv__Empty_Request    s_req_refresh;
static std_srvs__srv__Empty_Response   s_resp_refresh;

static std_srvs__srv__Trigger_Request  s_req_zero;
static std_srvs__srv__Trigger_Response s_resp_zero;
static char                            s_zero_msg_buf[64];

static std_srvs__srv__SetBool_Request  s_req_estop;
static std_srvs__srv__SetBool_Response s_resp_estop;
static char                            s_estop_msg_buf[64];

static my_robot_controller_v2_interfaces__srv__Esp32SetPositionTarget_Request  s_req_setpos;
static my_robot_controller_v2_interfaces__srv__Esp32SetPositionTarget_Response s_resp_setpos;
static char                            s_setpos_msg_buf[64];

static std_srvs__srv__Trigger_Request  s_req_soft_reset;
static std_srvs__srv__Trigger_Response s_resp_soft_reset;
static char                            s_soft_reset_msg_buf[64];

/* Buffers estáticos — sin malloc, seguros en reconexión */
static bool                        s_ctrl_force     = true;  /* fuerza republish de control_status (refresh) */
static char                        s_frame_id[]     = "base_link";
static char                        s_joint_name[]   = "nema_joint";
static rosidl_runtime_c__String    s_joint_name_str;
static double                      s_joint_pos;

// ─── Helpers ─────────────────────────────────────────────────────────────────

static void set_string(rosidl_runtime_c__String *s, char *buf, size_t cap, const char *src) {
    size_t n = strnlen(src, cap - 1);
    memcpy(buf, src, n);
    buf[n] = '\0';
    s->data     = buf;
    s->size     = n;
    s->capacity = cap;
}

// ─── Callbacks de subscriptions ──────────────────────────────────────────────

// /cmd_vel_target: velocidad en RPM con signo (+ = CW, - = CCW, 0 = parar)
static void cb_vel_target(const void *msgin) {
    const std_msgs__msg__Float32 *msg = (const std_msgs__msg__Float32 *)msgin;
    int32_t rpm = (int32_t)msg->data;
    if      (rpm >  VEL_MAX_RPM) rpm =  VEL_MAX_RPM;
    else if (rpm < -VEL_MAX_RPM) rpm = -VEL_MAX_RPM;
    atomic_store(&g_vel_target_rpm, rpm);
}

// /esp32/link_ping_req: echo del contador. El watchdog mide round-trip.
static void cb_ping_req(const void *msgin) {
    const std_msgs__msg__UInt32 *msg = (const std_msgs__msg__UInt32 *)msgin;
    s_msg_ping.data = msg->data;
    rcl_publish(&s_pub_ping_resp, &s_msg_ping, NULL);
}

// ─── Callbacks de services ───────────────────────────────────────────────────

// /esp32/refresh_status — pide lectura fresca al Pico + republica /control_status
// (Empty/Empty).
//
// Pipeline:
//   cliente llama → ESP32 envía MSG_REQ_STATUS al Pico (CAN)
//   → Pico hace I2C read del AS5600 → envía MSG_STATUS con valores frescos
//   → ESP32 actualiza atomics g_encoder_agc/mag/flags
//   → siguiente tick de uros_task publica /control_status fresco
//     (s_ctrl_force=true lo fuerza aunque los campos no cambien)
//
// Sin la llamada a pico_encoder_send_req_status, el republish usaría valores
// CACHEADOS (potencialmente segundos/minutos de antigüedad si no hubo
// EVT_MAG_LOST/OK). El operario vería un STATUS desactualizado al pedirlo.
static void cb_srv_refresh(const void *req_in, void *resp_out) {
    (void)req_in;
    (void)resp_out;
    pico_encoder_send_req_status();   // pedir lectura fresca al Pico
    s_ctrl_force = true;              // forzar republish cuando lleguen valores nuevos
    ESP_LOGI(TAG, "SRV refresh_status — REQ_STATUS al Pico + republish /control_status");
}

// /esp32/zero_encoder — CMD_ZERO al Pico (Trigger: empty req → bool ok + msg)
static void cb_srv_zero(const void *req_in, void *resp_out) {
    (void)req_in;
    std_srvs__srv__Trigger_Response *resp = (std_srvs__srv__Trigger_Response *)resp_out;
    atomic_store(&g_zeroing_pending, 1);
    pico_encoder_send_zero();
    ESP_LOGI(TAG, "SRV zero_encoder — CMD_ZERO al Pico");
    resp->success = true;
    set_string(&resp->message, s_zero_msg_buf, sizeof(s_zero_msg_buf), "zero requested");
}

// /esp32/set_estop — engage/release del freno (SetBool: bool data → bool success + msg)
static void cb_srv_estop(const void *req_in, void *resp_out) {
    const std_srvs__srv__SetBool_Request *req = (const std_srvs__srv__SetBool_Request *)req_in;
    std_srvs__srv__SetBool_Response *resp = (std_srvs__srv__SetBool_Response *)resp_out;
    if (req->data) {
        atomic_store(&g_estop,           1);
        atomic_store(&g_vel_target_rpm,  0);
        atomic_store(&g_home_requested,  0);
        ESP_LOGW(TAG, "SRV set_estop(true) — ESTOP ACTIVADO");
        resp->success = true;
        set_string(&resp->message, s_estop_msg_buf, sizeof(s_estop_msg_buf), "engaged");
    } else {
        atomic_store(&g_estop, 0);
        ESP_LOGI(TAG, "SRV set_estop(false) — ESTOP liberado");
        resp->success = true;
        set_string(&resp->message, s_estop_msg_buf, sizeof(s_estop_msg_buf), "released");
    }
}

// /esp32/set_position_target — fija pos target con feedback de aceptación.
// Si el motor está en modo velocidad y force=false, rechaza.
// Si force=true, además resetea g_vel_target_rpm y solicita home priority
// (replica el comportamiento del antiguo CMD_HOME para target=0).
static void cb_srv_set_pos(const void *req_in, void *resp_out) {
    const my_robot_controller_v2_interfaces__srv__Esp32SetPositionTarget_Request *req =
        (const my_robot_controller_v2_interfaces__srv__Esp32SetPositionTarget_Request *)req_in;
    my_robot_controller_v2_interfaces__srv__Esp32SetPositionTarget_Response *resp =
        (my_robot_controller_v2_interfaces__srv__Esp32SetPositionTarget_Response *)resp_out;

    int32_t steps = (int32_t)(req->target_rad * (float)STEPS_PER_REV / (2.0f * (float)M_PI));
    bool clamped = false;
    if      (steps >  MAX_STEPS) { steps =  MAX_STEPS; clamped = true; }
    else if (steps < -MAX_STEPS) { steps = -MAX_STEPS; clamped = true; }

    if (!req->force && atomic_load(&g_motor_moving)) {
        resp->accepted = false;
        set_string(&resp->reason, s_setpos_msg_buf, sizeof(s_setpos_msg_buf),
                   "rejected_velocity_mode");
        ESP_LOGW(TAG, "SRV set_pos rechazado: motor en modo velocidad (no force)");
        resp->effective_target_rad = 0.0f;  // no aplicado
        return;
    }

    if (req->force) {
        // Comportamiento HOME-like: cancelar velocidad y solicitar prioridad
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

// /esp32/soft_reset — esp_restart() diferido para permitir que la respuesta
// del service llegue al cliente antes de morir. Transport-agnostic: cubre WiFi
// (donde el toggle DTR/RTS no existe) y también funciona en USB.
static void soft_reset_task(void *arg) {
    ESP_LOGW(TAG, "soft_reset: esp_restart en 500ms...");
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_restart();  /* no retorna */
}

static void cb_srv_soft_reset(const void *req_in, void *resp_out) {
    (void)req_in;
    std_srvs__srv__Trigger_Response *resp =
        (std_srvs__srv__Trigger_Response *)resp_out;
    resp->success = true;
    set_string(&resp->message, s_soft_reset_msg_buf,
               sizeof(s_soft_reset_msg_buf), "esp_restart en 500ms");
    /* spawn one-shot que aguarda 500ms y resetea, para no morir antes de que
     * la respuesta del service salga por el transporte. */
    xTaskCreate(soft_reset_task, "SoftReset", 2048, NULL, 10, NULL);
    ESP_LOGW(TAG, "SRV soft_reset: aceptado, reset diferido");
}

// ─── Transporte UDP ───────────────────────────────────────────────────────────
// El socket UDP se abre dentro de rclc_support_init_with_options() en
// uros_create_entities(). uros_init_transport() queda como no-op para
// mantener la firma compartida con la variante USB del firmware.

void uros_init_transport(void) {
    ESP_LOGI(TAG, "transport: UDP %s:%s (socket abierto al create_entities)",
             CONFIG_UROS_AGENT_IP, CONFIG_UROS_AGENT_PORT);
}

// ─── Gestión de entidades ─────────────────────────────────────────────────────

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
        ROSIDL_GET_MSG_TYPE_SUPPORT(my_robot_controller_v2_interfaces, msg, ControlStatus),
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
        ROSIDL_GET_SRV_TYPE_SUPPORT(my_robot_controller_v2_interfaces, srv, Esp32SetPositionTarget),
        "esp32/set_position_target");
    rclc_service_init_default(&s_srv_soft_reset, &s_node,
        ROSIDL_GET_SRV_TYPE_SUPPORT(std_srvs, srv, Trigger), "esp32/soft_reset");

    // ── ControlStatus / JointState (sin malloc — POD: escalares + arrays fijos) ──
    // Esquema multi-eje congelado; el banco single-axis llena solo el indice 0.
    // memset deja arrays/globals en 0 (indices 1..5 = ausentes hasta el refactor
    // multi-eje) y fija padding determinista para el memcmp del change-detect.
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

    ESP_LOGI(TAG, "Entidades creadas — /joint_states @ %d Hz, 5 services activos", PUBLISH_HZ);
}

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
    ESP_LOGW(TAG, "Entidades destruidas");
}

// ─── Tarea micro-ROS — Core 0 ─────────────────────────────────────────────────

void uros_task(void *pvParameters) {
    /* En modo UDP el socket se abre con support_init; no se puede ping_agent
     * antes de eso. Vamos directo a create_entities y si falla destruimos +
     * reintentamos. */
    for (;;) {
        ESP_LOGI(TAG, "uros: creando entidades + abriendo socket UDP al agente...");
        uros_create_entities();

        /* Settling: tras create_entities el agente todavia esta procesando
           los CREATE_PUBLISHER/SUBSCRIBER/SERVICE acks. Si publicamos en el
           mismo ms rcl_publish devuelve rc=300 y se dispara un teardown
           innecesario en loop. Esperar a que el handshake estabilice. */
        vTaskDelay(pdMS_TO_TICKS(500));

        /* Verificar handshake antes de empezar a publicar. */
        if (RMW_RET_OK != rmw_uros_ping_agent(500, 3)) {
            ESP_LOGW(TAG, "Agente no responde tras create_entities, reintentando...");
            uros_destroy_entities();
            vTaskDelay(pdMS_TO_TICKS(500));
            continue;
        }
        ESP_LOGI(TAG, "Handshake OK — entrando al loop de publish");

        TickType_t       xLastWakeTime = xTaskGetTickCount();
        const TickType_t xPeriod       = pdMS_TO_TICKS(PUBLISH_MS);
        uint32_t         tick          = 0;
        int              consec_fails  = 0;

        for (;;) {
            uint32_t ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
            s_msg_joint.header.stamp.sec     = ms / 1000;
            s_msg_joint.header.stamp.nanosec = (ms % 1000) * 1000000UL;

            int32_t steps = atomic_load(&g_encoder_connected)
                            ? atomic_load(&g_encoder_steps)
                            : atomic_load(&g_current_steps);
            s_msg_joint.position.data[0] = (double)steps * 2.0 * M_PI / STEPS_PER_REV;
            rcl_ret_t pub_rc = rcl_publish(&s_pub_joint, &s_msg_joint, NULL);

            /* ── ControlStatus (esquema multi-eje congelado) — banco llena indice 0 ── */
            s_msg_ctrl.encoder_connected[0] = atomic_load(&g_encoder_connected) != 0;
            s_msg_ctrl.agc[0]               = (uint8_t) atomic_load(&g_encoder_agc);
            s_msg_ctrl.mag[0]               = (uint16_t)atomic_load(&g_encoder_mag);
            s_msg_ctrl.mag_flags[0]         = (uint8_t) atomic_load(&g_encoder_flags);
            s_msg_ctrl.raw_zero[0]          = (int32_t) atomic_load(&g_encoder_raw_zero);
            s_msg_ctrl.calib_source[0]      = (uint8_t) atomic_load(&g_encoder_calib_source);
            s_msg_ctrl.fault_flags[0]       = 0;   /* Fase 7+: encoder_lost/stall/driver_alm */
            /* Globales — placeholder hasta MPU6050 (etapa 4) + boton E-stop HW.
             * NOTA: al integrar tilt, tilt_deg cambia cada ciclo → cuantizar o
             * excluirlo del change-detect para no romper el publish-on-change. */
            s_msg_ctrl.alarm          = false;
            s_msg_ctrl.alarm_source   = 0;
            s_msg_ctrl.estop_physical = false;
            s_msg_ctrl.tilt_deg       = 0.0f;
            /* Tool — presencia/identidad generica (placeholder hasta tool_driver) */
            s_msg_ctrl.tool_present   = false;
            s_msg_ctrl.tool_type      = 0;

            /* publish-on-change: el msg es POD (escalares + arrays fijos, sin punteros)
             * → memcmp es fiable; el memset inicial fija padding determinista. */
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
                ESP_LOGW(TAG, "Publish falló (rc=%d, consec=%d)", (int)pub_rc, consec_fails);
                /* Solo verificamos el agente tras varios fallos seguidos,
                   y solo declaramos perdido si responde mal. Esto evita
                   teardowns por glitches de paquete UDP unico. */
                if (consec_fails >= 5) {
                    if (RMW_RET_OK != rmw_uros_ping_agent(200, 3)) {
                        ESP_LOGE(TAG, "Agente perdido tras %d fallos — reiniciando sesión", consec_fails);
                        break;
                    }
                    ESP_LOGW(TAG, "Agente responde, fallos transitorios — continuando");
                    consec_fails = 0;
                }
            } else {
                consec_fails = 0;
            }

            vTaskDelayUntil(&xLastWakeTime, xPeriod);
        }

        uros_destroy_entities();
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}
