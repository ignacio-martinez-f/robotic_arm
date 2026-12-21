// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * uros.c - the micro-ROS session task of the central, both variants.
 *
 * WHAT IT IS
 *   The task that keeps the board talking to BARC through a micro-ROS agent:
 *   it waits for the agent, creates the node with its publishers,
 *   subscriptions and executor, runs the session loop, and starts over when
 *   the agent goes away. It runs the same in the hw variant (the arm behind
 *   arm_hw.c) and the mock variant (no motors: the player's playhead is the
 *   reported position). The transport it runs on is chosen once at boot by
 *   link.c.
 *
 * WHY IT EXISTS
 *   The host decides the arm is there when /joint_states keeps arriving, it
 *   takes the stop button from /estop_button, and it executes a trajectory
 *   by shipping chunks of samples into the arm's ring and watching the
 *   playback status (arm_interfaces). This file speaks that trajectory part
 *   of the contract with the real controller's names, types and QoS. The
 *   rest of the contract (firmware info, faults, encoders, tool, console,
 *   drives, zero, control mode) is in uros_v2.c, which this file creates and
 *   calls inside the same node and the same loop.
 *
 * WHAT IT PUBLISHES
 *   /joint_states               sensor_msgs/JointState, joint_1..joint_6,
 *                               25 Hz, RELIABLE. The position and velocity
 *                               of the arm. Hw: the encoders and the speed
 *                               the steps run at (arm_hw_joint_states).
 *                               Mock: what the player reports, the sample
 *                               being played or the position held when still;
 *                               until a trajectory has been played, a slow
 *                               sine of +-0.3 rad per joint, each with its
 *                               own phase, so the model visibly moves (an
 *                               emergency stop freezes it too). Stamped on the
 *                               host's clock: MoveIt takes a joint state as
 *                               the current one only if its stamp is recent
 *                               by the host's time, and refuses to execute
 *                               otherwise. See CLOCK.
 *   /estop_button               std_msgs/Bool, the state of the physical stop
 *                               button (hw: the real button, read by
 *                               arm_hw.c; mock: toggled by test knob 3), 2 Hz
 *                               and at once when it changes, RELIABLE and
 *                               TRANSIENT_LOCAL depth 1, so a late subscriber
 *                               that asks for a latched value gets the last
 *                               one.
 *   ~/exec_status               arm_interfaces/ExecStatus, 20 Hz and at once
 *                               on every change of state, error, trajectory or
 *                               stop, RELIABLE. The host's only flow control
 *                               and the heartbeat it times out on. `stop` and
 *                               `drives` say who holds the emergency stop
 *                               and whether the drives are powered.
 *   The contract's other entities (~/firmware_info, /arm_fault, ~/encoders,
 *   ~/tool_status, ~/console_out) are published by uros_v2.c.
 *
 * WHAT IT SUBSCRIBES (all RELIABLE)
 *   ~/estop                     arm_interfaces/Estop, the host's emergency
 *                               stop. Taken first on every pass of the
 *                               executor; an order whose seq is lower than
 *                               the last one obeyed is ignored, the same seq
 *                               again is the same order. It only sets the
 *                               player's flag (player.c), which the playback
 *                               applies before it takes the next sample. The
 *                               host repeats it while it holds, so a board
 *                               that rebooted learns it again.
 *   ~/trajectory_chunk          arm_interfaces/TrajectoryChunk, into the ring
 *                               (player.c); dropped while a stop holds.
 *   ~/exec_command              arm_interfaces/ExecCommand, STOP or CLEAR.
 *   ~/test_knob                 std_msgs/UInt8, test scenarios, one per value:
 *                                 1  drop the next chunk that arrives
 *                                 2  the ring runs dry now (UNDERRUN)
 *                                 3  press the physical stop, or release it
 *                                    (mock only: the hw variant has the
 *                                    real button)
 *                                 4  publish no ~/exec_status for 3 s
 *   The subscriptions of uros_v2.c (~/drives, ~/zero_joint, ~/tool_config,
 *   ~/tool_outputs, ~/control_mode, ~/console_in) are added to the same
 *   executor. `~` is the node, so these are /barc_link_mock/<name>.
 *
 * THE SESSION LOOP
 *   1. Ping the agent until it answers.
 *   2. Create support, node, publishers, subscriptions and the executor; on
 *      any failure, tear down what was created and go back to 1.
 *   3. Every LOOP_MS: take what arrived, run uros_v2_tick, publish what is
 *      due, never waiting on the agent. The session ends when the agent has
 *      acknowledged nothing for LINK_LOSS_MS by the clock (the reliable
 *      output stream stays full). An agent restarted in the meantime answers
 *      pings but does not know this session, so only the acknowledgements
 *      tell.
 *   4. Destroy the entities (without waiting on an agent that is gone) and
 *      go back to 1.
 *   Killing and restarting the agent, or resetting the board, brings the
 *   session back with no one touching the other side. The ring, the
 *   playback and both stops live in player.c, outside the entities, and
 *   carry on across sessions: with no session no chunk arrives and the
 *   playback stops on its own when the ring runs dry.
 *
 * CLOCK
 *   The session asks the agent for its time when it opens and every
 *   CLOCK_SYNC_EVERY_MS after (rmw_uros_sync_session), and keeps the offset
 *   between that time and esp_timer. The offset outlives the session, so a
 *   session that comes back stamps on the host's time from its first sample;
 *   until the first answer, the stamp is the time since boot.
 *
 * CLIENT KEY
 *   rmw draws a random XRCE client key on every init. When a session ends
 *   without deleting its entities (a board reset, a dropped link) the agent
 *   keeps the old client, and the host's graph shows the node and its
 *   publishers twice. Every session of this board uses the same key, taken
 *   from its MAC, so the agent replaces the old client instead.
 *
 * WHAT IT DOES NOT DO
 *   It has no services. It does not choose the transport (link.c), does not
 *   plan or move anything (the player and arm_hw.c do), and holds none of the
 *   contract's entities beyond the trajectory ones (uros_v2.c).
 *
 * WHY ONE FILE
 *   The entities, the callbacks, the test knobs and the loop share the
 *   session's file-static state: the handles and their ok flags, the message
 *   storage, the link verdict (s_joints_taken_us), the clock offset, the
 *   stop sequence of the host (s_host_stop_*) and the knobs
 *   (s_drop_next_chunk, s_status_mute_until_us). Splitting them would make
 *   all of it global, so the file stays whole.
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"

#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/continous_serialization.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/joint_state.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/u_int8.h>
#include <arm_interfaces/msg/estop.h>
#include <arm_interfaces/msg/exec_command.h>
#include <arm_interfaces/msg/exec_status.h>
#include <arm_interfaces/msg/trajectory_chunk.h>

#include "console_port.h"
#include "link.h"
#include "player.h"
#include "sdkconfig.h"
#if CONFIG_BARC_VARIANT_HW
#include "arm_hw.h"
#endif
#include "uros_v2.h"
#include "uros.h"

#define TAG "uros"

/* Node name as it shows in the host's graph. It is the name BARC's
 * firmware_node parameter expects by default, so it crosses a boundary and
 * keeps its name in both variants. The node's private topics are spelled out
 * under it: the same names `~/<name>` resolves to, without leaning on name
 * expansion inside the firmware. */
#define NODE_NAME "barc_link_mock"
#define PRIVATE_TOPIC(name) "/" NODE_NAME "/" name

/* The rate the host expects from the arm. About 7 KB/s on the link, which
 * 2.4 GHz and the USB serial line (CONFIG_BARC_USB_BAUD) carry next to
 * the chunks. */
#define JOINT_STATES_HZ     25
#define JOINT_COUNT         PLAYER_JOINTS

/* The contract's status rate: the host's flow control and heartbeat. */
#define EXEC_STATUS_HZ      20

/* One pass of the session loop: a FreeRTOS tick. Arrivals are taken and
 * changes published within this. */
#define LOOP_MS             10

/* Session passes per loop. Each pass takes at most one frame off the link,
 * and a trajectory chunk is four of them; the agent sends up to a whole
 * window of its reliable stream (16 frames) before it waits for our
 * acknowledgement. Taking one frame per loop falls so far behind a burst of
 * chunks that the agent resends what it had already sent. With nothing
 * waiting a pass costs a few microseconds. */
#define DRAIN_PASSES        16

/* The mock's sine on /joint_states: slow and small, so the model visibly moves
 * without looking like a fault. */
#define WAVE_AMPLITUDE_RAD  0.3
#define WAVE_PERIOD_S       20.0

/* The stop button is a level, not an event: repeat it so a subscriber that
 * missed the latched sample still sees it within half a second. */
#define ESTOP_PERIOD_MS     500

/* Test scenario 4: how long the status goes quiet. Longer than the host's
 * status timeout, so the host must notice. */
#define STATUS_MUTE_MS      3000

/* Waiting for the agent: one short ping, then a pause. A log line every
 * AGENT_WAIT_LOG_EVERY tries keeps the console readable. */
#define AGENT_PING_TIMEOUT_MS  500
#define AGENT_RETRY_MS         500
#define AGENT_WAIT_LOG_EVERY   10

/* Whether the agent still answers when a session ends, so its entities are
 * deleted on its side too. In the XRCE client's own count: while nothing
 * arrives each 1 ms slice blocks for a whole FreeRTOS tick (10 ms), so this
 * can last up to a second in real time. */
#define LIVENESS_TIMEOUT_MS    100

/* No publish waits for the agent to confirm delivery. Every publisher is
 * reliable, and the stream resends what is not acknowledged while the
 * session runs, but a wait per sample stalls the whole loop for as long as
 * the acknowledgement takes to come back. On a slow USB line (the rate is
 * CONFIG_BARC_USB_BAUD) the acknowledgements queue behind the chunks going
 * down: while a trajectory is being uploaded that can take hundreds of
 * milliseconds, and waiting there would silence the status and the joint
 * states until the host, blind to free_slots, let the ring run dry. */
#define PUBLISH_CONFIRM_MS     0

/* The verdict on the link, judged by the clock (esp_timer). The output
 * stream holds the samples the agent has not acknowledged yet (as many as
 * the component's RMW_UXRCE_STREAM_HISTORY_OUTPUT); when it is full the next
 * sample does not fit. /joint_states not taken for this long means the
 * agent has acknowledged nothing for at least that long: it is gone, or it
 * was restarted and does not know this session (it still answers pings, so
 * a ping cannot tell). The host already calls the link lost after a second
 * without samples; ending here soon after that brings the session back well
 * inside the few seconds the host waits before it reconnects. */
#define LINK_LOSS_MS           1500

/* The agent keeps what the host published for the board in a queue of this
 * depth until the link takes it. The host may send a whole ring's worth of
 * chunks at once (free_slots / SAMPLES_PER_CHUNK, 12 here), and they leave
 * the agent only as fast as the link and the reliable stream's window let
 * them: a shallower queue would lose the oldest ones before they are sent. */
#define CHUNK_QUEUE_DEPTH      16
#define ORDER_QUEUE_DEPTH      10

/* The agent's time: asked for when a session opens and this often after.
 * The P4's crystal drifts some tens of ppm, a millisecond or two a minute;
 * one ask is a round trip, a few milliseconds, taken in the session loop. */
#define CLOCK_SYNC_EVERY_MS    30000
#define CLOCK_SYNC_TIMEOUT_MS  100

/* Pause between a torn-down session and the next attempt. */
#define SESSION_RETRY_MS       500

/* Teardown and option clean-up results are not actionable: the next session
 * starts from scratch either way. */
#define IGNORE_RC(expr) do { int ignored_rc_ = (int)(expr); (void)ignored_rc_; } while (0)

/* Used when the MAC cannot be read; any non-zero key works. */
#define FALLBACK_CLIENT_KEY    0x0BA2C001u

/* ── micro-ROS entities (created and destroyed per session) ─────────────── */

static uint32_t        s_client_key;

static rcl_allocator_t    s_alloc;
static rclc_support_t     s_support;
static rcl_node_t         s_node;
static rcl_publisher_t    s_pub_joints;
static rcl_publisher_t    s_pub_estop;
static rcl_publisher_t    s_pub_status;
static rcl_subscription_t s_sub_host_stop;
static rcl_subscription_t s_sub_chunk;
static rcl_subscription_t s_sub_command;
static rcl_subscription_t s_sub_knob;
static rclc_executor_t    s_executor;

static bool s_support_ok;
static bool s_node_ok;
static bool s_joints_ok;
static bool s_estop_ok;
static bool s_status_ok;
static bool s_host_stop_ok;
static bool s_chunk_ok;
static bool s_command_ok;
static bool s_knob_ok;
static bool s_executor_ok;

/* ── Messages (static storage, bound once at start) ─────────────────────── */

static sensor_msgs__msg__JointState          s_joints;
static std_msgs__msg__Bool                   s_estop;
static arm_interfaces__msg__ExecStatus       s_status;
static arm_interfaces__msg__Estop            s_host_stop;
static arm_interfaces__msg__TrajectoryChunk  s_chunk;
static arm_interfaces__msg__ExecCommand      s_command;
static std_msgs__msg__UInt8                  s_knob;

static char                     s_name_buf[JOINT_COUNT][16];
static rosidl_runtime_c__String s_names[JOINT_COUNT];
static double                   s_position[JOINT_COUNT];
static double                   s_velocity[JOINT_COUNT];
static double                   s_effort[JOINT_COUNT];
static char                     s_frame_id[] = "";

/* Last time the output stream took a /joint_states sample: the verdict on
 * the link (LINK_LOSS_MS). */
static volatile int64_t s_joints_taken_us;

/* The host's time minus esp_timer, in ns, once the agent has answered. */
static int64_t s_clock_offset_ns;
static bool    s_clock_synced;

/* ── Test scenarios (outlive the session, like the player) ──────────────── */

static volatile bool    s_drop_next_chunk;
static volatile int64_t s_status_mute_until_us;

/* The seq of the last Estop obeyed. It outlives the session, so an order
 * delayed in the old one cannot undo a newer one; a reboot forgets it, and
 * the host's repetition then sets the stop again. */
static uint32_t s_host_stop_seq;
static bool     s_host_stop_seen;

/* A host stop that found the arm moving, for the console line that says how
 * far it ran between the session taking the order and the hold. */
static bool    s_host_stop_report;
static int64_t s_host_stop_order_us;
static double  s_host_stop_order_head;

/* Points the /joint_states message at its static storage: the six names, the
 * position, velocity and effort arrays and an empty frame_id. Once, at task
 * start. */
static void joints_bind(void)
{
    memset(&s_joints, 0, sizeof(s_joints));
    for (int i = 0; i < JOINT_COUNT; i++) {
        snprintf(s_name_buf[i], sizeof(s_name_buf[i]), "joint_%d", i + 1);
        s_names[i].data     = s_name_buf[i];
        s_names[i].size     = strlen(s_name_buf[i]);
        s_names[i].capacity = sizeof(s_name_buf[i]);
    }
    s_joints.header.frame_id.data     = s_frame_id;
    s_joints.header.frame_id.size     = 0;
    s_joints.header.frame_id.capacity = sizeof(s_frame_id);

    s_joints.name.data         = s_names;
    s_joints.name.size         = JOINT_COUNT;
    s_joints.name.capacity     = JOINT_COUNT;
    s_joints.position.data     = s_position;
    s_joints.position.size     = JOINT_COUNT;
    s_joints.position.capacity = JOINT_COUNT;
    s_joints.velocity.data     = s_velocity;
    s_joints.velocity.size     = JOINT_COUNT;
    s_joints.velocity.capacity = JOINT_COUNT;
    s_joints.effort.data       = s_effort;
    s_joints.effort.size       = JOINT_COUNT;
    s_joints.effort.capacity   = JOINT_COUNT;
}

/* Ask the agent for its time; keep the offset if it answers. */
static void clock_sync(void)
{
    if (rmw_uros_sync_session(CLOCK_SYNC_TIMEOUT_MS) != RMW_RET_OK) {
        ESP_LOGW(TAG, "the agent did not tell its time");
        return;
    }
    const int64_t host_ns  = rmw_uros_epoch_nanos();
    const int64_t local_ns = esp_timer_get_time() * 1000;
    if (!s_clock_synced) {
        ESP_LOGI(TAG, "clock on the host's time (%lld s)", (long long)(host_ns / 1000000000));
    }
    s_clock_offset_ns = host_ns - local_ns;
    s_clock_synced    = true;
}

/* Fills /joint_states for a publish at `now_us` (esp_timer): the stamp on the
 * host's clock, then the positions and velocities of the variant (encoders
 * in hw; in the mock the player's output, or the sine before the first
 * trajectory, held still while a stop holds). Called by the session loop,
 * 25 times a second. */
static void joints_fill(int64_t now_us)
{
    const int64_t stamp_ns = now_us * 1000 + (s_clock_synced ? s_clock_offset_ns : 0);
    s_joints.header.stamp.sec     = (int32_t)(stamp_ns / 1000000000);
    s_joints.header.stamp.nanosec = (uint32_t)(stamp_ns % 1000000000);

    for (int i = 0; i < JOINT_COUNT; i++) {
        s_effort[i] = 0.0;
    }
#if CONFIG_BARC_VARIANT_HW
    /* hw: the encoders, and the speed the steps run at. */
    arm_hw_joint_states(s_position, s_velocity);
    return;
#endif
    if (player_output(s_position, s_velocity)) {
        return;
    }
    if (player_stop() != arm_interfaces__msg__ExecStatus__STOP_NONE) {
        /* The drives are cut: the sine stops where it was. */
        for (int i = 0; i < JOINT_COUNT; i++) {
            s_velocity[i] = 0.0;
        }
        return;
    }
    const double t = (double)now_us / 1e6;
    const double w = 2.0 * M_PI / WAVE_PERIOD_S;
    for (int i = 0; i < JOINT_COUNT; i++) {
        const double phase = (double)i * M_PI / 3.0;
        s_position[i] = WAVE_AMPLITUDE_RAD * sin(w * t + phase);
        s_velocity[i] = WAVE_AMPLITUDE_RAD * w * cos(w * t + phase);
    }
}

/* Copies the player's status and the drives and checklist of the variant into
 * the ExecStatus message. Called when the status is published and when a
 * change is logged. */
static void status_fill(void)
{
    player_status_t st;
    player_status(&st);
    s_status.trajectory_id  = st.trajectory_id;
    s_status.executed_index = st.executed_index;
    s_status.loaded_index   = st.loaded_index;
    s_status.free_slots     = st.free_slots;
    s_status.ring_capacity  = st.ring_capacity;
    s_status.state          = st.state;
    s_status.error          = st.error;
    s_status.period_ms      = st.period_ms;
    s_status.stop           = st.stop;
    s_status.drives         = uros_v2_drives();
    s_status.checks_failed  = uros_v2_checks_failed();
}

/* rmw calls these around a /joint_states publish; the second one only when
 * the output stream had room and took the sample. Nothing is added to the
 * message. */
static void joints_extra_size(uint32_t *topic_length)
{
    (void)topic_length;
}

static void joints_taken(ucdrBuffer *ucdr)
{
    (void)ucdr;
    s_joints_taken_us = esp_timer_get_time();
}

/* ── Subscription callbacks (run inside the session loop) ───────────────── */

/* ~/trajectory_chunk: hands the chunk to the player as a view of the received
 * message and logs it when it is rejected or dropped by a stop. The first
 * chunk after test knob 1 is dropped here. */
static void on_chunk(const void *msg)
{
    const arm_interfaces__msg__TrajectoryChunk *c = msg;
    if (s_drop_next_chunk) {
        s_drop_next_chunk = false;
        ESP_LOGW(TAG, "test knob 1: dropped chunk %lu@%lu",
                 (unsigned long)c->trajectory_id, (unsigned long)c->first_index);
        return;
    }
    const player_chunk_t view = {
        .trajectory_id = c->trajectory_id,
        .first_index   = c->first_index,
        .period_ms     = c->period_ms,
        .last          = c->last,
        .count         = c->count,
        .position      = c->position,
        .velocity      = c->velocity,
    };
    const player_chunk_result_t r = player_offer_chunk(&view);
    if (r == PLAYER_CHUNK_REJECTED) {
        ESP_LOGW(TAG, "chunk %lu@%lu rejected (count %u, period %u ms)",
                 (unsigned long)c->trajectory_id, (unsigned long)c->first_index,
                 (unsigned)c->count, (unsigned)c->period_ms);
    } else if (r == PLAYER_CHUNK_STOPPED) {
        ESP_LOGW(TAG, "chunk %lu@%lu dropped: the arm is stopped",
                 (unsigned long)c->trajectory_id, (unsigned long)c->first_index);
    }
}

/* ~/estop: the host's emergency stop. Ignores an order older than the last
 * obeyed, sets or clears the host source of the player's stop, tells
 * uros_v2.c the host was heard, and notes the playhead so the console can say
 * how far the arm ran before the hold. */
static void on_host_stop(const void *msg)
{
    const arm_interfaces__msg__Estop *e = msg;
    if (s_host_stop_seen && e->seq < s_host_stop_seq) {
        ESP_LOGW(TAG, "host stop %s seq %lu ignored: seq %lu already obeyed",
                 e->engage ? "engage" : "release", (unsigned long)e->seq,
                 (unsigned long)s_host_stop_seq);
        return;
    }
    const bool repeated = s_host_stop_seen && e->seq == s_host_stop_seq;
    s_host_stop_seq  = e->seq;
    s_host_stop_seen = true;
    if (e->engage && !repeated &&
        player_stop() == arm_interfaces__msg__ExecStatus__STOP_NONE) {
        s_host_stop_order_us   = esp_timer_get_time();
        s_host_stop_order_head = player_playhead();
        s_host_stop_report     = s_host_stop_order_head >= 0.0;
    }
    uros_v2_host_heard();
    player_set_host_stop(e->engage);
#if CONFIG_BARC_VARIANT_HW
    if (!e->engage) {
        arm_hw_host_released();                 /* STOP_FOLLOWING goes with it */
    }
#endif
    if (!repeated) {
        ESP_LOGW(TAG, "host stop %s (seq %lu)", e->engage ? "engaged" : "released",
                 (unsigned long)e->seq);
    }
}

/* ~/exec_command: STOP or CLEAR for a trajectory, obeyed by the player. */
static void on_command(const void *msg)
{
    const arm_interfaces__msg__ExecCommand *c = msg;
    ESP_LOGI(TAG, "command %u for trajectory %lu", (unsigned)c->command,
             (unsigned long)c->trajectory_id);
    player_command(c->command, c->trajectory_id);
}

/* ~/test_knob: runs the test scenario named by the value (see the header). An
 * unknown value only logs. */
static void on_knob(const void *msg)
{
    const std_msgs__msg__UInt8 *k = msg;
    switch (k->data) {
    case 1:
        s_drop_next_chunk = true;
        ESP_LOGW(TAG, "test knob 1: the next chunk will be dropped");
        break;
    case 2:
        ESP_LOGW(TAG, "test knob 2: the ring runs dry now");
        player_drain();
        break;
    case 3: {
#if CONFIG_BARC_VARIANT_HW
        ESP_LOGW(TAG, "test knob 3: the hw variant has the real button");
        break;
#endif
        const bool pressed = !player_estop_pressed();
        ESP_LOGW(TAG, "test knob 3: physical stop %s", pressed ? "pressed" : "released");
        player_set_estop(pressed);
        break;
    }
    case 4:
        s_status_mute_until_us = esp_timer_get_time() + (int64_t)STATUS_MUTE_MS * 1000;
        ESP_LOGW(TAG, "test knob 4: no status for %d ms", STATUS_MUTE_MS);
        break;
    default:
        ESP_LOGW(TAG, "test knob %u: no such scenario", (unsigned)k->data);
        break;
    }
}

/* ── Session steps ──────────────────────────────────────────────────────── */

/* Derives the XRCE client key from the board's MAC (see CLIENT KEY), or the
 * fallback when the MAC cannot be read. Once, at task start. */
static void client_key_init(void)
{
    uint8_t mac[6] = {0};
    if (esp_efuse_mac_get_default(mac) == ESP_OK) {
        s_client_key = ((uint32_t)mac[2] << 24) | ((uint32_t)mac[3] << 16) |
                       ((uint32_t)mac[4] << 8)  |  (uint32_t)mac[5];
    }
    if (s_client_key == 0) {
        s_client_key = FALLBACK_CLIENT_KEY;
    }
    ESP_LOGI(TAG, "XRCE client key 0x%08lX", (unsigned long)s_client_key);
}

/* The client key goes into every fresh set of init options. The transport
 * needs nothing here: it is the custom transport link.c installed, which
 * rmw copies into every set of options on its own. */
static void options_configure(rcl_init_options_t *opts)
{
    rmw_init_options_t *rmw_opts = rcl_init_options_get_rmw_init_options(opts);
    IGNORE_RC(rmw_uros_options_set_client_key(s_client_key, rmw_opts));
}

/* Blocks until the agent answers a ping on the chosen transport. Tries every
 * AGENT_RETRY_MS with a fresh set of init options each time, and logs once
 * every AGENT_WAIT_LOG_EVERY tries. It never gives up: the board has nothing
 * else to do without an agent. */
static void agent_wait(void)
{
    uint32_t tries = 0;
    for (;;) {
        rcl_init_options_t opts = rcl_get_zero_initialized_init_options();
        if (rcl_init_options_init(&opts, s_alloc) == RCL_RET_OK) {
            options_configure(&opts);
            rmw_ret_t rc = rmw_uros_ping_agent_options(
                AGENT_PING_TIMEOUT_MS, 1, rcl_init_options_get_rmw_init_options(&opts));
            IGNORE_RC(rcl_init_options_fini(&opts));
            if (rc == RMW_RET_OK) {
                ESP_LOGI(TAG, "agent answered at %s", link_describe());
                return;
            }
        }
        if (tries % AGENT_WAIT_LOG_EVERY == 0) {
            ESP_LOGI(TAG, "waiting for the agent at %s (try %lu)",
                     link_describe(), (unsigned long)(tries + 1));
        }
        tries++;
        vTaskDelay(pdMS_TO_TICKS(AGENT_RETRY_MS));
    }
}

/* Destroys whatever entities were created, in the reverse order, using the ok
 * flags. agent_alive=false skips the per-entity round trips to an agent that
 * is no longer there; with a live agent the entities are deleted on its side
 * too, so no stale publisher is left in the host's graph. */
static void entities_destroy(bool agent_alive)
{
    if (s_support_ok && !agent_alive) {
        rmw_context_t *rmw_ctx = rcl_context_get_rmw_context(&s_support.context);
        IGNORE_RC(rmw_uros_set_context_entity_destroy_session_timeout(rmw_ctx, 0));
    }
    if (s_executor_ok) { IGNORE_RC(rclc_executor_fini(&s_executor)); }
    if (s_knob_ok)     { IGNORE_RC(rcl_subscription_fini(&s_sub_knob, &s_node)); }
    if (s_command_ok)  { IGNORE_RC(rcl_subscription_fini(&s_sub_command, &s_node)); }
    if (s_chunk_ok)    { IGNORE_RC(rcl_subscription_fini(&s_sub_chunk, &s_node)); }
    if (s_host_stop_ok) { IGNORE_RC(rcl_subscription_fini(&s_sub_host_stop, &s_node)); }
    if (s_status_ok)   { IGNORE_RC(rcl_publisher_fini(&s_pub_status, &s_node)); }
    if (s_estop_ok)    { IGNORE_RC(rcl_publisher_fini(&s_pub_estop, &s_node)); }
    if (s_joints_ok)   { IGNORE_RC(rcl_publisher_fini(&s_pub_joints, &s_node)); }
    if (s_node_ok)     { uros_v2_destroy(&s_node); }
    if (s_node_ok)     { IGNORE_RC(rcl_node_fini(&s_node)); }
    if (s_support_ok)  { IGNORE_RC(rclc_support_fini(&s_support)); }
    s_executor_ok = s_knob_ok = s_command_ok = s_chunk_ok = s_host_stop_ok = false;
    s_status_ok = s_estop_ok = s_joints_ok = s_node_ok = s_support_ok = false;
}

/* Creates a subscription with RELIABLE, KEEP_LAST of `depth`. Everything the
 * host sends the board (orders, chunks) must arrive, so none is best effort;
 * the depth is how many may wait in the agent for the link. Sets *ok when it
 * succeeded. */
static bool reliable_subscription(rcl_subscription_t *sub, bool *ok,
                                  const rosidl_message_type_support_t *type,
                                  const char *topic, size_t depth)
{
    rmw_qos_profile_t qos = rmw_qos_profile_default;
    qos.reliability = RMW_QOS_POLICY_RELIABILITY_RELIABLE;
    qos.history     = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
    qos.depth       = depth;
    rcl_ret_t rc = rclc_subscription_init(sub, &s_node, type, topic, &qos);
    if (rc != RCL_RET_OK) {
        ESP_LOGW(TAG, "%s subscription failed (rc=%d)", topic, (int)rc);
        return false;
    }
    *ok = true;
    return true;
}

/* Creates the support, the node, the three publishers, the four
 * subscriptions, the entities of uros_v2.c and the executor, in that order.
 * The executor runs the subscriptions in the order they are added. Returns
 * false at the first failure, leaving the ok flags to say what
 * entities_destroy must undo. */
static bool entities_create(void)
{
    rcl_init_options_t opts = rcl_get_zero_initialized_init_options();
    if (rcl_init_options_init(&opts, s_alloc) != RCL_RET_OK) {
        ESP_LOGW(TAG, "rcl_init_options_init failed");
        return false;
    }
    options_configure(&opts);
    /* rcl_init copies the options into the context. */
    rcl_ret_t rc = rclc_support_init_with_options(&s_support, 0, NULL, &opts, &s_alloc);
    IGNORE_RC(rcl_init_options_fini(&opts));
    if (rc != RCL_RET_OK) {
        ESP_LOGW(TAG, "support init failed (rc=%d)", (int)rc);
        return false;
    }
    s_support_ok = true;

    rc = rclc_node_init_default(&s_node, NODE_NAME, "", &s_support);
    if (rc != RCL_RET_OK) {
        ESP_LOGW(TAG, "node init failed (rc=%d)", (int)rc);
        return false;
    }
    s_node_ok = true;

    rc = rclc_publisher_init_default(&s_pub_joints, &s_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState), "joint_states");
    if (rc != RCL_RET_OK) {
        ESP_LOGW(TAG, "/joint_states publisher failed (rc=%d)", (int)rc);
        return false;
    }
    s_joints_ok = true;
    IGNORE_RC(rmw_uros_set_publisher_session_timeout(
        rcl_publisher_get_rmw_handle(&s_pub_joints), PUBLISH_CONFIRM_MS));
    rmw_uros_set_continous_serialization_callbacks(
        rcl_publisher_get_rmw_handle(&s_pub_joints), joints_extra_size, joints_taken);

    rmw_qos_profile_t estop_qos = rmw_qos_profile_default;
    estop_qos.history     = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
    estop_qos.depth       = 1;
    estop_qos.reliability = RMW_QOS_POLICY_RELIABILITY_RELIABLE;
    estop_qos.durability  = RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL;
    rc = rclc_publisher_init(&s_pub_estop, &s_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "estop_button", &estop_qos);
    if (rc != RCL_RET_OK) {
        ESP_LOGW(TAG, "/estop_button publisher failed (rc=%d)", (int)rc);
        return false;
    }
    s_estop_ok = true;
    IGNORE_RC(rmw_uros_set_publisher_session_timeout(
        rcl_publisher_get_rmw_handle(&s_pub_estop), PUBLISH_CONFIRM_MS));

    rc = rclc_publisher_init_default(&s_pub_status, &s_node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(arm_interfaces, msg, ExecStatus),
        PRIVATE_TOPIC("exec_status"));
    if (rc != RCL_RET_OK) {
        ESP_LOGW(TAG, "exec_status publisher failed (rc=%d)", (int)rc);
        return false;
    }
    s_status_ok = true;
    IGNORE_RC(rmw_uros_set_publisher_session_timeout(
        rcl_publisher_get_rmw_handle(&s_pub_status), PUBLISH_CONFIRM_MS));

    if (!reliable_subscription(&s_sub_host_stop, &s_host_stop_ok,
            ROSIDL_GET_MSG_TYPE_SUPPORT(arm_interfaces, msg, Estop),
            PRIVATE_TOPIC("estop"), ORDER_QUEUE_DEPTH) ||
        !reliable_subscription(&s_sub_chunk, &s_chunk_ok,
            ROSIDL_GET_MSG_TYPE_SUPPORT(arm_interfaces, msg, TrajectoryChunk),
            PRIVATE_TOPIC("trajectory_chunk"), CHUNK_QUEUE_DEPTH) ||
        !reliable_subscription(&s_sub_command, &s_command_ok,
            ROSIDL_GET_MSG_TYPE_SUPPORT(arm_interfaces, msg, ExecCommand),
            PRIVATE_TOPIC("exec_command"), ORDER_QUEUE_DEPTH) ||
        !reliable_subscription(&s_sub_knob, &s_knob_ok,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8),
            PRIVATE_TOPIC("test_knob"), ORDER_QUEUE_DEPTH)) {
        return false;
    }

    /* The contract's other entities: firmware info, fault, encoders, tool,
     * console, drives, zero, control mode (uros_v2.c). */
    if (!uros_v2_create(&s_node)) {
        return false;
    }

    s_executor = rclc_executor_get_zero_initialized_executor();
    rc = rclc_executor_init(&s_executor, &s_support.context, 4 + UROS_V2_HANDLES, &s_alloc);
    if (rc != RCL_RET_OK) {
        ESP_LOGW(TAG, "executor init failed (rc=%d)", (int)rc);
        return false;
    }
    s_executor_ok = true;
    /* The executor runs the handles in the order they were added: the stop
     * comes before any chunk taken in the same pass. */
    if (rclc_executor_add_subscription(&s_executor, &s_sub_host_stop, &s_host_stop,
                                       on_host_stop, ON_NEW_DATA) != RCL_RET_OK ||
        rclc_executor_add_subscription(&s_executor, &s_sub_chunk, &s_chunk,
                                       on_chunk, ON_NEW_DATA) != RCL_RET_OK ||
        rclc_executor_add_subscription(&s_executor, &s_sub_command, &s_command,
                                       on_command, ON_NEW_DATA) != RCL_RET_OK ||
        rclc_executor_add_subscription(&s_executor, &s_sub_knob, &s_knob,
                                       on_knob, ON_NEW_DATA) != RCL_RET_OK ||
        !uros_v2_add_to_executor(&s_executor)) {
        ESP_LOGW(TAG, "executor could not take the subscriptions");
        return false;
    }
    return true;
}

/* The name of an ExecStatus.state value, for the console log line. */
static const char *state_name(uint8_t state)
{
    static const char *names[] = {"IDLE", "FILLING", "PLAYING", "STOPPING", "HOLDING"};
    return state < sizeof(names) / sizeof(names[0]) ? names[state] : "?";
}

/* The name of an ExecStatus.error value, for the console log line. */
static const char *error_name(uint8_t error)
{
    static const char *names[] = {"NONE", "UNDERRUN", "STOPPED", "ESTOP", "REJECTED"};
    return error < sizeof(names) / sizeof(names[0]) ? names[error] : "?";
}

/* The session loop (see THE SESSION LOOP): every LOOP_MS it spins the
 * executor DRAIN_PASSES times, runs uros_v2_tick, and publishes what is due:
 * the clock sync, /joint_states, ~/exec_status (on a fixed schedule and on
 * every change of the player) and /estop_button (every ESTOP_PERIOD_MS and
 * when it changes). It returns when the agent has acknowledged nothing for
 * LINK_LOSS_MS, and says whether the agent still answers a ping then. */
static bool session_run(void)
{
    const TickType_t period = pdMS_TO_TICKS(LOOP_MS);
    const int64_t joints_every = 1000000 / JOINT_STATES_HZ;
    const int64_t status_every = 1000000 / EXEC_STATUS_HZ;
    TickType_t wake        = xTaskGetTickCount();
    int64_t    next_joints = esp_timer_get_time();
    int64_t    next_status = esp_timer_get_time();
    int64_t    last_estop  = INT64_MIN / 2;
    int64_t    next_sync   = esp_timer_get_time() + (int64_t)CLOCK_SYNC_EVERY_MS * 1000;
    uint32_t   seen_changes = player_changes() - 1;   /* publish at once */
    bool       sent_estop  = false;
    uint32_t   published   = 0;

    s_joints_taken_us = esp_timer_get_time();

    for (;;) {
        for (int pass = 0; pass < DRAIN_PASSES; pass++) {
            IGNORE_RC(rclc_executor_spin_some(&s_executor, 0));
        }

        int64_t now = esp_timer_get_time();
        uros_v2_tick(now);
        if (now >= next_sync) {
            next_sync = now + (int64_t)CLOCK_SYNC_EVERY_MS * 1000;
            clock_sync();
            now = esp_timer_get_time();
        }
        if (now >= next_joints) {
            next_joints += joints_every;
            if (now - next_joints > joints_every) {
                next_joints = now + joints_every;   /* after a stall, no burst */
            }
            joints_fill(now);
            const int64_t taken_before = s_joints_taken_us;
            /* Unconfirmed on purpose (PUBLISH_CONFIRM_MS): not an error. */
            IGNORE_RC(rcl_publish(&s_pub_joints, &s_joints, NULL));
            if (s_joints_taken_us != taken_before && ++published == 1) {
                ESP_LOGI(TAG, "first /joint_states out");
            }
        }

        now = esp_timer_get_time();
        const uint32_t changes = player_changes();
        const bool status_due = now >= next_status;
        if (status_due) {
            /* On a fixed schedule, like the joint states: the 20 Hz is the
             * host's heartbeat. A publish on a change comes on top. */
            next_status += status_every;
            if (now - next_status > status_every) {
                next_status = now + status_every;
            }
        }
        if (changes != seen_changes || status_due) {
            if (changes != seen_changes) {
                status_fill();
                ESP_LOGI(TAG, "trajectory %lu: %s, error %s, executed %lu of %lu loaded, "
                         "stop %u, drives 0x%02X",
                         (unsigned long)s_status.trajectory_id, state_name(s_status.state),
                         error_name(s_status.error), (unsigned long)s_status.executed_index,
                         (unsigned long)s_status.loaded_index, (unsigned)s_status.stop,
                         (unsigned)s_status.drives);
            }
            seen_changes = changes;
            if (now >= s_status_mute_until_us) {
                status_fill();
                IGNORE_RC(rcl_publish(&s_pub_status, &s_status, NULL));
            }
        }

        if (s_host_stop_report &&
            (player_stop() & arm_interfaces__msg__ExecStatus__STOP_HOST)) {
            int64_t at_us;
            double  head;
            player_last_stop(&at_us, &head);
            s_host_stop_report = false;
            ESP_LOGW(TAG, "host stop held %lld us after the session took the order, "
                     "%.2f samples played meanwhile",
                     (long long)(at_us - s_host_stop_order_us), head - s_host_stop_order_head);
        }

        /* A lost stop sample is not judged here: /joint_states carries the
         * verdict on the link. */
        const bool pressed = player_estop_pressed();
        if (pressed != sent_estop || now - last_estop >= (int64_t)ESTOP_PERIOD_MS * 1000) {
            last_estop   = now;
            sent_estop   = pressed;
            s_estop.data = pressed;
            IGNORE_RC(rcl_publish(&s_pub_estop, &s_estop, NULL));
        }

        const int64_t stuck_ms = (esp_timer_get_time() - s_joints_taken_us) / 1000;
        if (stuck_ms >= LINK_LOSS_MS) {
            const bool alive = rmw_uros_ping_agent(LIVENESS_TIMEOUT_MS, 1) == RMW_RET_OK;
            ESP_LOGW(TAG, "nothing acknowledged for %lld ms (agent %s): "
                     "session over after %lu samples", (long long)stuck_ms,
                     alive ? "still answers" : "gone", (unsigned long)published);
            return alive;
        }

        /* After a stall of a whole period or more start the period again, and
         * block for a tick: a missed deadline does not block, and while the
         * agent is gone the transport can return at once on every poll, so
         * without it the idle task on this core never runs and the task
         * watchdog fires. */
        if (xTaskDelayUntil(&wake, period) == pdFALSE &&
            (TickType_t)(xTaskGetTickCount() - wake) >= period) {
            vTaskDelay(1);
            wake = xTaskGetTickCount();
        }
    }
}

/* The task's body, started by main.c after the player. Chooses the transport,
 * then loops for ever: wait for the agent, create the entities, run the
 * session, destroy the entities. Ends only if no transport can be chosen. */
void uros_task(void *arg)
{
    (void)arg;
    s_alloc = rcl_get_default_allocator();
    client_key_init();
    joints_bind();
    uros_v2_init();
    /* The transport first: the USB window, then WiFi (link.c). Every
     * session of this boot uses the one chosen here. */
    if (link_marry() == LINK_NONE) {
        ESP_LOGE(TAG, "no transport: the micro-ROS session will not start");
        vTaskDelete(NULL);
        return;
    }
    if (link_transport() == LINK_WIFI) {
        console_serial_start();                 /* the USB is free: the console there too */
    }
    s_estop.data = false;

    uint32_t session = 0;
    for (;;) {
        agent_wait();
        if (!entities_create()) {
            /* Without support there is no session to ping and nothing to
             * delete on the agent's side. */
            entities_destroy(s_support_ok &&
                             rmw_uros_ping_agent(LIVENESS_TIMEOUT_MS, 1) == RMW_RET_OK);
            vTaskDelay(pdMS_TO_TICKS(SESSION_RETRY_MS));
            continue;
        }
        session++;
        clock_sync();
        uros_v2_session_opened();
        ESP_LOGI(TAG, "session %lu up: /joint_states at %d Hz, exec_status at %d Hz",
                 (unsigned long)session, JOINT_STATES_HZ, EXEC_STATUS_HZ);
        const bool agent_alive = session_run();
        entities_destroy(agent_alive);
        ESP_LOGW(TAG, "session %lu down", (unsigned long)session);
        vTaskDelay(pdMS_TO_TICKS(SESSION_RETRY_MS));
    }
}
