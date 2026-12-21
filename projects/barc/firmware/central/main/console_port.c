// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * console_port.c - the console (console.h) on the board: the hooks that bind
 * it to the variant, the lock, the ControlMode order, and the plain serial
 * way in.
 *
 * WHAT IT IS
 *   The glue between the pure console (console.c) and the board. It gives the
 *   console its hooks (version, status, may_write, save, source, cal), runs
 *   one command at a time under one lock, and offers the same commands two
 *   ways in.
 *
 * WHY IT EXISTS
 *   The console must answer the same way over micro-ROS and, in WiFi mode,
 *   over plain serial on the USB, in both variants, while the pure logic
 *   stays testable on the host. What depends on the board lives here.
 *
 * WHO RUNS WHAT
 *   In the micro-ROS session task (uros.c's loop, through uros_v2.c):
 *   console_port_line from on_console, console_port_control_mode from
 *   on_control_mode, console_port_poll(console_say) from uros_v2_tick, and the
 *   readers console_port_mode_state, console_port_mode_changes and
 *   console_port_closed_configured.
 *   In the serial console task ("console", WiFi mode only, started by
 *   console_serial_start): serial_task, serial_say, console_port_line with
 *   serial_say, and console_port_poll(serial_say).
 *   The lock makes the two ways in take turns; a calibration test's lines go
 *   only to the way that asked for it, from that way's own task, because
 *   micro-ROS may publish only from the session's.
 *
 * WHY CONTROL MODE IS HERE
 *   A ControlMode order is `set closed_loop` plus `save` by another way in:
 *   it goes through the same hooks (may_write, save), under the same lock,
 *   and it must update the console's staged copy so that a later `save` does
 *   not put the old modes back. That copy belongs to the console, so the
 *   order is handled here rather than in uros_v2.c.
 *
 * WHAT IT DOES NOT DO
 *   It does not parse commands (console.c), keep the configuration
 *   (config_store.c) or publish (uros_v2.c).
 */
#include <stdio.h>
#include <string.h>

#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_app_desc.h"
#include "esp_log.h"

#include "can_protocol.h"
#include "config_store.h"
#include "console.h"
#include "console_port.h"
#include "contract.h"
#include "drives.h"
#include "player.h"
#include "uros_v2.h"

#if CONFIG_BARC_VARIANT_HW
#include "arm_hw.h"
#define VARIANT_NAME "hw"
#define CAN_VERSION  CAN_PROTOCOL_VERSION
#else
#define VARIANT_NAME "mock"
#define CAN_VERSION  0u                     /* the mock speaks no CAN */
#endif

#define TAG "console"

#define SERIAL_UART   UART_NUM_0
#define SERIAL_STACK  4096
#define SERIAL_PRIO   3

/* One command runs at a time, whichever way in it came by. Created by
 * console_port_init. */
static SemaphoreHandle_t s_lock;

/* ── The hooks ───────────────────────────────────────────────────────────── */

/* Where the answers of one command line go: the way in's say and its ctx. */
typedef struct {
    console_say_t say;
    void *ctx;
} sink_t;

/* The console's say hook: forwards the line to the sink of the command. */
static void hook_say(void *ctx, uint32_t seq, const char *line)
{
    const sink_t *s = ctx;
    s->say(s->ctx, seq, line);
}

/* The version hook: "PCB-Central <version> <hw|mock>, contract N, CAN N". */
static const char *hook_version(void *ctx)
{
    (void)ctx;
    static char text[80];
    snprintf(text, sizeof text, "PCB-Central %s " VARIANT_NAME ", contract %d, CAN %u",
             esp_app_get_description()->version, CONTRACT_VERSION, (unsigned)CAN_VERSION);
    return text;
}

/* The status hook (`show`): hw, arm_hw.c's description of the arm; mock, the
 * player's state, stop and drives and the checklist. */
static void hook_status(void *ctx, char *out, size_t size)
{
    (void)ctx;
#if CONFIG_BARC_VARIANT_HW
    arm_hw_show(out, size);
#else
    player_status_t st;
    player_status(&st);
    snprintf(out, size, "state %u stop %u drives 0x%02X ordered 0x%02X checks 0x%lX",
             (unsigned)st.state, (unsigned)st.stop, drives_actual(), drives_ordered(),
             (unsigned long)uros_v2_checks_failed());
#endif
}

/* The may_write hook: whether the flash may be written now. Hw: arm_hw.c
 * decides; mock: not while the arm moves. */
static bool hook_may_write(void *ctx, char *why, size_t size)
{
    (void)ctx;
#if CONFIG_BARC_VARIANT_HW
    return arm_hw_may_write_flash(why, size);
#else
    player_status_t st;
    player_status(&st);
    if (st.state == CONTRACT_STATE_PLAYING || st.state == CONTRACT_STATE_STOPPING) {
        snprintf(why, size, "the arm is moving");
        return false;
    }
    return true;
#endif
}

/* The save hook: writes the configuration to flash and runs with it. The mock
 * also gives the player the new braking, since it has no control task to do
 * it. */
static bool hook_save(void *ctx, const arm_config_t *staged, char *why, size_t size)
{
    (void)ctx;
    if (!config_store_save(staged, why, size)) {
        return false;
    }
#if !CONFIG_BARC_VARIANT_HW
    /* The mock has no control task to take it: STOP's braking is all it uses. */
    player_set_brake_accel(staged->stop_accel);
#endif
    return true;
}

/* The way in that asked for the running test: its lines go there only, from
 * that way's own task (micro-ROS publishes only from the session's). */
#if CONFIG_BARC_VARIANT_HW
static console_say_t s_cal_say;
static void *s_cal_ctx;
#endif

/* The cal hook: hw starts or stops a calibration test in arm_hw.c and
 * remembers which way in asked, to send the lines there; the mock has no arm
 * to calibrate and refuses. */
static bool hook_cal(void *ctx, uint32_t seq, const char *args, char *why, size_t size)
{
#if CONFIG_BARC_VARIANT_HW
    const sink_t *s = ctx;
    if (!arm_hw_cal(seq, args, why, size)) {
        return false;
    }
    if (strncmp(args, "stop", 4) != 0 && strncmp(args, "next", 4) != 0) {
        s_cal_say = s->say;
        s_cal_ctx = s->ctx;
    }
    return true;
#else
    (void)ctx;
    (void)seq;
    (void)args;
    snprintf(why, size, "the mock variant has no arm to calibrate");
    return false;
#endif
}

/* Sends up to eight pending calibration lines per call, if `say` is the way in
 * that asked for the test. Each way in calls it from its own task. */
void console_port_poll(console_say_t say)
{
#if CONFIG_BARC_VARIANT_HW
    if (s_cal_say != say) {
        return;
    }
    uint32_t seq;
    char line[CONSOLE_LINE_MAX + 1];
    for (int n = 0; n < 8 && arm_hw_next_cal_line(&seq, line, sizeof line); n++) {
        say(s_cal_ctx, seq, line);
    }
#else
    (void)say;
#endif
}

/* The last ControlMode order handled: its seq, its result, and a counter of
 * orders handled. */
static uint32_t s_mode_seq;
static uint8_t  s_mode_result = CONTRACT_MODE_NONE;
static volatile uint32_t s_mode_changes;

/* Saves the closed-loop mask to flash through the same hooks as `save`,
 * refused when the flash may not be written now or when the write fails, and
 * keeps the console's staged copy in step. Runs in the micro-ROS session
 * task. */
void console_port_control_mode(uint8_t closed_mask, uint32_t seq)
{
    if (s_lock == NULL || (s_mode_seq != 0 && seq <= s_mode_seq)) {
        return;                                     /* not yet, repeated or older */
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    char why[80];
    uint8_t result;
    arm_config_t c = *config_store_saved();
    for (int j = 0; j < ARM_CONFIG_JOINTS; j++) {
        c.closed_loop[j] = (closed_mask >> j) & 1u;
    }
    if (!hook_may_write(NULL, why, sizeof why)) {
        result = CONTRACT_MODE_REFUSED_ARMED;
    } else if (!hook_save(NULL, &c, why, sizeof why)) {
        result = CONTRACT_MODE_REFUSED_FLASH;
    } else {
        result = CONTRACT_MODE_DONE;
        /* What the console has staged keeps the new modes, or a later save
         * would put the old ones back. */
        arm_config_t *staged = config_store_staged();
        for (int j = 0; j < ARM_CONFIG_JOINTS; j++) {
            staged->closed_loop[j] = c.closed_loop[j];
        }
    }
    s_mode_seq = seq;
    s_mode_result = result;
    s_mode_changes++;
    xSemaphoreGive(s_lock);
    if (result == CONTRACT_MODE_DONE) {
        ESP_LOGI(TAG, "control mode: closed loop mask 0x%02X (seq %lu)", closed_mask,
                 (unsigned long)seq);
    } else {
        ESP_LOGW(TAG, "control mode 0x%02X refused: %s", closed_mask, why);
    }
}

/* The last order's seq and result, for EncoderState. */
void console_port_mode_state(uint32_t *seq, uint8_t *result)
{
    *seq = s_mode_seq;
    *result = s_mode_result;
}

/* Orders handled so far; the session publishes at once when it grows. */
uint32_t console_port_mode_changes(void)
{
    return s_mode_changes;
}

/* The closed-loop mask of the running configuration, bit j for joint j+1. */
uint8_t console_port_closed_configured(void)
{
    arm_config_t c;
    config_store_active(&c);
    uint8_t m = 0;
    for (int j = 0; j < ARM_CONFIG_JOINTS; j++) {
        m |= (uint8_t)((c.closed_loop[j] ? 1u : 0u) << j);
    }
    return m;
}

/* The source hook: where the running configuration was loaded from. */
static const char *hook_source(void *ctx)
{
    (void)ctx;
    return arm_config_load_words(config_store_load_result());
}

/* Creates the lock. Once at boot, before any line. */
void console_port_init(void)
{
    static StaticSemaphore_t buf;
    s_lock = xSemaphoreCreateMutexStatic(&buf);
}

/* Runs one command line through the console with the board's hooks, under the
 * lock, sending the answers to `say`. Safe from any task. */
void console_port_line(uint32_t seq, const char *line, console_say_t say, void *ctx)
{
    if (s_lock == NULL) {
        return;                                     /* before console_port_init */
    }
    sink_t sink = {.say = say, .ctx = ctx};
    const console_t c = {
        .ctx = &sink, .say = hook_say, .version = hook_version, .status = hook_status,
        .may_write = hook_may_write, .save = hook_save, .source = hook_source, .cal = hook_cal,
        .staged = config_store_staged(), .active = config_store_active_ref(),
        .saved = config_store_saved(),
    };
    xSemaphoreTake(s_lock, portMAX_DELAY);
    console_line(&c, seq, line);
    xSemaphoreGive(s_lock);
}

/* ── Plain serial, WiFi mode ─────────────────────────────────────────────── */

/* The serial way out: the line and "\r\n" on UART0. */
static void serial_say(void *ctx, uint32_t seq, const char *line)
{
    (void)ctx;
    (void)seq;
    uart_write_bytes(SERIAL_UART, line, strlen(line));
    uart_write_bytes(SERIAL_UART, "\r\n", 2);
}

/* The serial console task: assembles lines from UART0 (backspace edits, a
 * line ends at CR or LF), runs each one and sends the calibration lines every
 * 20 ms. */
static void serial_task(void *arg)
{
    (void)arg;
    char line[CONSOLE_LINE_MAX + 1];
    size_t n = 0;
    serial_say(NULL, 0, "PCB-Central console (help)");
    for (;;) {
        uint8_t ch;
        console_port_poll(serial_say);          /* a calibration test's lines */
        if (uart_read_bytes(SERIAL_UART, &ch, 1, pdMS_TO_TICKS(20)) != 1) {
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            if (n > 0) {
                line[n] = '\0';
                console_port_line(0, line, serial_say, NULL);
                n = 0;
            }
        } else if (ch == 0x08 || ch == 0x7F) {
            n = n ? n - 1 : 0;                      /* backspace */
        } else if (ch >= 0x20 && ch < 0x7F && n < CONSOLE_LINE_MAX) {
            line[n++] = (char)ch;
        }
    }
}

/* WiFi mode: gets UART0 ready (installed by the USB window or here) at
 * CONFIG_BARC_CONSOLE_BAUD and starts the serial console task. Logs and gives
 * up if it cannot. */
void console_serial_start(void)
{
    /* The USB window left UART0 installed (link_uart.c); otherwise install it. */
    if (!uart_is_driver_installed(SERIAL_UART)) {
        const uart_config_t cfg = {
            .baud_rate = CONFIG_BARC_CONSOLE_BAUD,
            .data_bits = UART_DATA_8_BITS,
            .parity = UART_PARITY_DISABLE,
            .stop_bits = UART_STOP_BITS_1,
            .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
            .source_clk = UART_SCLK_DEFAULT,
        };
        if (uart_driver_install(SERIAL_UART, 512, 512, 0, NULL, 0) != ESP_OK ||
            uart_param_config(SERIAL_UART, &cfg) != ESP_OK) {
            ESP_LOGE(TAG, "UART0 refused: no serial console");
            return;
        }
    } else if (uart_set_baudrate(SERIAL_UART, CONFIG_BARC_CONSOLE_BAUD) != ESP_OK) {
        ESP_LOGE(TAG, "UART0 baud refused: no serial console");
        return;
    }
    if (xTaskCreatePinnedToCore(serial_task, "console", SERIAL_STACK, NULL, SERIAL_PRIO, NULL, 0) !=
        pdPASS) {
        ESP_LOGE(TAG, "no serial console task");
        return;
    }
    ESP_LOGI(TAG, "serial console on the USB (UART0) at %d baud", CONFIG_BARC_CONSOLE_BAUD);
}
