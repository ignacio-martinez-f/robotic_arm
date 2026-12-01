/*
 * console_port.c - the console on the board (console_port.h).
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

static SemaphoreHandle_t s_lock;

/* ── The hooks ───────────────────────────────────────────────────────────── */

typedef struct {
    console_say_t say;
    void *ctx;
} sink_t;

static void hook_say(void *ctx, uint32_t seq, const char *line)
{
    const sink_t *s = ctx;
    s->say(s->ctx, seq, line);
}

static const char *hook_version(void *ctx)
{
    (void)ctx;
    static char text[80];
    snprintf(text, sizeof text, "PCB-Central %s " VARIANT_NAME ", contract %d, CAN %u",
             esp_app_get_description()->version, CONTRACT_VERSION, (unsigned)CAN_VERSION);
    return text;
}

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

static bool hook_may_write(void *ctx, char *why, size_t size)
{
    (void)ctx;
#if CONFIG_BARC_VARIANT_HW
    return arm_hw_may_write_flash(why, size);
#else
    player_status_t st;
    player_status(&st);
    if (drives_ordered() == CONTRACT_DRIVES_ALL) {
        snprintf(why, size, "the arm is armed: disarm it first");
        return false;
    }
    if (st.state == CONTRACT_STATE_PLAYING || st.state == CONTRACT_STATE_STOPPING) {
        snprintf(why, size, "the arm is moving");
        return false;
    }
    return true;
#endif
}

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

static bool hook_cal(void *ctx, uint32_t seq, const char *args, char *why, size_t size)
{
#if CONFIG_BARC_VARIANT_HW
    const sink_t *s = ctx;
    if (!arm_hw_cal(seq, args, why, size)) {
        return false;
    }
    if (strncmp(args, "stop", 4) != 0) {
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

static const char *hook_source(void *ctx)
{
    (void)ctx;
    return arm_config_load_words(config_store_load_result());
}

void console_port_init(void)
{
    static StaticSemaphore_t buf;
    s_lock = xSemaphoreCreateMutexStatic(&buf);
}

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

static void serial_say(void *ctx, uint32_t seq, const char *line)
{
    (void)ctx;
    (void)seq;
    uart_write_bytes(SERIAL_UART, line, strlen(line));
    uart_write_bytes(SERIAL_UART, "\r\n", 2);
}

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
