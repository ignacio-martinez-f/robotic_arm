// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * link_uart.c - micro-ROS over UART0 (USB mode).
 *
 * WHY
 *   UART0 is wired to the board's USB-UART bridge (CH343), the serial device
 *   the host opens for the agent (serial, at CONFIG_BARC_USB_BAUD). XRCE runs
 *   framed on it, and the log console lives on the chip's USB-Serial-JTAG
 *   port (sdkconfig.defaults) so that nothing but XRCE frames is written to
 *   this UART.
 *
 * WHAT IT OWNS
 *   The UART0 driver, installed when rmw opens the transport and removed when
 *   it closes it (a ping opens and closes it once; a session keeps it open).
 *   In WiFi mode the driver is never opened again, and UART0 is free.
 *
 * The four callbacks follow the custom-transport example of the micro-ROS
 * ESP-IDF component (Apache-2.0).
 */
#include <rmw_microros/rmw_microros.h>
#include <uxr/client/transport.h>

#include "freertos/FreeRTOS.h"
#include "driver/uart.h"
#include "soc/uart_pins.h"
#include "esp_log.h"

#include "link_transports.h"

#define TAG "link_usb"

#define LINK_UART        UART_NUM_0
/* Must match the agent's -b: the rate config/link.env gives the CH343 on
 * BARC's side. Why 921600 and not 115200 is in main/Kconfig.projbuild. */
#define LINK_BAUD        CONFIG_BARC_USB_BAUD
/* Receive ring: a trajectory chunk is about 1.6 KB on the line and the
 * agent sends several back to back; this holds a few while the session
 * loop is busy elsewhere. */
#define LINK_RX_BUFFER   4096
/* Transmit ring: a write returns once the frame is queued here instead of
 * waiting for the UART to shift it out. */
#define LINK_TX_BUFFER   4096

static size_t s_uart_port = LINK_UART;

/* Transport open callback: installs the UART0 driver and its pins unless it
 * is already installed. */
static bool uart_open(struct uxrCustomTransport *transport)
{
    const uart_port_t port = (uart_port_t)(*(size_t *)transport->args);
    const uart_config_t cfg = {
        .baud_rate  = LINK_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_is_driver_installed(port)) {
        return true;
    }
    if (uart_driver_install(port, LINK_RX_BUFFER, LINK_TX_BUFFER, 0, NULL, 0) != ESP_OK) {
        return false;
    }
    /* Explicit UART0 pins: with the console elsewhere nothing else claims
     * them for this UART. */
    if (uart_param_config(port, &cfg) != ESP_OK ||
        uart_set_pin(port, U0TXD_GPIO_NUM, U0RXD_GPIO_NUM,
                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
        uart_driver_delete(port);
        return false;
    }
    return true;
}

/* Transport close callback: removes the UART0 driver. */
static bool uart_close(struct uxrCustomTransport *transport)
{
    const uart_port_t port = (uart_port_t)(*(size_t *)transport->args);
    return uart_driver_delete(port) == ESP_OK;
}

/* Transport write callback: queues `len` bytes for UART0; sets *err on a
 * driver error. */
static size_t uart_write(struct uxrCustomTransport *transport,
                         const uint8_t *buf, size_t len, uint8_t *err)
{
    const uart_port_t port = (uart_port_t)(*(size_t *)transport->args);
    const int n = uart_write_bytes(port, (const char *)buf, len);
    if (n < 0) {
        *err = 1;
        return 0;
    }
    return (size_t)n;
}

/* Transport read callback: waits up to `timeout_ms` for bytes on UART0 (at
 * least one tick when the timeout is not zero); sets *err on a driver
 * error. */
static size_t uart_read(struct uxrCustomTransport *transport,
                        uint8_t *buf, size_t len, int timeout_ms, uint8_t *err)
{
    const uart_port_t port = (uart_port_t)(*(size_t *)transport->args);
    TickType_t ticks = pdMS_TO_TICKS(timeout_ms);
    if (ticks == 0 && timeout_ms > 0) {
        ticks = 1;
    }
    const int n = uart_read_bytes(port, buf, len, ticks);
    if (n < 0) {
        *err = 1;
        return 0;
    }
    return (size_t)n;
}

/* Registers the UART0 callbacks as micro-ROS's custom transport (framed). */
bool link_uart_install(void)
{
    const rmw_ret_t rc = rmw_uros_set_custom_transport(
        true, (void *)&s_uart_port, uart_open, uart_close, uart_write, uart_read);
    if (rc != RMW_RET_OK) {
        ESP_LOGE(TAG, "custom transport rejected (rc=%d)", (int)rc);
        return false;
    }
    ESP_LOGI(TAG, "micro-ROS over UART%d at %d baud", (int)LINK_UART, LINK_BAUD);
    return true;
}
