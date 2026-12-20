// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * console_port.h - the console (console.h) on the board: one lock, the
 * variant's hooks, and its two ways in. micro-ROS calls console_port_line
 * from the session (uros_v2.c); in WiFi mode console_serial_start answers
 * the same commands as plain text on the USB (UART0, the CH343), since
 * micro-ROS does not use it then.
 */
#ifndef BARC_CONSOLE_PORT_H
#define BARC_CONSOLE_PORT_H

#include <stdint.h>

/* Where the answers go: one line, without its end of line. */
typedef void (*console_say_t)(void *ctx, uint32_t seq, const char *line);

/* Once at boot, before any line. */
void console_port_init(void);

/* One command line. Safe from any task: one command runs at a time. */
void console_port_line(uint32_t seq, const char *line, console_say_t say, void *ctx);

/* The calibration test's lines (Stage 7), to the way in that asked for it,
 * if `say` is that way's: each way in calls it from its own task. */
void console_port_poll(console_say_t say);

/* ControlMode (contract 3): each joint open or closed loop, saved to flash
 * like `set closed_loop` + `save`, and only when `save` would be allowed
 * (disarmed, at rest). Repeated or older seqs are ignored. */
void console_port_control_mode(uint8_t closed_mask, uint32_t seq);
/* The last order's seq and result (EncoderState), and a counter that grows
 * when one is handled (publish at once). */
void console_port_mode_state(uint32_t *seq, uint8_t *result);
uint32_t console_port_mode_changes(void);
/* The configured closed-loop mask. */
uint8_t console_port_closed_configured(void);

/* WiFi mode: the serial console on UART0 at CONFIG_BARC_CONSOLE_BAUD. */
void console_serial_start(void);

#endif /* BARC_CONSOLE_PORT_H */
