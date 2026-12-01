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

/* WiFi mode: the serial console on UART0 at CONFIG_BARC_CONSOLE_BAUD. */
void console_serial_start(void);

#endif /* BARC_CONSOLE_PORT_H */
