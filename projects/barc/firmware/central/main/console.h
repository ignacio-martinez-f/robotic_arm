// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * console.h - the central's console: one set of commands, two ways in:
 * micro-ROS (~/console_in and ~/console_out, ConsoleLine) and, in WiFi mode,
 * plain serial on the USB (UART0). Pure logic: what depends on the board
 * comes in as hooks, so the host tests run it (test/test_console.c).
 *
 * COMMANDS (one line in, one or more lines out, each at most
 * CONSOLE_LINE_MAX characters, ASCII)
 *   help [keys]           the commands; the configuration's keys
 *   version               the board, its version, the variant, the
 *                         contract, the CAN protocol, the config layout, as
 *                         "PCB-Central 0.1.0 hw, contract 3, CAN 1, config
 *                         layout 2" (the variant is hw or mock)
 *   show [config|staged]  the arm's state and where the configuration came
 *                         from; every key as it runs; what is staged (the
 *                         keys that differ from what is saved)
 *   get KEY[.N]           a key as it runs (and as saved for the next boot,
 *                         and as staged, where they differ)
 *   set KEY[.N] VALUES    stage a change: one joint (.N, 1..6), all six,
 *                         or a single value
 *   defaults              stage the compiled defaults
 *   discard               stage what is saved again (drop the changes)
 *   save                  validate what is staged, write it to flash and
 *                         run with it -- refused while the arm moves (a
 *                         flash write holds the steps back); keys marked
 *                         "boot" take effect at the next boot
 *   cal ...               a calibration test (cal_profile.h): reduction,
 *                         backlash, step, sweep, stop; its samples are
 *                         streamed as "cal ..." lines with the same seq
 */
#ifndef BARC_CONSOLE_H
#define BARC_CONSOLE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "arm_config.h"

/* ConsoleLine.MAX_LENGTH: one line out, without its terminator. */
#define CONSOLE_LINE_MAX 96

/* The console's view of the board: the way out and the board's answers as
 * hooks, and the three copies of the configuration it works on. console_port.c
 * fills it for the board, the host tests for themselves. */
typedef struct {
    void *ctx;
    /* One line out, answering the command with this seq. */
    void (*say)(void *ctx, uint32_t seq, const char *line);
    /* The start of the `version` line, "PCB-Central 0.1.0 hw, contract 3,
     * CAN 1"; the console adds ", config layout N". */
    const char *(*version)(void *ctx);
    /* One line: the arm's state (show). */
    void (*status)(void *ctx, char *out, size_t size);
    /* Whether the flash may be written now; if not, why. */
    bool (*may_write)(void *ctx, char *why, size_t size);
    /* Write `staged` to flash and run with it; false and why on failure. */
    bool (*save)(void *ctx, const arm_config_t *staged, char *why, size_t size);
    /* Where the running configuration came from (arm_config_load_words). */
    const char *(*source)(void *ctx);
    /* `cal ARGS`: start or stop a calibration test; the samples follow later
     * with this seq. False, and why, when refused. */
    bool (*cal)(void *ctx, uint32_t seq, const char *args, char *why, size_t size);

    arm_config_t       *staged;   /* what the console edits */
    const arm_config_t *active;   /* what runs */
    const arm_config_t *saved;    /* what is in flash (the defaults if nothing is) */
} console_t;

/* One command line, with the seq its answers carry. */
void console_line(const console_t *c, uint32_t seq, const char *line);

#endif /* BARC_CONSOLE_H */
