// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * console.c - the central's console (console.h).
 */
#include <ctype.h>
#include <stdio.h>
#include <string.h>

#include "console.h"

#define LINE (CONSOLE_LINE_MAX + 1)

/* Sends one line out through the hook, copied into a buffer of one console
 * line. */
static void say(const console_t *c, uint32_t seq, const char *text)
{
    char line[LINE];
    snprintf(line, sizeof line, "%s", text);
    c->say(c->ctx, seq, line);
}

/* a + b + c into out, cut to size (a console line is cut, never split). */
static void join(char *out, size_t size, const char *a, const char *b, const char *c)
{
    size_t n = 0;
    const char *parts[3] = {a, b, c};
    for (int i = 0; i < 3; i++) {
        for (const char *s = parts[i]; *s && n + 1 < size; s++) {
            out[n++] = *s;
        }
    }
    out[n] = '\0';
}

/* The next word of *p, cut to size; *p moves past it. */
static void word(const char **p, char *out, size_t size)
{
    while (**p && isspace((unsigned char)**p)) {
        (*p)++;
    }
    size_t n = 0;
    while (**p && !isspace((unsigned char)**p)) {
        if (n + 1 < size) {
            out[n++] = **p;
        }
        (*p)++;
    }
    out[n] = '\0';
    while (**p && isspace((unsigned char)**p)) {
        (*p)++;
    }
}

/* Whether a key (all its joints) differs between two configurations. */
static bool key_differs(const arm_config_t *a, const arm_config_t *b, const char *key)
{
    char x[LINE], y[LINE];
    arm_config_get(a, key, x, sizeof x);
    arm_config_get(b, key, y, sizeof y);
    return strcmp(x, y) != 0;
}

/* How many keys differ between what is staged and what is saved. */
static size_t staged_changes(const console_t *c)
{
    size_t n = 0;
    for (size_t i = 0; i < arm_config_key_count(); i++) {
        n += key_differs(c->staged, c->saved, arm_config_key_name(i));
    }
    return n;
}

/* `help`: the commands; `help keys`: every key with its help text and a
 * "(boot)" mark on those that take effect at the next boot. */
static void cmd_help(const console_t *c, uint32_t seq, const char *arg)
{
    if (strcmp(arg, "keys") == 0) {
        for (size_t i = 0; i < arm_config_key_count(); i++) {
            char line[LINE];
            snprintf(line, sizeof line, "%s%s: %s", arm_config_key_name(i),
                     arm_config_key_boot(i) ? " (boot)" : "", arm_config_key_help(i));
            say(c, seq, line);
        }
        return;
    }
    say(c, seq, "commands: help [keys], version, show [config|staged], get KEY[.N],");
    say(c, seq, "  set KEY[.N] VALUES, defaults, discard, save (N: joint 1..6),");
    say(c, seq, "  cal reduction|backlash|step|sweep J ..., cal stop");
}

/* `show`: the arm's state and where the configuration came from; `show
 * config`: every key as it runs; `show staged`: the keys that differ from
 * what is saved. */
static void cmd_show(const console_t *c, uint32_t seq, const char *arg)
{
    char line[LINE];
    if (strcmp(arg, "config") == 0 || strcmp(arg, "staged") == 0) {
        const bool staged = arg[0] == 's';
        size_t shown = 0;
        for (size_t i = 0; i < arm_config_key_count(); i++) {
            const char *key = arm_config_key_name(i);
            if (staged && !key_differs(c->staged, c->saved, key)) {
                continue;
            }
            arm_config_get(staged ? c->staged : c->active, key, line, sizeof line);
            say(c, seq, line);
            shown++;
        }
        if (staged && shown == 0) {
            say(c, seq, "nothing staged");
        }
        return;
    }
    c->status(c->ctx, line, sizeof line);
    say(c, seq, line);
    const size_t n = staged_changes(c);
    snprintf(line, sizeof line, "config: %s; %u key%s staged%s", c->source(c->ctx), (unsigned)n,
             n == 1 ? "" : "s", arm_config_boot_keys_differ(c->saved, c->active)
                                     ? "; boot keys saved, waiting for a boot" : "");
    say(c, seq, line);
}

/* `get KEY`: the key as it runs, and as saved and as staged when those
 * differ. */
static void cmd_get(const console_t *c, uint32_t seq, const char *key)
{
    char line[LINE];
    if (!arm_config_get(c->active, key, line, sizeof line)) {
        snprintf(line, sizeof line, "get %.40s: no such key (help keys)", key);
        say(c, seq, line);
        return;
    }
    say(c, seq, line);
    char saved[LINE], staged[LINE];
    arm_config_get(c->saved, key, saved, sizeof saved);
    if (strcmp(saved, line) != 0) {
        join(line, sizeof line, "saved, at the next boot: ", saved, "");
        say(c, seq, line);
    }
    arm_config_get(c->staged, key, staged, sizeof staged);
    if (strcmp(staged, saved) != 0) {
        join(line, sizeof line, "staged: ", staged, "");
        say(c, seq, line);
    }
}

/* `set KEY[.N] VALUES`: stages a change and shows the staged value, or says
 * why it was refused. Nothing runs until `save`. */
static void cmd_set(const console_t *c, uint32_t seq, const char *key, const char *values)
{
    char line[LINE];
    const arm_config_set_t r = arm_config_set(c->staged, key, values);
    if (r != ARM_CONFIG_SET_OK) {
        snprintf(line, sizeof line, "set %.40s: %s", key, arm_config_set_words(r));
        say(c, seq, line);
        return;
    }
    char got[LINE];
    arm_config_get(c->staged, key, got, sizeof got);
    join(line, sizeof line, "staged: ", got, " (save to apply)");
    say(c, seq, line);
}

/* `save`: writes what is staged to flash and runs with it, after the board
 * says it may write and the staged configuration validates. */
static void cmd_save(const console_t *c, uint32_t seq)
{
    char why[LINE - 20], line[LINE];
    if (!c->may_write(c->ctx, why, sizeof why)) {
        snprintf(line, sizeof line, "save refused: %s", why);
        say(c, seq, line);
        return;
    }
    if (!arm_config_valid(c->staged, why, sizeof why)) {
        snprintf(line, sizeof line, "save refused: %s", why);
        say(c, seq, line);
        return;
    }
    if (!c->save(c->ctx, c->staged, why, sizeof why)) {
        snprintf(line, sizeof line, "save failed: %s", why);
        say(c, seq, line);
        return;
    }
    say(c, seq, arm_config_boot_keys_differ(c->saved, c->active)
                    ? "saved; running with it; boot keys take effect at the next boot"
                    : "saved; running with it");
}

/* Runs one command line and says its answers (see console.h). An empty line
 * is ignored; an unknown command is answered with a hint. */
void console_line(const console_t *c, uint32_t seq, const char *text)
{
    const char *p = text;
    char cmd[16], arg[48];
    word(&p, cmd, sizeof cmd);
    if (strcmp(cmd, "help") == 0) {
        word(&p, arg, sizeof arg);
        cmd_help(c, seq, arg);
    } else if (strcmp(cmd, "version") == 0) {
        char line[LINE];
        snprintf(line, sizeof line, "%s, config layout %u", c->version(c->ctx),
                 (unsigned)ARM_CONFIG_LAYOUT);
        say(c, seq, line);
    } else if (strcmp(cmd, "show") == 0) {
        word(&p, arg, sizeof arg);
        cmd_show(c, seq, arg);
    } else if (strcmp(cmd, "get") == 0) {
        word(&p, arg, sizeof arg);
        cmd_get(c, seq, arg);
    } else if (strcmp(cmd, "set") == 0) {
        word(&p, arg, sizeof arg);
        cmd_set(c, seq, arg, p);
    } else if (strcmp(cmd, "defaults") == 0) {
        arm_config_defaults(c->staged);
        say(c, seq, "staged: the defaults (save to apply)");
    } else if (strcmp(cmd, "discard") == 0) {
        *c->staged = *c->saved;
        say(c, seq, "staged: what is saved (nothing to apply)");
    } else if (strcmp(cmd, "save") == 0) {
        cmd_save(c, seq);
    } else if (strcmp(cmd, "cal") == 0) {
        char why[LINE - 16], line[LINE];
        if (!c->cal(c->ctx, seq, p, why, sizeof why)) {
            snprintf(line, sizeof line, "cal refused: %s", why);
            say(c, seq, line);
        }
    } else if (cmd[0] == '\0') {
        return;                                     /* an empty line */
    } else {
        char line[LINE];
        snprintf(line, sizeof line, "unknown command: %.40s (help)", cmd);
        say(c, seq, line);
    }
}
