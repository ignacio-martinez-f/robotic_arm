// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * test_console.c - the central's console (central/main/console.c), with a
 * board that records the lines and saves to memory.
 */
#include <string.h>

#include "console.h"
#include "test_util.h"

static char lines[64][CONSOLE_LINE_MAX + 1];
static int  nlines;
static bool armed;
static int  saves;
static arm_config_t staged, active, saved;

static void say(void *ctx, uint32_t seq, const char *line)
{
    (void)ctx;
    CHECK(seq == 7);
    CHECK(strlen(line) <= CONSOLE_LINE_MAX);
    if (nlines < 64) {
        strcpy(lines[nlines++], line);
    }
}

static const char *version(void *ctx)
{
    (void)ctx;
    return "PCB-Central 0.1.0 hw, contract 2, CAN 1";
}

static void status(void *ctx, char *out, size_t size)
{
    (void)ctx;
    snprintf(out, size, "hold link up stop 0");
}

static bool may_write(void *ctx, char *why, size_t size)
{
    (void)ctx;
    if (armed) {
        snprintf(why, size, "the arm is armed");
    }
    return !armed;
}

static bool save(void *ctx, const arm_config_t *s, char *why, size_t size)
{
    (void)ctx;
    (void)why;
    (void)size;
    saves++;
    saved = *s;
    /* The boot keys keep running as they booted. */
    const arm_config_t boot = active;
    active = *s;
    memcpy(active.drv_conn, boot.drv_conn, sizeof active.drv_conn);
    memcpy(active.encoder_on_motor, boot.encoder_on_motor, sizeof active.encoder_on_motor);
    return true;
}

static const char *source(void *ctx)
{
    (void)ctx;
    return "the defaults (nothing saved yet)";
}

static char cal_args[64];

static bool cal(void *ctx, uint32_t seq, const char *args, char *why, size_t size)
{
    (void)ctx;
    (void)seq;
    snprintf(cal_args, sizeof cal_args, "%s", args);
    if (armed) {
        return true;
    }
    snprintf(why, size, "arm it first");
    return false;
}

static const console_t C = {
    .ctx = NULL, .say = say, .version = version, .status = status, .may_write = may_write,
    .save = save, .source = source, .cal = cal, .staged = &staged, .active = &active, .saved = &saved,
};

static void run(const char *cmd)
{
    nlines = 0;
    console_line(&C, 7, cmd);
}

static bool said(const char *text)
{
    for (int i = 0; i < nlines; i++) {
        if (strstr(lines[i], text)) {
            return true;
        }
    }
    fprintf(stderr, "  not said: \"%s\" (%d lines)\n", text, nlines);
    for (int i = 0; i < nlines; i++) {
        fprintf(stderr, "    %s\n", lines[i]);
    }
    return false;
}

static void reset(void)
{
    arm_config_defaults(&active);
    saved = staged = active;
    armed = false;
    saves = 0;
}

static void test_help_and_version(void)
{
    reset();
    run("help");
    CHECK(nlines == 3 && said("set KEY[.N] VALUES") && said("cal stop"));
    run("help keys");
    CHECK(nlines == (int)arm_config_key_count());
    CHECK(said("drv_conn (boot): connector"));
    run("version");
    CHECK(said("contract 2, CAN 1, config layout 2"));
    run("");
    CHECK(nlines == 0);
    run("fly");
    CHECK(said("unknown command: fly (help)"));
}

static void test_set_get_save(void)
{
    reset();
    run("set direction.3 -1");
    CHECK(said("staged: direction.3 = -1 (save to apply)"));
    CHECK(active.direction[2] == 1);                 /* nothing runs before save */
    run("get direction");
    CHECK(nlines == 2 && said("direction = 1 1 1 1 1 1") && said("staged: direction = 1 1 -1"));
    run("show");
    CHECK(said("hold link up") && said("1 key staged"));
    run("show staged");
    CHECK(nlines == 1 && said("direction = 1 1 -1 1 1 1"));
    run("save");
    CHECK(said("saved; running with it") && saves == 1);
    CHECK(active.direction[2] == -1 && saved.direction[2] == -1);
    run("show staged");
    CHECK(said("nothing staged"));
}

static void test_refusals(void)
{
    reset();
    run("set nothing 1");
    CHECK(said("set nothing: no such key"));
    run("set direction.3 2");
    CHECK(said("out of range"));
    run("get tilt_warn.2");
    CHECK(said("no such key"));
    run("set direction.3 -1");
    armed = true;
    run("save");
    CHECK(said("save refused: the arm is armed") && saves == 0);
    armed = false;
    run("set drv_conn.1 4");                         /* M5 twice */
    run("save");
    CHECK(said("save refused: drv_conn: connector M5 used twice") && saves == 0);
    run("discard");
    CHECK(said("staged: what is saved"));
    CHECK(memcmp(&staged, &saved, sizeof staged) == 0);
}

static void test_boot_keys_and_defaults(void)
{
    reset();
    run("set drv_conn 0 1 2 3 4 5");
    run("save");
    CHECK(said("boot keys take effect at the next boot"));
    CHECK(active.drv_conn[0] == 5 && saved.drv_conn[0] == 0);
    run("show");
    CHECK(said("boot keys saved, waiting for a boot"));
    run("set tilt_warn 9");
    run("defaults");
    CHECK(said("staged: the defaults"));
    CHECK(staged.tilt_warn_deg == ARM_TILT_WARN_DEG && staged.drv_conn[0] == 5);
    run("show config");
    CHECK(nlines == (int)arm_config_key_count());
}

static void test_cal(void)
{
    reset();
    run("cal step 2 5");
    CHECK(said("cal refused: arm it first") && strcmp(cal_args, "step 2 5") == 0);
    armed = true;
    run("cal step 2 5");
    CHECK(nlines == 0);                             /* the samples come later */
}

int main(void)
{
    test_cal();
    test_help_and_version();
    test_set_get_save();
    test_refusals();
    test_boot_keys_and_defaults();
    return TEST_RESULT();
}
