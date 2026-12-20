// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * arm_config.h - the arm's configuration: the compiled defaults
 * (config/arm_default.h), the block kept in flash, and the keys the console
 * reads and writes (PLAN.md, "Configuration", Stage 6). Pure logic: the host
 * tests compile it (test/test_arm_config.c).
 *
 * THREE COPIES
 *   defaults  arm_default.h, versioned in git;
 *   active    what the firmware runs with: the flash block at boot if it is
 *             good, else the defaults;
 *   staged    what the console edits (`set`, `defaults`): nothing changes
 *             until `save`, which validates it, writes it to flash and makes
 *             it the active one -- only with the arm disarmed and at rest.
 *   Keys marked BOOT (which connector each driver is on, where each encoder
 *   is mounted) are saved like the rest but take effect at the next boot.
 *
 * THE FLASH BLOCK
 *   A header (magic, layout version, payload size, CRC-32) and the payload,
 *   the arm_config_t of this layout. No block at all (a new board) is not a
 *   fault: the defaults are the configuration. A block whose CRC fails, or
 *   of another layout (an older firmware wrote it), or whose values are out
 *   of range, is NOT used: the defaults run, and the arming checklist fails
 *   CHECK_CONFIG until a configuration is saved again (PLAN.md). A new
 *   field is a new ARM_CONFIG_LAYOUT (layout 2, Stage 7: the PID, the closed
 *   loop and the backlash).
 */
#ifndef BARC_ARM_CONFIG_H
#define BARC_ARM_CONFIG_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "arm_default.h"

#define ARM_CONFIG_JOINTS ARM_JOINT_COUNT
#define ARM_CONFIG_MAGIC  0x43524142u       /* "BARC", little endian */
#define ARM_CONFIG_LAYOUT 2u       /* 2: the closed loop and the backlash (Stage 7) */

typedef struct {
    /* the drivers and the motion */
    int32_t steps_per_rev[ARM_CONFIG_JOINTS];
    double  reduction[ARM_CONFIG_JOINTS];
    int32_t direction[ARM_CONFIG_JOINTS];       /* +1 or -1 */
    int32_t drv_conn[ARM_CONFIG_JOINTS];        /* 0..5 = M1..M6, BOOT */
    double  max_vel[ARM_CONFIG_JOINTS];         /* rad/s */
    double  max_accel[ARM_CONFIG_JOINTS];       /* rad/s^2 */
    double  stop_accel[ARM_CONFIG_JOINTS];      /* rad/s^2, STOP along the path */
    double  estop_accel[ARM_CONFIG_JOINTS];     /* rad/s^2, the emergency brake */
    double  follow_vel_margin;
    double  follow_accel_factor;
    /* the encoders */
    int32_t encoder_on_motor[ARM_CONFIG_JOINTS]; /* 0 or 1, BOOT */
    int32_t encoder_sign[ARM_CONFIG_JOINTS];     /* +1 or -1 */
    double  following_limit_deg[ARM_CONFIG_JOINTS]; /* degrees */
    int32_t following_time_ms;
    /* the tilt */
    double  tilt_warn_deg;
    double  tilt_critical_deg;
    /* the closed loop and the backlash (layout 2) */
    int32_t closed_loop[ARM_CONFIG_JOINTS];     /* 0 open, 1 closed */
    double  pid_kp[ARM_CONFIG_JOINTS];          /* 1/s */
    double  pid_ki[ARM_CONFIG_JOINTS];          /* 1/s^2 */
    double  pid_kd[ARM_CONFIG_JOINTS];          /* s */
    double  pid_max_correction;                 /* fraction of max_vel */
    double  backlash_up_deg[ARM_CONFIG_JOINTS];
    double  backlash_down_deg[ARM_CONFIG_JOINTS];
} arm_config_t;

/* The header before the payload in flash. */
typedef struct {
    uint32_t magic;
    uint32_t layout;
    uint32_t size;          /* sizeof(arm_config_t) of that layout */
    uint32_t crc;           /* CRC-32 (IEEE) of the payload */
} arm_config_header_t;

#define ARM_CONFIG_BLOCK_SIZE (sizeof(arm_config_header_t) + sizeof(arm_config_t))

typedef enum {
    ARM_CONFIG_OK,          /* a good block: use it */
    ARM_CONFIG_NONE,        /* no block (len 0): the defaults, not a fault */
    ARM_CONFIG_BAD_MAGIC,   /* not a configuration */
    ARM_CONFIG_OLD_LAYOUT,  /* another layout version */
    ARM_CONFIG_BAD_SIZE,
    ARM_CONFIG_BAD_CRC,
    ARM_CONFIG_INVALID,     /* read whole, but a value is out of range */
} arm_config_load_t;

void arm_config_defaults(arm_config_t *c);

/* Whether every value is in range (and drv_conn uses each connector once);
 * on false, `why` says the first that is not. */
bool arm_config_valid(const arm_config_t *c, char *why, size_t size);

/* The block to write: returns its size (ARM_CONFIG_BLOCK_SIZE). */
size_t arm_config_pack(const arm_config_t *c, uint8_t *block, size_t size);

/* A block read from flash (len 0: none). On anything but ARM_CONFIG_OK
 * `out` is the defaults. */
arm_config_load_t arm_config_unpack(const uint8_t *block, size_t len, arm_config_t *out);
const char *arm_config_load_words(arm_config_load_t r);

uint32_t arm_config_crc32(const uint8_t *data, size_t len);

/* ── The keys ───────────────────────────────────────────────────────────── */

typedef enum {
    ARM_CONFIG_SET_OK,
    ARM_CONFIG_SET_NO_KEY,      /* no such key */
    ARM_CONFIG_SET_NO_JOINT,    /* the joint is not 1..6, or the key is not per joint */
    ARM_CONFIG_SET_BAD_VALUE,   /* not a number, or the wrong count of them */
    ARM_CONFIG_SET_RANGE,       /* out of the key's range */
} arm_config_set_t;

/* How many keys, and the i-th: its name, unit and help (for `help` and
 * `show`), whether it is per joint and whether it waits for a boot. */
size_t arm_config_key_count(void);
const char *arm_config_key_name(size_t i);
const char *arm_config_key_help(size_t i);
bool arm_config_key_boot(size_t i);

/* `get`: "key" (all six for a per-joint key) or "key.N" (joint N, 1..6).
 * Writes "key = v1 v2 ..." to out; false when the key does not exist. */
bool arm_config_get(const arm_config_t *c, const char *key, char *out, size_t size);

/* `set`: "key.N value" for one joint, "key v1 v2 v3 v4 v5 v6" for all of a
 * per-joint key, "key value" for a single one. Values in the key's units,
 * checked against its range; on any error nothing changes. */
arm_config_set_t arm_config_set(arm_config_t *c, const char *key, const char *values);
const char *arm_config_set_words(arm_config_set_t r);

/* Whether two configurations differ in a key that waits for a boot. */
bool arm_config_boot_keys_differ(const arm_config_t *a, const arm_config_t *b);

#endif /* BARC_ARM_CONFIG_H */
