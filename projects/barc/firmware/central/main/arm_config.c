// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * arm_config.c - the configuration, its flash block and its keys
 * (arm_config.h).
 */
#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "arm_config.h"

#define J ARM_CONFIG_JOINTS

/* ── Defaults ────────────────────────────────────────────────────────────── */

/* Fills *c with the compiled defaults of config/arm_default.h; the emergency
 * brake is the stop braking scaled by ARM_ESTOP_ACCEL_FRACTION. */
void arm_config_defaults(arm_config_t *c)
{
    static const int32_t spr[J] = ARM_STEPS_PER_REV;
    static const double red[J] = ARM_REDUCTION;
    static const int32_t dir[J] = ARM_DIRECTION;
    static const int32_t conn[J] = ARM_DRV_CONN;
    static const double vel[J] = ARM_JOINT_MAX_VEL;
    static const double acc[J] = ARM_JOINT_MAX_ACCEL;
    static const double stop[J] = ARM_STOP_ACCEL;
    static const double estop[J] = ARM_ESTOP_ACCEL;
    static const int32_t on_motor[J] = ARM_ENCODER_ON_MOTOR;
    static const int32_t sign[J] = ARM_ENCODER_SIGN;
    static const double follow[J] = ARM_FOLLOWING_LIMIT_DEG;
    static const int32_t closed[J] = ARM_CLOSED_LOOP;
    static const double kp[J] = ARM_PID_KP;
    static const double ki[J] = ARM_PID_KI;
    static const double kd[J] = ARM_PID_KD;
    static const double bl_up[J] = ARM_BACKLASH_UP_DEG;
    static const double bl_down[J] = ARM_BACKLASH_DOWN_DEG;

    memset(c, 0, sizeof *c);
    for (int j = 0; j < J; j++) {
        c->steps_per_rev[j] = spr[j];
        c->reduction[j] = red[j];
        c->direction[j] = dir[j];
        c->drv_conn[j] = conn[j];
        c->max_vel[j] = vel[j];
        c->max_accel[j] = acc[j];
        c->stop_accel[j] = stop[j];
        c->estop_accel[j] = estop[j] * ARM_ESTOP_ACCEL_FRACTION;
        c->encoder_on_motor[j] = on_motor[j];
        c->encoder_sign[j] = sign[j];
        c->following_limit_deg[j] = follow[j];
        c->closed_loop[j] = closed[j];
        c->pid_kp[j] = kp[j];
        c->pid_ki[j] = ki[j];
        c->pid_kd[j] = kd[j];
        c->backlash_up_deg[j] = bl_up[j];
        c->backlash_down_deg[j] = bl_down[j];
    }
    c->pid_max_correction = ARM_PID_MAX_CORRECTION;
    c->follow_vel_margin = ARM_FOLLOW_VEL_MARGIN;
    c->follow_accel_factor = ARM_FOLLOW_ACCEL_FACTOR;
    c->following_time_ms = ARM_FOLLOWING_TIME_MS;
    c->tilt_warn_deg = ARM_TILT_WARN_DEG;
    c->tilt_critical_deg = ARM_TILT_CRITICAL_DEG;
}

/* ── The keys ────────────────────────────────────────────────────────────── */

/* One configurable key: its name, kind, whether it is per joint or takes
 * effect only at boot, where it lives in arm_config_t (offset), its range
 * (min..max, in the key's unit) and its help text. */
typedef enum { K_INT, K_REAL, K_SIGN } cfg_kind_t;   /* K_SIGN: an int, +1 or -1 */

typedef struct {
    const char *name;
    cfg_kind_t      kind;
    bool        per_joint;
    bool        boot;
    size_t      offset;
    double      min, max;
    const char *help;
} cfg_key_t;

#define OFF(f) offsetof(arm_config_t, f)

/* The table of keys, in the order the console lists them. */
static const cfg_key_t KEYS[] = {
    {"steps_per_rev", K_INT, true, false, OFF(steps_per_rev), 200, 51200,
     "driver pulses per motor turn"},
    {"reduction", K_REAL, true, false, OFF(reduction), 0.1, 1000,
     "motor turns per joint turn"},
    {"direction", K_SIGN, true, false, OFF(direction), -1, 1,
     "+1 or -1: the step direction that turns the joint the URDF's positive way"},
    {"drv_conn", K_INT, true, true, OFF(drv_conn), 0, 5,
     "connector of each joint's driver, 0..5 = M1..M6 (at the next boot)"},
    {"max_vel", K_REAL, true, false, OFF(max_vel), 0.01, 10, "rad/s, the joint's limit"},
    {"max_accel", K_REAL, true, false, OFF(max_accel), 0.01, 50, "rad/s2, the joint's limit"},
    {"stop_accel", K_REAL, true, false, OFF(stop_accel), 0.01, 50,
     "rad/s2, STOP's braking along the path"},
    {"estop_accel", K_REAL, true, false, OFF(estop_accel), 0.01, 50,
     "rad/s2, the emergency brake, each joint on its own"},
    {"follow_vel_margin", K_REAL, false, false, OFF(follow_vel_margin), 1.0, 2.0,
     "times max_vel the step follower may go to catch up"},
    {"follow_accel_factor", K_REAL, false, false, OFF(follow_accel_factor), 1.0, 5.0,
     "times max_accel the step follower may change speed"},
    {"encoder_on_motor", K_INT, true, true, OFF(encoder_on_motor), 0, 1,
     "1: the encoder is on the motor, 0: on the joint (at the next boot)"},
    {"encoder_sign", K_SIGN, true, false, OFF(encoder_sign), -1, 1,
     "+1 or -1: the encoder's counting way against the URDF's"},
    {"following_limit", K_REAL, true, false, OFF(following_limit_deg), 0.5, 90,
     "degrees a joint may be off its order"},
    {"following_time_ms", K_INT, false, false, OFF(following_time_ms), 20, 5000,
     "ms off its order before the silent stop"},
    {"tilt_warn", K_REAL, false, false, OFF(tilt_warn_deg), 0.5, 45,
     "degrees: the arm halts, and arming is refused"},
    {"tilt_critical", K_REAL, false, false, OFF(tilt_critical_deg), 1, 90,
     "degrees: the arm is tipping"},
    {"closed_loop", K_INT, true, false, OFF(closed_loop), 0, 1,
     "1: a PID on the encoder corrects the steps; 0: open loop"},
    {"pid_kp", K_REAL, true, false, OFF(pid_kp), 0, 100, "1/s: rad/s per rad of error"},
    {"pid_ki", K_REAL, true, false, OFF(pid_ki), 0, 1000, "1/s2: rad/s per rad*s of error"},
    {"pid_kd", K_REAL, true, false, OFF(pid_kd), 0, 10, "s: rad/s per rad/s of error"},
    {"pid_max_correction", K_REAL, false, false, OFF(pid_max_correction), 0, 1,
     "the most the PID adds, a fraction of max_vel"},
    {"backlash_up", K_REAL, true, false, OFF(backlash_up_deg), -10, 10,
     "degrees off after approaching going up (compensated)"},
    {"backlash_down", K_REAL, true, false, OFF(backlash_down_deg), -10, 10,
     "degrees off after approaching going down (compensated)"},
};

#define KEY_COUNT (sizeof KEYS / sizeof KEYS[0])

/* Number of keys in the table. */
size_t arm_config_key_count(void)
{
    return KEY_COUNT;
}

/* Name of key i, or NULL. */
const char *arm_config_key_name(size_t i)
{
    return i < KEY_COUNT ? KEYS[i].name : NULL;
}

/* Help text of key i, or NULL. */
const char *arm_config_key_help(size_t i)
{
    return i < KEY_COUNT ? KEYS[i].help : NULL;
}

/* True when key i only takes effect at the next boot. */
bool arm_config_key_boot(size_t i)
{
    return i < KEY_COUNT && KEYS[i].boot;
}

/* Reads one value of key k (joint j, or 0 for a single key) as a double. */
static double read_value(const arm_config_t *c, const cfg_key_t *k, int j)
{
    const uint8_t *base = (const uint8_t *)c + k->offset;
    if (k->kind == K_REAL) {
        return ((const double *)base)[k->per_joint ? j : 0];
    }
    return (double)((const int32_t *)base)[k->per_joint ? j : 0];
}

/* Writes one value of key k (joint j, or 0 for a single key); integers are
 * rounded. */
static void write_value(arm_config_t *c, const cfg_key_t *k, int j, double v)
{
    uint8_t *base = (uint8_t *)c + k->offset;
    if (k->kind == K_REAL) {
        ((double *)base)[k->per_joint ? j : 0] = v;
    } else {
        ((int32_t *)base)[k->per_joint ? j : 0] = (int32_t)lround(v);
    }
}

/* True when v is finite, whole for an integer key, +1 or -1 for a sign key,
 * and inside the key's range. */
static bool in_range(const cfg_key_t *k, double v)
{
    if (!isfinite(v)) {
        return false;
    }
    if (k->kind == K_SIGN) {
        return v == 1.0 || v == -1.0;
    }
    if (k->kind == K_INT && v != floor(v)) {
        return false;
    }
    return v >= k->min && v <= k->max;
}

/* "name" or "name.N": the key and the joint (0-based), -1 for all. */
static const cfg_key_t *find(const char *text, int *joint, bool *bad_joint)
{
    char name[32];
    *joint = -1;
    *bad_joint = false;
    size_t n = strcspn(text, ".");
    if (n == 0 || n >= sizeof name) {
        return NULL;
    }
    memcpy(name, text, n);
    name[n] = '\0';
    const cfg_key_t *k = NULL;
    for (size_t i = 0; i < KEY_COUNT; i++) {
        if (strcmp(KEYS[i].name, name) == 0) {
            k = &KEYS[i];
        }
    }
    if (k && text[n] == '.') {
        char *end;
        long jn = strtol(text + n + 1, &end, 10);
        if (!k->per_joint || *end != '\0' || jn < 1 || jn > J) {
            *bad_joint = true;
        } else {
            *joint = (int)jn - 1;
        }
    }
    return k;
}

/* Formats a value as the console shows it: reals with 6 significant digits,
 * integers plain. */
static int fmt(char *out, size_t size, const cfg_key_t *k, double v)
{
    return k->kind == K_REAL ? snprintf(out, size, "%.6g", v) : snprintf(out, size, "%d", (int)v);
}

/* `get`: writes "key = v1 v2 ..." into out (size bytes); false when the key
 * or the joint is not valid. */
bool arm_config_get(const arm_config_t *c, const char *key, char *out, size_t size)
{
    int joint;
    bool bad_joint;
    const cfg_key_t *k = find(key, &joint, &bad_joint);
    if (!k || bad_joint || size == 0) {
        return false;
    }
    size_t n = 0;
    int w = snprintf(out, size, "%s =", key);
    n = w > 0 ? (size_t)w : 0;
    const int first = joint >= 0 ? joint : 0;
    const int last = joint >= 0 ? joint : (k->per_joint ? J - 1 : 0);
    for (int j = first; j <= last && n + 1 < size; j++) {
        out[n++] = ' ';
        out[n] = '\0';
        w = fmt(out + n, size - n, k, read_value(c, k, j));
        n += w > 0 ? (size_t)w : 0;
    }
    if (n >= size) {
        out[size - 1] = '\0';
    }
    return true;
}

/* `set`: parses the values (separated by spaces or commas), checks the count
 * and each range, and only then writes them; nothing changes on an error. */
arm_config_set_t arm_config_set(arm_config_t *c, const char *key, const char *values)
{
    int joint;
    bool bad_joint;
    const cfg_key_t *k = find(key, &joint, &bad_joint);
    if (!k) {
        return ARM_CONFIG_SET_NO_KEY;
    }
    if (bad_joint) {
        return ARM_CONFIG_SET_NO_JOINT;
    }
    const int want = (k->per_joint && joint < 0) ? J : 1;
    double v[J];
    int got = 0;
    const char *p = values;
    for (;;) {
        while (*p && (isspace((unsigned char)*p) || *p == ',')) {
            p++;
        }
        if (!*p) {
            break;
        }
        char *end;
        const double x = strtod(p, &end);
        if (end == p || got >= want) {
            return ARM_CONFIG_SET_BAD_VALUE;
        }
        v[got++] = x;
        p = end;
    }
    if (got != want) {
        return ARM_CONFIG_SET_BAD_VALUE;
    }
    for (int i = 0; i < got; i++) {
        if (!in_range(k, v[i])) {
            return ARM_CONFIG_SET_RANGE;
        }
    }
    if (want == 1) {
        write_value(c, k, joint < 0 ? 0 : joint, v[0]);
    } else {
        for (int j = 0; j < J; j++) {
            write_value(c, k, j, v[j]);
        }
    }
    return ARM_CONFIG_SET_OK;
}

/* A short text for a `set` result. */
const char *arm_config_set_words(arm_config_set_t r)
{
    switch (r) {
    case ARM_CONFIG_SET_OK:        return "ok";
    case ARM_CONFIG_SET_NO_KEY:    return "no such key";
    case ARM_CONFIG_SET_NO_JOINT:  return "no such joint for that key (key.1 .. key.6)";
    case ARM_CONFIG_SET_BAD_VALUE: return "bad value, or the wrong count of values";
    case ARM_CONFIG_SET_RANGE:     return "out of range";
    }
    return "?";
}

/* True when every value is in range, each connector is used once and
 * tilt_critical is above tilt_warn; otherwise writes the first problem into
 * why. */
bool arm_config_valid(const arm_config_t *c, char *why, size_t size)
{
    for (size_t i = 0; i < KEY_COUNT; i++) {
        const cfg_key_t *k = &KEYS[i];
        for (int j = 0; j < (k->per_joint ? J : 1); j++) {
            if (!in_range(k, read_value(c, k, j))) {
                if (k->per_joint) {
                    snprintf(why, size, "%s.%d out of range", k->name, j + 1);
                } else {
                    snprintf(why, size, "%s out of range", k->name);
                }
                return false;
            }
        }
    }
    unsigned used = 0;
    for (int j = 0; j < J; j++) {
        const unsigned bit = 1u << c->drv_conn[j];
        if (used & bit) {
            snprintf(why, size, "drv_conn: connector M%d used twice", (int)c->drv_conn[j] + 1);
            return false;
        }
        used |= bit;
    }
    if (!(c->tilt_critical_deg > c->tilt_warn_deg)) {
        snprintf(why, size, "tilt_critical must be above tilt_warn");
        return false;
    }
    if (size) {
        why[0] = '\0';
    }
    return true;
}

/* True when a and b differ in a key that waits for a boot. */
bool arm_config_boot_keys_differ(const arm_config_t *a, const arm_config_t *b)
{
    for (size_t i = 0; i < KEY_COUNT; i++) {
        if (!KEYS[i].boot) {
            continue;
        }
        for (int j = 0; j < (KEYS[i].per_joint ? J : 1); j++) {
            if (read_value(a, &KEYS[i], j) != read_value(b, &KEYS[i], j)) {
                return true;
            }
        }
    }
    return false;
}

/* ── The block ───────────────────────────────────────────────────────────── */

/* CRC-32 (IEEE 802.3, reflected, polynomial 0xEDB88320) of len bytes. */
uint32_t arm_config_crc32(const uint8_t *data, size_t len)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

/* Builds the flash block (header and payload) into block; returns its size,
 * or 0 when size is too small. */
size_t arm_config_pack(const arm_config_t *c, uint8_t *block, size_t size)
{
    if (size < ARM_CONFIG_BLOCK_SIZE) {
        return 0;
    }
    arm_config_header_t h = {
        .magic = ARM_CONFIG_MAGIC,
        .layout = ARM_CONFIG_LAYOUT,
        .size = (uint32_t)sizeof(arm_config_t),
        .crc = arm_config_crc32((const uint8_t *)c, sizeof(arm_config_t)),
    };
    memcpy(block, &h, sizeof h);
    memcpy(block + sizeof h, c, sizeof(arm_config_t));
    return ARM_CONFIG_BLOCK_SIZE;
}

/* Checks a block read from flash, in order: length, magic, layout, size,
 * CRC, value ranges. On OK *out is the stored configuration; on anything
 * else it is the defaults. */
arm_config_load_t arm_config_unpack(const uint8_t *block, size_t len, arm_config_t *out)
{
    arm_config_defaults(out);
    if (len == 0) {
        return ARM_CONFIG_NONE;
    }
    if (len < sizeof(arm_config_header_t)) {
        return ARM_CONFIG_BAD_SIZE;
    }
    arm_config_header_t h;
    memcpy(&h, block, sizeof h);
    if (h.magic != ARM_CONFIG_MAGIC) {
        return ARM_CONFIG_BAD_MAGIC;
    }
    if (h.layout != ARM_CONFIG_LAYOUT) {
        return ARM_CONFIG_OLD_LAYOUT;
    }
    if (h.size != sizeof(arm_config_t) || len != ARM_CONFIG_BLOCK_SIZE) {
        return ARM_CONFIG_BAD_SIZE;
    }
    if (arm_config_crc32(block + sizeof h, sizeof(arm_config_t)) != h.crc) {
        return ARM_CONFIG_BAD_CRC;
    }
    arm_config_t c;
    memcpy(&c, block + sizeof h, sizeof c);
    char why[64];
    if (!arm_config_valid(&c, why, sizeof why)) {
        return ARM_CONFIG_INVALID;
    }
    *out = c;
    return ARM_CONFIG_OK;
}

/* A short text for a load result. */
const char *arm_config_load_words(arm_config_load_t r)
{
    switch (r) {
    case ARM_CONFIG_OK:         return "from flash";
    case ARM_CONFIG_NONE:       return "the defaults (nothing saved yet)";
    case ARM_CONFIG_BAD_MAGIC:  return "the defaults: the flash block is not a configuration";
    case ARM_CONFIG_OLD_LAYOUT: return "the defaults: the flash block is of another layout";
    case ARM_CONFIG_BAD_SIZE:   return "the defaults: the flash block has the wrong size";
    case ARM_CONFIG_BAD_CRC:    return "the defaults: the flash block is damaged (CRC)";
    case ARM_CONFIG_INVALID:    return "the defaults: the flash block has a value out of range";
    }
    return "?";
}
