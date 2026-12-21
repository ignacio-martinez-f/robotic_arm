// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * joint_unwrap.c - encoder words to joint angles (joint_unwrap.h).
 */
#include "joint_unwrap.h"

#include "can_protocol.h"

#define TWO_PI 6.283185307179586
#define COUNTS ((int32_t)CAN_ANGLE_COUNTS)
#define HALF   (COUNTS / 2)

/* Per joint: the mounting, the sign and the reduction, from the configuration. */
static int    ON_MOTOR[ARM_JOINT_COUNT];
static int    SIGN[ARM_JOINT_COUNT];
static double RED[ARM_JOINT_COUNT];

/* Per joint: the reading state. */
static struct {
    bool    valid;      /* the last word read */
    bool    seeded;     /* `count` stands for something */
    bool    hint;       /* `count` is a restored one: snap the first word to it */
    int32_t count;      /* continuous counts (one turn on output joints) */
    uint16_t last;      /* the last good word, 0..4095 */
    bool    dirty;
} U[ARM_JOINT_COUNT];

/* Takes the signs and the reductions. */
void unwrap_configure(const arm_config_t *c)
{
    for (int j = 0; j < ARM_JOINT_COUNT; j++) {
        SIGN[j] = c->encoder_sign[j];
        RED[j] = c->reduction[j];
    }
}

/* Takes the mounting and the configuration; every joint starts unread. */
void unwrap_init(const arm_config_t *c)
{
    for (int j = 0; j < ARM_JOINT_COUNT; j++) {
        ON_MOTOR[j] = c->encoder_on_motor[j];
    }
    unwrap_configure(c);
    for (int j = 0; j < ARM_JOINT_COUNT; j++) {
        U[j].valid = false;
        U[j].seeded = false;
        U[j].hint = false;
        U[j].count = 0;
        U[j].last = 0;
        U[j].dirty = false;
    }
}

/* Seeds the count with the one saved in flash and marks it as a hint. */
void unwrap_restore(int j, int32_t saved_count)
{
    U[j].count = saved_count;
    U[j].seeded = true;
    U[j].hint = true;
    U[j].dirty = false;
}

/* The difference b - a of two words, wrapped to [-HALF, HALF). */
static int32_t wrap_delta(int32_t a, int32_t b)
{
    int32_t d = (b - a) % COUNTS;
    if (d < -HALF) {
        d += COUNTS;
    } else if (d >= HALF) {
        d -= COUNTS;
    }
    return d;
}

/* The count with this word nearest to `near`. */
static int32_t nearest(int32_t near, int32_t word)
{
    return near + wrap_delta(((near % COUNTS) + COUNTS) % COUNTS, word);
}

/* Takes one word: an output-side joint is the word centred on zero; a
 * motor-side one adds the wrapped difference to its last word, or snaps to
 * the restored count the first time. */
void unwrap_update(int j, uint16_t raw, bool valid)
{
    if (!valid || (raw & CAN_ANGLE_MAGNET_BAD)) {
        U[j].valid = false;
        return;
    }
    const int32_t word = (int32_t)(raw & CAN_ANGLE_MASK);
    int32_t count;
    if (!ON_MOTOR[j]) {
        /* On the output: one turn, centred on zero. */
        count = word >= HALF ? word - COUNTS : word;
    } else if (U[j].hint) {
        count = nearest(U[j].count, word);
        U[j].hint = false;
    } else if (U[j].seeded) {
        count = U[j].count + wrap_delta(U[j].last, word);
    } else {
        count = word >= HALF ? word - COUNTS : word;
    }
    if (count != U[j].count || !U[j].seeded) {
        U[j].dirty = true;
    }
    U[j].count = count;
    U[j].last = (uint16_t)word;
    U[j].seeded = true;
    U[j].valid = true;
}

/* Forgets the count: the next word starts it again. */
void unwrap_zeroed(int j)
{
    U[j].seeded = false;
    U[j].hint = false;
    U[j].valid = false;
    U[j].count = 0;
    U[j].dirty = true;
}

/* Whether joint `j` reads. */
bool unwrap_valid(int j)
{
    return U[j].valid;
}

/* One bit per joint that reads. */
uint8_t unwrap_valid_mask(void)
{
    uint8_t m = 0;
    for (int j = 0; j < ARM_JOINT_COUNT; j++) {
        if (U[j].valid) {
            m |= (uint8_t)(1u << j);
        }
    }
    return m;
}

/* The count as a joint angle: turns of the encoder, over the reduction when
 * it is on the motor, with the sign. */
double unwrap_joint_rad(int j)
{
    double rad = (double)U[j].count * TWO_PI / (double)COUNTS;
    if (ON_MOTOR[j]) {
        rad /= RED[j];
    }
    return SIGN[j] < 0 ? -rad : rad;
}

/* The continuous count of joint `j`. */
int32_t unwrap_count(int j)
{
    return U[j].count;
}

/* Whether the count changed since it was marked saved. */
bool unwrap_dirty(int j)
{
    return U[j].dirty;
}

/* Clears the changed flag. */
void unwrap_mark_saved(int j)
{
    U[j].dirty = false;
}
