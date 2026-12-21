// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * joint_unwrap.h - from the node's encoder words to joint angles. Pure logic: the host tests compile it (test/test_joint_unwrap.c).
 *
 * The node sends each encoder's angle minus its zero, wrapped to one turn
 * (0..4095, can_protocol.h). Then:
 *   - an encoder on the joint's output (J1, J2, J3, J5) is the joint angle
 *     itself, taken in [-pi, pi);
 *   - an encoder on the motor (J4, J6; ARM_ENCODER_ON_MOTOR) turns many
 *     times per joint turn: the central counts its turns (each new word
 *     taken as the nearest to the last, so it must not move half a motor
 *     turn between two reads: at 50 Hz that is 25 motor turns a second) and
 *     divides by the reduction.
 *
 * THE TURNS OF A MOTOR-SIDE JOINT (J4, J6) SURVIVE A POWER CYCLE: arm_hw.c
 * saves the continuous count (unwrap_count) in the central's flash when the
 * arm is still and the count has moved more than a quarter turn from the one
 * saved (not on every turn: flash wears; and the restore only needs it
 * within half a turn), and gives it back at boot (unwrap_restore); the first word after
 * boot is then taken as the nearest to that count. Moved by hand more than
 * half a motor turn while off, the joint is off by whole motor turns (13.4 deg each on J4):
 * the following monitor stops it at its first move (STOP_FOLLOWING), and
 * the zero is set again. A lost read that hid half a turn is caught the
 * same way.
 *
 * A word with the magnet out of range, or a joint not in the frame's valid
 * bits, leaves the joint not reading (unwrap_valid false) until a good one.
 */
#ifndef BARC_JOINT_UNWRAP_H
#define BARC_JOINT_UNWRAP_H

#include <stdbool.h>
#include <stdint.h>

#include "arm_config.h"

/* Start with nothing read, mounted as the configuration `c` says. */
void unwrap_init(const arm_config_t *c);
/* A new configuration `c` saved: the signs and reductions change, the counts
 * and the mounting stay (encoder_on_motor waits for a boot). */
void unwrap_configure(const arm_config_t *c);

/* The count `saved_count` saved before the last power cycle for joint `j`
 * (0-based, a motor-side joint): the next good word is taken as the nearest
 * to it. */
void unwrap_restore(int j, int32_t saved_count);

/* A word from CAN (CAN_ANGLES_*) for joint `j`: `raw` with its magnet bit,
 * `valid` the frame's valid bit for that joint. */
void unwrap_update(int j, uint16_t raw, bool valid);

/* The node set a zero for joint `j` (EVENT ZERO_DONE): its count starts again
 * from the next word, with no turns. */
void unwrap_zeroed(int j);

/* Whether joint `j` reads. */
bool unwrap_valid(int j);

/* Bit j set: joint j reads. */
uint8_t unwrap_valid_mask(void);

/* Joint `j`'s angle [rad], URDF's way (ARM_ENCODER_SIGN applied). */
double unwrap_joint_rad(int j);

/* Joint `j`'s continuous encoder count (4096 a turn), to save. */
int32_t unwrap_count(int j);

/* Whether the count changed since unwrap_mark_saved. Used by the host tests
 * only. */
bool unwrap_dirty(int j);

/* The count was saved: clears the changed flag. */
void unwrap_mark_saved(int j);

#endif /* BARC_JOINT_UNWRAP_H */
