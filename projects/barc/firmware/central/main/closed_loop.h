// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * closed_loop.h - the closed loop and the backlash (PLAN.md, Stage 7;
 * the owner, notas/ideas_futuras.md "Firmware final: PID y frenado").
 * Pure logic: the host tests compile it (test/test_closed_loop.c).
 *
 * HOW THEY FIT
 *   The braking decides the SETPOINT (the player slows its clock along the
 *   path; the emergency brake stops each joint): nothing here changes it.
 *   The step follower (step_follow.c) turns the setpoint into steps in open
 *   loop. On a joint with closed_loop = 1 a PID on the encoder adds a speed
 *   correction to those steps; with closed_loop = 0, or while its encoder
 *   does not read, or without its zero, the joint runs open loop. The
 *   contract with the host (the ring, STOP, ExecStatus) is the same in both.
 *
 * THE PID (one per joint, at the encoders' rate, 50 Hz)
 *   e = reference - measured (rad), the reference being where the steps sent
 *   so far put the joint (pid_reference): the steps, less the PID's own shift
 *   and the backlash lead. Still, that is the setpoint; moving, it leaves
 *   out what the steps have yet to travel, which they travel by themselves.
 *   Against the setpoint, a jump's lag (degrees, for the steps' speed limit)
 *   was read as error and integrated into the shift, and every joint went
 *   30-68 % past a 5 deg step (the owner, 2026-12-08). Now the PID corrects
 *   only what the steps fail to deliver: lost steps, sag, backlash.
 *     correction (rad/s) = kp e + ki S + kd de/dt,
 *   clamped to pid_max_correction x max_vel; S, the integral of e, grows
 *   only while the output is not clamped or the error pulls it back off
 *   the clamp (anti-windup), and everything
 *   starts again from zero whenever the joint goes back to open loop.
 *   Within PID_DEADBAND_COUNTS of the encoder around the setpoint the
 *   correction is 0 and the integral does not grow: the encoder reads in
 *   whole counts (0.088 deg), and without the band the P term chases a
 *   reading that flickers one count either side of the setpoint, the steps
 *   never stop and the arm never reads as at rest (the owner, 2026-12-08:
 *   J5 and J6 dithered and every calibration test was refused). On a joint
 *   whose encoder is on the motor the band is that many motor counts, so
 *   that much over the reduction at the joint.
 *
 * THE BACKLASH (one offset per joint)
 *   The output's error after approaching a position going up is
 *   backlash_up, going down backlash_down (the backlash test). The steps
 *   are aimed at setpoint - that error, by the way the setpoint last moved
 *   (more than BACKLASH_HYSTERESIS_RAD, so a still or trembling setpoint
 *   does not flip it). In closed loop the PID sees the encoder and corrects
 *   what remains.
 */
#ifndef BARC_CLOSED_LOOP_H
#define BARC_CLOSED_LOOP_H

#include <stdbool.h>

#include "arm_config.h"

#define CL_JOINTS ARM_CONFIG_JOINTS

/* A setpoint has to move this much (rad) the other way to flip the backlash. */
#define BACKLASH_HYSTERESIS_RAD 0.0005

/* The PID's deadband, in encoder counts (4096 a turn) around the setpoint. */
#define PID_DEADBAND_COUNTS 1.5
#define PID_ENCODER_COUNTS  4096.0

/* Joint j's deadband, rad at the joint (after closed_loop_configure). */
double pid_deadband(int j);

void closed_loop_configure(const arm_config_t *c);

/* ── The PID ─────────────────────────────────────────────────────────────── */
/* Whether joint j is configured closed. */
bool pid_enabled(int j);
void pid_reset(int j);
/* What the PID compares the encoder with, rad: the steps sent (steps_rad),
 * less the PID's own shift and the backlash lead added to the setpoint. */
double pid_reference(double steps_rad, double shift_rad, double backlash_rad);
/* One update with a new reading: the correction, rad/s. */
double pid_update(int j, double setpoint, double measured, double dt);
/* The last correction (held between readings), rad/s. */
double pid_correction(int j);

/* ── The backlash ────────────────────────────────────────────────────────── */
/* Forget the direction (at the arming): the next motion sets it. */
void backlash_reset(void);
/* The offset to add to joint j's setpoint for its steps, rad, after seeing
 * where the setpoint is now. */
double backlash_offset(int j, double setpoint);

#endif /* BARC_CLOSED_LOOP_H */
