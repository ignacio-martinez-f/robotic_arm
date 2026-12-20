// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * arm_default.h - the per-arm default configuration, compiled in.
 *
 * PLAN.md, "Configuration": the defaults live here, versioned in git, and a
 * flash block written from the console overrides them without recompiling
 * (Stage 6). The values arrive with the stages that use them: the
 * reductions, directions, DRV_CONN and J4's reduction with the step
 * generator (Stage 5), the emergency deceleration and the timeouts with the
 * stops (Stage 5), the PID gains and backlash with calibration (Stage 7).
 *
 * Pure C, no board header: the host tests compile it too.
 */
#ifndef BARC_ARM_DEFAULT_H
#define BARC_ARM_DEFAULT_H

/* joint_1 .. joint_6, the order of every array in the contract. */
#define ARM_JOINT_COUNT 6

/* The trajectory STOP's braking along the path, rad/s^2, per joint: 90 % of
 * max_acceleration in BARC's barc_moveit_config/config/joint_limits.yaml
 * (2.0, 1.0, 1.0, 2.0, 2.25, 2.0), the limits studied for the arm, and
 * never the limit itself. A stop takes as long as these allow and no less:
 * there is no fixed ramp (arm_interfaces/README.md, "The flow").
 * THIS TABLE MUST FOLLOW THAT FILE; test/test_player.c checks it is 90 %. */
#define ARM_JOINT_MAX_ACCEL { 2.0, 1.0, 1.0, 2.0, 2.25, 2.0 }
#define ARM_STOP_ACCEL_FRACTION 0.90
#define ARM_STOP_ACCEL { 1.80, 0.90, 0.90, 1.80, 2.025, 1.80 }

/* ── Stage 5: the arm itself ────────────────────────────────────────────── */

/* The emergency stop's braking, each joint on its own, rad/s^2: 100 % of
 * joint_limits.yaml by default (PLAN.md, decision 4). */
#define ARM_ESTOP_ACCEL_FRACTION 1.00
#define ARM_ESTOP_ACCEL { 2.0, 1.0, 1.0, 2.0, 2.25, 2.0 }

/* max_velocity of joint_limits.yaml, rad/s (20 rpm; J4 a touch more). */
#define ARM_JOINT_MAX_VEL { 2.0944, 2.0944, 2.0944, 2.1061, 2.0944, 2.0944 }

/* The drivers: pulses per motor turn (DM542 on J1..J5, DM556 on J6): 1600
 * on J1..J4; 6400 on J5 and J6 since 2026-12-09 (at 1600 one step of these
 * near-direct joints, 0.146 and 0.225 deg, was wider than the PID's
 * deadband and they trembled). Then the reduction between motor and joint.
 * J4's PG27 is 26 + 103/121 exactly, never 26.85
 * (TRABAJO_FUTURO_PCB_CENTRAL.md). */
/* Measured 2026-12-08: J1 pulleys 30T -> 44T, 44/30 (it was 1.5); J2 and J3
 * by cal reduction on the arm (each its own: the EG23-G20 and the belt give
 * 17.85 and 19.32, not 20); J5 pulleys 22T -> 34T, 34/22 (it was 1.5). */
#define ARM_STEPS_PER_REV { 1600, 1600, 1600, 1600, 6400, 6400 }
#define ARM_REDUCTION { 44.0 / 30.0, 17.85, 19.32, 26.0 + 103.0 / 121.0, 34.0 / 22.0, 1.0 }

/* +1 or -1: the motor's step direction that turns the joint the URDF's
 * positive way. NOT MEASURED: +1 until the first flash, which checks each
 * joint (and Stage 6's console sets it without recompiling). A hint:
 * t2_lazo_abierto inverted DIR on J3 and J6 ("+ = CW looking at the
 * shaft"), so those two may well end up -1. */
#define ARM_DIRECTION { 1, 1, 1, 1, 1, 1 }

/* Which connector M1..M6 (0-based) each joint's driver is on: the cables are
 * reversed on this board, D1->M6 ... D6->M1. */
#define ARM_DRV_CONN { 5, 4, 3, 2, 1, 0 }

/* The step follower (open loop): how far past the joint's velocity limit it
 * may go to catch up with the trajectory, and how hard it may change speed
 * (times the joint's acceleration limit; the trajectory itself already
 * respects the limits, this only guards against a jump). */
#define ARM_FOLLOW_VEL_MARGIN 1.10
#define ARM_FOLLOW_ACCEL_FACTOR 2.0

/* The encoders: on the joint's output for J1, J2, J3, J5; on the motor for
 * J4 and J6 (PLAN.md, "The boards"). Sign +1 or -1: the encoder's counting
 * way against the URDF's positive one. NOT MEASURED: +1 until calibrated. */
#define ARM_ENCODER_ON_MOTOR { 0, 0, 0, 1, 0, 1 }
#define ARM_ENCODER_SIGN { 1, 1, 1, 1, 1, 1 }

/* A joint that does not follow (the owner, 2026-11-30): the commanded and
 * the measured angle of a joint apart by more than this for this long, on
 * a joint whose zero is saved, is a silent stop (STOP_FOLLOWING). */
#define ARM_FOLLOWING_LIMIT_DEG { 5.0, 5.0, 5.0, 5.0, 5.0, 5.0 }
#define ARM_FOLLOWING_TIME_MS 200

/* Silences (PLAN.md, decision 5): the host or the CAN bus silent this long
 * is a silent stop. */
#define ARM_SILENCE_MS 3000

/* The tilt's limits, degrees from the reference: past WARN the arm halts
 * (FAULT_TILT_WARN), past CRITICAL it is tipping (FAULT_TILT_CRITICAL); the
 * arming checklist fails past WARN. Raised from 5 / 15 by the owner on
 * 2026-12-14: the table shaking and the arm's own swings tripped them on the
 * built arm (calibration/2026-12-07.md, 2026-12-08.md). */
#define ARM_TILT_WARN_DEG 10.0
#define ARM_TILT_CRITICAL_DEG 25.0

/* ── Stage 7: the closed loop and the backlash ──────────────────────────── */

/* Per joint: 1 closes the loop on the encoder (a PID on the angle adds a
 * speed correction to the step follower), 0 runs open loop with the same
 * braking (the owner: both, selectable). Open until the PID is calibrated. */
#define ARM_CLOSED_LOOP { 0, 0, 0, 0, 0, 0 }

/* The PID per joint, on the angle error (rad) to a speed correction
 * (rad/s): kp 1/s, ki 1/s^2, kd s. NOT CALIBRATED: a gentle proportional
 * start, to be set from the step tests (tools/cal_analyze.py). */
#define ARM_PID_KP { 2.0, 2.0, 2.0, 2.0, 2.0, 2.0 }
#define ARM_PID_KI { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }
#define ARM_PID_KD { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }

/* The most the PID may add, as a fraction of the joint's max_vel. */
#define ARM_PID_MAX_CORRECTION 0.20

/* The backlash per joint and direction, degrees: the output's error
 * (measured minus ordered) after approaching a position going up (UP) and
 * going down (DOWN); the steps are shifted by minus that, by the direction
 * the joint is moving (the backlash test, tools/cal_analyze.py). 0 until
 * measured. */
#define ARM_BACKLASH_UP_DEG   { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }
#define ARM_BACKLASH_DOWN_DEG { 0.0, 0.0, 0.0, 0.0, 0.0, 0.0 }

#endif /* BARC_ARM_DEFAULT_H */
