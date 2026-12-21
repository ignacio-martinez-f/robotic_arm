// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * arm_default.h - the per-arm default configuration, compiled in.
 *
 * These are the compiled defaults: the values the arm was sized for. They
 * are versioned in git, and a flash block written from the console (the
 * board's configuration, arm_config.c and config_store.c) overrides them
 * without recompiling. The groups below are the arm itself (reductions,
 * directions, driver connectors, braking, timeouts, tilt) and the closed loop
 * with the backlash (PID gains, backlash).
 *
 * Pure C, no board header: the host tests compile it too.
 */
#ifndef BARC_ARM_DEFAULT_H
#define BARC_ARM_DEFAULT_H

/* joint_1 .. joint_6, the order of every array in the contract. */
#define ARM_JOINT_COUNT 6

/* Maximum acceleration per joint, rad/s^2: the figures the arm was sized for
 * (2.0, 1.0, 1.0, 2.0, 2.25, 2.0). These are the compiled defaults. The
 * working limits are stored in the board's configuration (arm_config,
 * config_store), and the planner's max_acceleration in BARC's
 * barc_moveit_config/config/joint_limits.yaml is kept at or below them.
 * The trajectory STOP's braking, ARM_STOP_ACCEL, is 90 %
 * (ARM_STOP_ACCEL_FRACTION) of this table and never the limit itself. A stop
 * takes as long as these allow and no less: there is no fixed ramp (see
 * docs/en/packages/arm_interfaces.md, "The flow"). test/test_player.c checks
 * that ARM_STOP_ACCEL is 90 % of this table. */
#define ARM_JOINT_MAX_ACCEL { 2.0, 1.0, 1.0, 2.0, 2.25, 2.0 }
#define ARM_STOP_ACCEL_FRACTION 0.90
#define ARM_STOP_ACCEL { 1.80, 0.90, 0.90, 1.80, 2.025, 1.80 }

/* ── The arm itself: braking, reductions, directions, timeouts, tilt ────── */

/* The emergency stop's braking, each joint on its own, rad/s^2: 100 % of
 * the acceleration table above by default. */
#define ARM_ESTOP_ACCEL_FRACTION 1.00
#define ARM_ESTOP_ACCEL { 2.0, 1.0, 1.0, 2.0, 2.25, 2.0 }

/* Maximum velocity per joint, as in joint_limits.yaml, rad/s (20 rpm; J4 a touch more). */
#define ARM_JOINT_MAX_VEL { 2.0944, 2.0944, 2.0944, 2.1061, 2.0944, 2.0944 }

/* The drivers: pulses per motor turn (DM542 on J1..J5, DM556 on J6): 1600
 * on J1..J4; 6400 on J5 and J6 (at 1600 one step of these near-direct
 * joints, 0.146 and 0.225 deg, would be wider than the PID's deadband and
 * they would tremble). Then the reduction between motor and joint.
 * J4's PG27 is 26 + 103/121 exactly, never 26.85. */
/* Reductions: J1 pulleys 30T -> 44T, 44/30; J2 and J3 measured on the arm
 * by cal reduction (each its own: the EG23-G20 and the belt give 17.85 and
 * 19.32, not 20); J5 pulleys 22T -> 34T, 34/22. */
#define ARM_STEPS_PER_REV { 1600, 1600, 1600, 1600, 6400, 6400 }
#define ARM_REDUCTION { 44.0 / 30.0, 17.85, 19.32, 26.0 + 103.0 / 121.0, 34.0 / 22.0, 1.0 }

/* +1 or -1: the motor's step direction that turns the joint the URDF's
 * positive way. NOT MEASURED: +1 until each joint is checked on the arm
 * (the console sets it without recompiling). In open-loop tests J3 and J6
 * ran with DIR inverted ("+ = CW looking at the shaft"), so those two may
 * well end up -1. */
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
 * J4 and J6. Sign +1 or -1: the encoder's counting
 * way against the URDF's positive one. NOT MEASURED: +1 until calibrated. */
#define ARM_ENCODER_ON_MOTOR { 0, 0, 0, 1, 0, 1 }
#define ARM_ENCODER_SIGN { 1, 1, 1, 1, 1, 1 }

/* A joint that does not follow: the commanded and
 * the measured angle of a joint apart by more than this for this long, on
 * a joint whose zero is saved, is a silent stop (STOP_FOLLOWING). */
#define ARM_FOLLOWING_LIMIT_DEG { 5.0, 5.0, 5.0, 5.0, 5.0, 5.0 }
#define ARM_FOLLOWING_TIME_MS 200

/* NOT WIRED IN. Nothing reads this. It was meant to be the time the host or
 * the CAN bus may be silent before a silent stop. Missing: the silence checks
 * use DRIVES_HOST_SILENCE_US (drives.h) and CAN_LINK_TIMEOUT_MS instead, and
 * would have to read this one.
 * Silences: the host or the CAN bus silent this long
 * is a silent stop. */
#define ARM_SILENCE_MS 3000

/* The tilt's limits, degrees from the reference: past WARN the arm halts
 * (FAULT_TILT_WARN), past CRITICAL it is tipping (FAULT_TILT_CRITICAL); the
 * arming checklist fails past WARN. They are wide because the table
 * shaking and the arm's own swings trip tighter limits on the built arm. */
#define ARM_TILT_WARN_DEG 10.0
#define ARM_TILT_CRITICAL_DEG 25.0

/* ── The closed loop and the backlash ───────────────────────────────────── */

/* Per joint: 1 closes the loop on the encoder (a PID on the angle adds a
 * speed correction to the step follower), 0 runs open loop with the same
 * braking (both are selectable). Open until the PID is calibrated. */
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
