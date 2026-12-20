// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * arm_hw.h - the arm itself, in the hw variant (PLAN.md, Stage 5).
 *
 * WHY A TASK OF ITS OWN
 *   Safety does not wait for a micro-ROS session: the STOP button, the
 *   host's and the bus's silences, the emergency brake and the drivers'
 *   enables run in the control task (2 ms, the player's tick, its own
 *   core), whether a session is up or not. The session (uros.c, uros_v2.c)
 *   only hands orders in and reports what this file says.
 *
 * EACH TICK (PLAYER_TICK_US)
 *   1. the player's tick; the STOP button into the player's latch;
 *   2. the CAN frames that arrived: the link (central_link.c), the
 *      encoders (joint_unwrap.c), the tilt, the node's events and the tool;
 *   3. the silences: the host silent with a driver on (STOP_HOST_SILENT),
 *      the link down with a driver on (STOP_CAN_SILENT); the following
 *      monitor (STOP_FOLLOWING, following.c);
 *   4. the steps: following the player's position while armed and playing
 *      a trajectory that began after the arming (step_follow.c); on any
 *      stop the emergency brake, each joint on its own at its full
 *      deceleration, and once every joint is still the drivers the stop
 *      cuts (drives_on_stop: all but J2, J3 and J5; none for a silent stop);
 *   5. the enables (74HC595) as drives.c says; the central's heartbeat
 *      (10 Hz); J4's turns to flash when the arm is still.
 *
 * THE ARMING (Drives: every driver on, obeyed only with the checklist
 *   passing): the step counts are set to where the encoders say the joints
 *   are, the following monitor starts again, and the arm holds there until
 *   the host's next trajectory (BARC's HOME). A stop leaves the arm held
 *   where the brake stopped it, not following, until it is armed again.
 */
#ifndef BARC_ARM_HW_H
#define BARC_ARM_HW_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "can_protocol.h"
#include "contract.h"
#include "drives.h"

/* First thing in app_main: the 595 "all disabled", then the drivers, the
 * flash, the player and the control task. */
void arm_hw_boot(void);

/* ── Orders from the session ─────────────────────────────────────────────── */
drives_result_t arm_hw_order_drives(uint8_t mask, uint32_t seq);
void arm_hw_host_heard(void);
/* The host released its Estop: STOP_FOLLOWING goes with it (ExecStatus), and
 * the joint that tripped is forgotten (ArmFault FOLLOWING clears). */
void arm_hw_host_released(void);

/* ZeroJoint: answered later in arm_hw_zero_state (EncoderState). */
void arm_hw_zero(uint8_t joint, uint32_t seq);

/* ToolConfig and ToolOutputs, as CAN ports and values: sent to the node,
 * and again when it says a frame was lost or when the link comes back. */
void arm_hw_tool_config(uint32_t seq, const can_tool_port_t ports[CAN_TOOL_PORTS],
                        uint16_t present);
void arm_hw_tool_outputs(uint32_t seq, uint16_t mask, const uint16_t value[CAN_TOOL_PORTS]);

/* ── What the session reports ────────────────────────────────────────────── */
uint8_t  arm_hw_drives(void);           /* ExecStatus.drives */
uint32_t arm_hw_checks_failed(void);    /* ExecStatus.checks_failed */
bool     arm_hw_button_pressed(void);   /* /estop_button */

/* /joint_states: the encoders where they read (the steps sent elsewhere),
 * the velocity the steps run at. */
void arm_hw_joint_states(double position[CONTRACT_JOINT_COUNT],
                         double velocity[CONTRACT_JOINT_COUNT]);

/* EncoderState: each encoder's own angle minus its zero in [-pi, pi), the
 * valid bits, the last ZeroJoint handled and its result. */
void arm_hw_encoders(float angle[CONTRACT_JOINT_COUNT], uint8_t *valid, uint32_t *zero_seq,
                     uint8_t *zero_result);
/* Grows when a zero was answered: the session publishes at once. */
uint32_t arm_hw_zero_changes(void);

/* ToolStatus; false until the node sent one. */
bool arm_hw_tool_status(can_tool_status_t *out);

/* ArmFault: the worst fault now (ArmFault.FAULT_*) and its joint (1..6, 0). */
void arm_hw_fault(uint8_t *fault, uint8_t *joint);

/* The next line for BARC's event log (the node's events in words, the
 * link, a joint that does not follow); false when none. */
bool arm_hw_next_line(char *out, size_t size);

/* For the console's "show". */
void arm_hw_show(char *out, size_t size);

/* The console's `cal ARGS` (Stage 7, cal_profile.h): checks and asks the
 * control task to start (or stop) a calibration test; false and why when
 * refused. The test's lines (header, samples at the encoders' rate, the
 * end) come out of arm_hw_next_cal_line with this seq. */
bool arm_hw_cal(uint32_t seq, const char *args, char *why, size_t size);
bool arm_hw_next_cal_line(uint32_t *seq, char *out, size_t size);

/* EncoderState.closed_active: the joints configured closed whose encoder
 * reads and whose zero is saved (the PID runs on them while following). */
uint8_t arm_hw_closed_active(void);

/* The arm moving or about to: following, braking, testing, or the player
 * playing or stopping (what the board refuses zeros and flash writes for). */
bool arm_hw_moving(void);

/* Whether the console may write the flash now: still (an NVS write holds
 * the step ISR back, hw_stepper.c), whatever the drivers. If not, why. */
bool arm_hw_may_write_flash(char *why, size_t size);

#endif /* BARC_ARM_HW_H */
