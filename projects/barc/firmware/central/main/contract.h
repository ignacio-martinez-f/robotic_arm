// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * contract.h - the constants of arm_interfaces the board logic uses, as
 * plain C.
 *
 * The player and the rest of the pure logic are compiled on the host too
 * (test/), where the headers micro-ROS generates from arm_interfaces do not
 * exist. So the logic reads its constants from here, and contract_check.c,
 * compiled on the board against the generated headers, asserts that every
 * value below equals the one in arm_interfaces: a constant changed there
 * and not here fails the central's build.
 */
#ifndef BARC_CONTRACT_H
#define BARC_CONTRACT_H

/* ExecStatus.state */
#define CONTRACT_STATE_IDLE       0
#define CONTRACT_STATE_FILLING    1
#define CONTRACT_STATE_PLAYING    2
#define CONTRACT_STATE_STOPPING   3
#define CONTRACT_STATE_HOLDING    4

/* ExecStatus.error */
#define CONTRACT_ERROR_NONE       0
#define CONTRACT_ERROR_UNDERRUN   1
#define CONTRACT_ERROR_STOPPED    2
#define CONTRACT_ERROR_ESTOP      3
#define CONTRACT_ERROR_REJECTED   4

/* ExecStatus.stop (bits) */
#define CONTRACT_STOP_NONE        0
#define CONTRACT_STOP_BUTTON      1
#define CONTRACT_STOP_HOST        2
#define CONTRACT_STOP_BOTH        3
#define CONTRACT_STOP_HOST_SILENT 4
#define CONTRACT_STOP_CAN_SILENT  8
#define CONTRACT_STOP_FOLLOWING   16

/* ExecStatus.checks_failed (bits): the arming checklist */
#define CONTRACT_CHECK_CAN        1
#define CONTRACT_CHECK_NODE       2
#define CONTRACT_CHECK_ENCODERS   4
#define CONTRACT_CHECK_DRIVERS    8
#define CONTRACT_CHECK_TILT       16
#define CONTRACT_CHECK_CONFIG     32
#define CONTRACT_CHECK_STOP       64

/* Drives.mask */
#define CONTRACT_DRIVES_NONE      0
#define CONTRACT_DRIVES_ALL       63

/* ExecCommand.command */
#define CONTRACT_COMMAND_STOP     0
#define CONTRACT_COMMAND_CLEAR    1

/* TrajectoryChunk */
#define CONTRACT_SAMPLES_PER_CHUNK 32
#define CONTRACT_JOINT_COUNT       6

/* FirmwareInfo: the contract's version this firmware is built with */
#define CONTRACT_VERSION          3

/* ToolConfig */
#define CONTRACT_TOOL_PORTS       10

/* ArmFault.fault (the hw variant's faults, Stage 5) */
#define CONTRACT_FAULT_NONE           0
#define CONTRACT_FAULT_TILT_WARN      1
#define CONTRACT_FAULT_TILT_CRITICAL  2
#define CONTRACT_FAULT_ENCODER_LOST   3
#define CONTRACT_FAULT_ENCODER_BUS    4
#define CONTRACT_FAULT_DRIVER         5
#define CONTRACT_FAULT_FOLLOWING      6

/* EncoderState.zero_result */
#define CONTRACT_ZERO_NONE            0
#define CONTRACT_ZERO_DONE            1
#define CONTRACT_ZERO_REFUSED_ARMED   2
#define CONTRACT_ZERO_REFUSED_ENCODER 3
#define CONTRACT_ZERO_REFUSED_CAN     4
#define CONTRACT_ZERO_REFUSED_JOINT   5

/* EncoderState.mode_result (contract 3) */
#define CONTRACT_MODE_NONE            0
#define CONTRACT_MODE_DONE            1
#define CONTRACT_MODE_REFUSED_ARMED   2
#define CONTRACT_MODE_REFUSED_FLASH   3

#endif /* BARC_CONTRACT_H */
