// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * contract_check.c - compile-time check of the contract with BARC.
 *
 * Every message of arm_interfaces is included from the micro-ROS library
 * this build made (tools/sync_arm_interfaces.sh copies the package in on
 * every build), so a message missing from the copy fails the build here,
 * not on the arm. The chunk's fixed sizes are checked against the ones
 * test/test_contract.py pins on BARC's side, and every constant of
 * contract.h (what the pure logic and the host tests read) against the
 * generated one. No code: nothing is linked.
 */
#include <arm_interfaces/msg/drives.h>
#include <arm_interfaces/msg/estop.h>
#include <arm_interfaces/msg/exec_command.h>
#include <arm_interfaces/msg/exec_status.h>
#include <arm_interfaces/msg/trajectory_chunk.h>

#include "arm_default.h"
#include "contract.h"

#define FIELD_LEN(type, field) (sizeof(((type *)0)->field) / sizeof(((type *)0)->field[0]))
#define SAME(ours, generated) _Static_assert((ours) == (generated), #ours " is not " #generated)

SAME(ARM_JOINT_COUNT, arm_interfaces__msg__TrajectoryChunk__JOINT_COUNT);
SAME(CONTRACT_JOINT_COUNT, arm_interfaces__msg__TrajectoryChunk__JOINT_COUNT);
SAME(CONTRACT_SAMPLES_PER_CHUNK, arm_interfaces__msg__TrajectoryChunk__SAMPLES_PER_CHUNK);
SAME(FIELD_LEN(arm_interfaces__msg__TrajectoryChunk, position),
     arm_interfaces__msg__TrajectoryChunk__SAMPLES_PER_CHUNK *
     arm_interfaces__msg__TrajectoryChunk__JOINT_COUNT);
SAME(FIELD_LEN(arm_interfaces__msg__TrajectoryChunk, velocity),
     arm_interfaces__msg__TrajectoryChunk__SAMPLES_PER_CHUNK *
     arm_interfaces__msg__TrajectoryChunk__JOINT_COUNT);

SAME(CONTRACT_STATE_IDLE,     arm_interfaces__msg__ExecStatus__STATE_IDLE);
SAME(CONTRACT_STATE_FILLING,  arm_interfaces__msg__ExecStatus__STATE_FILLING);
SAME(CONTRACT_STATE_PLAYING,  arm_interfaces__msg__ExecStatus__STATE_PLAYING);
SAME(CONTRACT_STATE_STOPPING, arm_interfaces__msg__ExecStatus__STATE_STOPPING);
SAME(CONTRACT_STATE_HOLDING,  arm_interfaces__msg__ExecStatus__STATE_HOLDING);

SAME(CONTRACT_ERROR_NONE,     arm_interfaces__msg__ExecStatus__ERROR_NONE);
SAME(CONTRACT_ERROR_UNDERRUN, arm_interfaces__msg__ExecStatus__ERROR_UNDERRUN);
SAME(CONTRACT_ERROR_STOPPED,  arm_interfaces__msg__ExecStatus__ERROR_STOPPED);
SAME(CONTRACT_ERROR_ESTOP,    arm_interfaces__msg__ExecStatus__ERROR_ESTOP);
SAME(CONTRACT_ERROR_REJECTED, arm_interfaces__msg__ExecStatus__ERROR_REJECTED);

SAME(CONTRACT_STOP_NONE,   arm_interfaces__msg__ExecStatus__STOP_NONE);
SAME(CONTRACT_STOP_BUTTON, arm_interfaces__msg__ExecStatus__STOP_BUTTON);
SAME(CONTRACT_STOP_HOST,   arm_interfaces__msg__ExecStatus__STOP_HOST);
SAME(CONTRACT_STOP_BOTH,   arm_interfaces__msg__ExecStatus__STOP_BOTH);

SAME(CONTRACT_COMMAND_STOP,  arm_interfaces__msg__ExecCommand__COMMAND_STOP);
SAME(CONTRACT_COMMAND_CLEAR, arm_interfaces__msg__ExecCommand__COMMAND_CLEAR);

/* The firmware, fault, encoder, tool, console and control-mode messages, and
 * the constants of contract.h that belong to them: the stop sources beyond
 * button and host, the checklist bits, the drives mask, the faults, and the
 * zero and mode results. */
#include <arm_interfaces/msg/arm_fault.h>
#include <arm_interfaces/msg/console_line.h>
#include <arm_interfaces/msg/control_mode.h>
#include <arm_interfaces/msg/encoder_state.h>
#include <arm_interfaces/msg/firmware_info.h>
#include <arm_interfaces/msg/tool_config.h>
#include <arm_interfaces/msg/tool_outputs.h>
#include <arm_interfaces/msg/tool_status.h>
#include <arm_interfaces/msg/zero_joint.h>

SAME(CONTRACT_VERSION, arm_interfaces__msg__FirmwareInfo__CONTRACT_VERSION);
SAME(CONTRACT_STOP_HOST_SILENT, arm_interfaces__msg__ExecStatus__STOP_HOST_SILENT);
SAME(CONTRACT_STOP_CAN_SILENT,  arm_interfaces__msg__ExecStatus__STOP_CAN_SILENT);
SAME(CONTRACT_STOP_FOLLOWING,   arm_interfaces__msg__ExecStatus__STOP_FOLLOWING);
SAME(CONTRACT_CHECK_CAN,      arm_interfaces__msg__ExecStatus__CHECK_CAN);
SAME(CONTRACT_CHECK_NODE,     arm_interfaces__msg__ExecStatus__CHECK_NODE);
SAME(CONTRACT_CHECK_ENCODERS, arm_interfaces__msg__ExecStatus__CHECK_ENCODERS);
SAME(CONTRACT_CHECK_DRIVERS,  arm_interfaces__msg__ExecStatus__CHECK_DRIVERS);
SAME(CONTRACT_CHECK_TILT,     arm_interfaces__msg__ExecStatus__CHECK_TILT);
SAME(CONTRACT_CHECK_CONFIG,   arm_interfaces__msg__ExecStatus__CHECK_CONFIG);
SAME(CONTRACT_CHECK_STOP,     arm_interfaces__msg__ExecStatus__CHECK_STOP);
SAME(CONTRACT_DRIVES_NONE, arm_interfaces__msg__Drives__DRIVES_NONE);
SAME(CONTRACT_DRIVES_ALL,  arm_interfaces__msg__Drives__DRIVES_ALL);
SAME(CONTRACT_TOOL_PORTS,  arm_interfaces__msg__ToolConfig__PORTS);
SAME(CONTRACT_FAULT_NONE, arm_interfaces__msg__ArmFault__FAULT_NONE);
SAME(CONTRACT_FAULT_TILT_WARN, arm_interfaces__msg__ArmFault__FAULT_TILT_WARN);
SAME(CONTRACT_FAULT_TILT_CRITICAL, arm_interfaces__msg__ArmFault__FAULT_TILT_CRITICAL);
SAME(CONTRACT_FAULT_ENCODER_LOST, arm_interfaces__msg__ArmFault__FAULT_ENCODER_LOST);
SAME(CONTRACT_FAULT_ENCODER_BUS, arm_interfaces__msg__ArmFault__FAULT_ENCODER_BUS);
SAME(CONTRACT_FAULT_DRIVER, arm_interfaces__msg__ArmFault__FAULT_DRIVER);
SAME(CONTRACT_FAULT_FOLLOWING, arm_interfaces__msg__ArmFault__FAULT_FOLLOWING);
SAME(CONTRACT_ZERO_NONE, arm_interfaces__msg__EncoderState__ZERO_NONE);
SAME(CONTRACT_ZERO_DONE, arm_interfaces__msg__EncoderState__ZERO_DONE);
SAME(CONTRACT_ZERO_REFUSED_ARMED, arm_interfaces__msg__EncoderState__ZERO_REFUSED_ARMED);
SAME(CONTRACT_ZERO_REFUSED_ENCODER, arm_interfaces__msg__EncoderState__ZERO_REFUSED_ENCODER);
SAME(CONTRACT_ZERO_REFUSED_CAN, arm_interfaces__msg__EncoderState__ZERO_REFUSED_CAN);
SAME(CONTRACT_ZERO_REFUSED_JOINT, arm_interfaces__msg__EncoderState__ZERO_REFUSED_JOINT);
SAME(FIELD_LEN(arm_interfaces__msg__ToolOutputs, value), arm_interfaces__msg__ToolConfig__PORTS);
SAME(FIELD_LEN(arm_interfaces__msg__ConsoleLine, text), arm_interfaces__msg__ConsoleLine__MAX_LENGTH);
SAME(FIELD_LEN(arm_interfaces__msg__EncoderState, angle), CONTRACT_JOINT_COUNT);
SAME(CONTRACT_MODE_NONE, arm_interfaces__msg__EncoderState__MODE_NONE);
SAME(CONTRACT_MODE_DONE, arm_interfaces__msg__EncoderState__MODE_DONE);
SAME(CONTRACT_MODE_REFUSED_ARMED, arm_interfaces__msg__EncoderState__MODE_REFUSED_ARMED);
SAME(CONTRACT_MODE_REFUSED_FLASH, arm_interfaces__msg__EncoderState__MODE_REFUSED_FLASH);
