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
