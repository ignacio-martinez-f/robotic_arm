/*
 * contract_check.c - compile-time check of the contract with BARC.
 *
 * Every message of arm_interfaces is included from the micro-ROS library
 * this build made (tools/sync_arm_interfaces.sh copies the package in on
 * every build), so a message missing from the copy fails the build here,
 * not on the arm. The chunk's fixed sizes are checked against the ones
 * test/test_contract.py pins on BARC's side. No code: nothing is linked.
 */
#include <arm_interfaces/msg/drives.h>
#include <arm_interfaces/msg/estop.h>
#include <arm_interfaces/msg/exec_command.h>
#include <arm_interfaces/msg/exec_status.h>
#include <arm_interfaces/msg/trajectory_chunk.h>

#include "arm_default.h"

#define FIELD_LEN(type, field) (sizeof(((type *)0)->field) / sizeof(((type *)0)->field[0]))

_Static_assert(arm_interfaces__msg__TrajectoryChunk__JOINT_COUNT == ARM_JOINT_COUNT,
               "arm_interfaces' JOINT_COUNT is not the arm's");
_Static_assert(FIELD_LEN(arm_interfaces__msg__TrajectoryChunk, position) ==
               arm_interfaces__msg__TrajectoryChunk__SAMPLES_PER_CHUNK *
               arm_interfaces__msg__TrajectoryChunk__JOINT_COUNT,
               "TrajectoryChunk.position is not SAMPLES_PER_CHUNK x JOINT_COUNT");
_Static_assert(FIELD_LEN(arm_interfaces__msg__TrajectoryChunk, velocity) ==
               arm_interfaces__msg__TrajectoryChunk__SAMPLES_PER_CHUNK *
               arm_interfaces__msg__TrajectoryChunk__JOINT_COUNT,
               "TrajectoryChunk.velocity is not SAMPLES_PER_CHUNK x JOINT_COUNT");
