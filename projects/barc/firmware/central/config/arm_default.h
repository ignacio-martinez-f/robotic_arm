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

#endif /* BARC_ARM_DEFAULT_H */
