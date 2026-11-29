/*
 * arm_default.h - the per-arm default configuration, compiled in.
 *
 * PLAN.md, "Configuration": the defaults live here, versioned in git, and a
 * flash block written from the console overrides them without recompiling
 * (Stage 6). The values arrive with the stages that use them: the
 * reductions, directions, DRV_CONN and J4's reduction with the step
 * generator (Stage 5), the accelerations and timeouts with the stops
 * (Stage 5), the PID gains and backlash with calibration (Stage 7).
 */
#ifndef BARC_ARM_DEFAULT_H
#define BARC_ARM_DEFAULT_H

/* joint_1 .. joint_6, the order of every array in the contract. */
#define ARM_JOINT_COUNT 6

#endif /* BARC_ARM_DEFAULT_H */
