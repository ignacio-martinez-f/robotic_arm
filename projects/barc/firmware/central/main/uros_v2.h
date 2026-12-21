// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * uros_v2.h - the contract's micro-ROS entities beyond the trajectory ones
 * (firmware info, fault, encoders, tool, console, drives, zero, control
 * mode), hooked into the session of uros.c (uros_v2.c).
 */
#ifndef BARC_UROS_V2_H
#define BARC_UROS_V2_H

#include <stdbool.h>
#include <stdint.h>

#include <rcl/rcl.h>
#include <rclc/executor.h>

/* How many subscriptions uros_v2_add_to_executor adds to the executor: uros.c
 * sizes the executor with it. */
#define UROS_V2_HANDLES 6

/* Once, at boot: the drivers off, the messages bound. */
void uros_v2_init(void);

/* Per session: creates the publishers and subscriptions on `node`. Returns
 * false on any failure (uros_v2_destroy then undoes what was made). */
bool uros_v2_create(rcl_node_t *node);

/* Per session: adds the subscriptions to `executor`. False if it cannot. */
bool uros_v2_add_to_executor(rclc_executor_t *executor);

/* Per session: destroys what uros_v2_create made, also after a failure. */
void uros_v2_destroy(rcl_node_t *node);

/* The session opened: who this firmware is (FirmwareInfo), no fault. */
void uros_v2_session_opened(void);

/* Every pass of the session loop, `now_us` from esp_timer. Mock: the drivers
 * on a stop and the host's silence. Both: the encoders, the tool's status and
 * (hw) the fault and the console's unsolicited lines. */
void uros_v2_tick(int64_t now_us);

/* The host was heard (its Estop): the silence restarts. */
void uros_v2_host_heard(void);

/* ExecStatus.drives (the drivers powered, a Drives.mask) and
 * ExecStatus.checks_failed (the CHECK_* bits), as uros.c fills the status. */
uint8_t  uros_v2_drives(void);
uint32_t uros_v2_checks_failed(void);

#endif /* BARC_UROS_V2_H */
