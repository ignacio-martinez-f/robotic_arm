// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * uros_v2.h - the micro-ROS entities of the contract's version 2, hooked
 * into the session of uros.c (uros_v2.c).
 */
#ifndef BARC_UROS_V2_H
#define BARC_UROS_V2_H

#include <stdbool.h>
#include <stdint.h>

#include <rcl/rcl.h>
#include <rclc/executor.h>

/* Subscriptions this file adds to the executor. */
#define UROS_V2_HANDLES 6

/* Once, at boot: the drivers off, the messages bound. */
void uros_v2_init(void);

/* Per session: create the publishers and subscriptions on `node`, add the
 * subscriptions to `executor`, and destroy them. create returns false on
 * any failure (destroy then undoes what was made). */
bool uros_v2_create(rcl_node_t *node);
bool uros_v2_add_to_executor(rclc_executor_t *executor);
void uros_v2_destroy(rcl_node_t *node);

/* The session opened: who this firmware is (FirmwareInfo), no fault. */
void uros_v2_session_opened(void);

/* Every pass of the session loop: the drivers on a stop, the host's
 * silence, the encoders, the tool's status, the console's answers. */
void uros_v2_tick(int64_t now_us);

/* The host was heard (its Estop): the silence restarts. */
void uros_v2_host_heard(void);

/* ExecStatus.drives and checks_failed, as uros.c fills the status. */
uint8_t  uros_v2_drives(void);
uint32_t uros_v2_checks_failed(void);

#endif /* BARC_UROS_V2_H */
