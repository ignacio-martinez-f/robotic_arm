// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * uros.h - the micro-ROS session task (uros.c).
 */
#ifndef BARC_UROS_H
#define BARC_UROS_H

/* Chooses the transport (link.c), waits for the agent, creates the
 * publishers and subscriptions, publishes /joint_states, /estop_button and
 * the playback status, takes the chunks, orders and test scenarios, and
 * starts over on the same transport when the agent goes away. The player
 * must be started first (player_start). Never returns. */
void uros_task(void *arg);

#endif /* BARC_UROS_H */
