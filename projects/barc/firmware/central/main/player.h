// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * player.h - the trajectory ring and its playback (player.c).
 *
 * Everything here lives outside the micro-ROS session: a session that drops
 * and comes back finds the ring, the state and the held position where it
 * left them. Every call is safe from any task. Pure logic: no board header,
 * so the host tests compile the same file (test/test_player.c).
 */
#ifndef BARC_PLAYER_H
#define BARC_PLAYER_H

#include <stdbool.h>
#include <stdint.h>

#include "contract.h"

/* Joints in a sample: the arm's six. */
#define PLAYER_JOINTS CONTRACT_JOINT_COUNT

/* 4 s ahead at 10 ms per sample: twice what the host needs to ride out a
 * WiFi hiccup, and a 5 s trajectory still has to wait for room, so the flow
 * control is always exercised. 19 KB of internal RAM. */
#define PLAYER_RING_CAPACITY 400

/* 0.5 s at 10 ms: enough in the ring before the arm moves that the next
 * chunks arrive while these play. */
#define PLAYER_START_FILL    50

/* The playback tick: five per sample at 10 ms, so the reported position
 * moves smoothly between samples instead of in 10 ms steps. */
#define PLAYER_TICK_US       2000

/* One TrajectoryChunk as the player reads it: the session points this at
 * the received message, without copying the samples. position and velocity
 * are sample-major, count * PLAYER_JOINTS values each. */
typedef struct {
    uint32_t     trajectory_id;
    uint32_t     first_index;
    uint16_t     period_ms;
    bool         last;
    uint8_t      count;
    const float *position;
    const float *velocity;
} player_chunk_t;

/* The numbers ExecStatus carries, taken in one piece. */
typedef struct {
    uint32_t trajectory_id;
    uint32_t executed_index;
    uint32_t loaded_index;
    uint16_t free_slots;
    uint16_t ring_capacity;
    uint16_t period_ms;
    uint8_t  state;
    uint8_t  error;
    uint8_t  stop;          /* who holds the emergency stop: STOP_* bits */

} player_status_t;

/* What happened to an offered chunk, for the console. */
typedef enum {
    PLAYER_CHUNK_APPENDED,  /* in the ring */
    PLAYER_CHUNK_DROPPED,   /* repeated, out of order, or not for now */
    PLAYER_CHUNK_REJECTED,  /* broke the contract: the trajectory stops */
    PLAYER_CHUNK_STOPPED,   /* dropped: an emergency stop holds */
} player_chunk_result_t;

/* Reset the ring and the state. Once, at boot (the tests: before each
 * case). The board's port then calls player_tick every PLAYER_TICK_US. */
void player_reset(void);

/* STOP's braking along the path, rad/s^2 per joint (the configuration's
 * stop_accel; ARM_STOP_ACCEL until set). Kept across player_reset. */
void player_set_brake_accel(const double accel[PLAYER_JOINTS]);

/* One step of the playback clock, at player_port_now_us(). */
void player_tick(void);

/* A chunk the session received: appended, dropped, rejected or refused by a
 * stop (the result says which). Called from the session's callback. */
player_chunk_result_t player_offer_chunk(const player_chunk_t *chunk);

/* ExecCommand: STOP or CLEAR, obeyed only for the trajectory held. */
void player_command(uint8_t command, uint32_t trajectory_id);

/* Test scenario: the ring runs dry now. */
void player_drain(void);

/* The emergency stop has two sources, latched apart: the physical button
 * and the host's Estop. A call only sets a flag; the playback reads it on
 * its next tick, before it takes anything from the ring, so the stop acts
 * within a tick however many chunks are waiting. The first source to engage
 * holds the arm where it is, without the ramp, empties the ring and cuts the
 * drives, and chunks are dropped while either holds. Each source releases
 * only itself; with every source gone the state is back to IDLE. The
 * drives are not the player's: drives.c. */
void player_set_estop(bool pressed);        /* the physical button */
/* Whether the physical button's source is set now. */
bool player_estop_pressed(void);
void player_set_host_stop(bool engaged);    /* the host's Estop */
/* Any source by its STOP_* bit (STOP_HOST_SILENT, STOP_CAN_SILENT): the
 * same latch, released only by the same source. */
void player_set_stop_source(uint8_t bit, bool on);

/* STOP_* bits of the sources holding the stop now. */
uint8_t player_stop(void);

/* For the console: the playhead now, in samples (-1 when the arm is not
 * moving), and when the last stop engaged with the playhead it held at.
 * Their difference is how far the arm ran after an order. */
double player_playhead(void);
void player_last_stop(int64_t *at_us, double *head);

/* The status as ExecStatus carries it, taken in one piece. */
void player_status(player_status_t *out);

/* Grows on every change of state, error or stop: the session publishes the
 * status at once when it moves. */
uint32_t player_changes(void);

/* The position and velocity to report now. False until a trajectory has
 * been played, so the caller can show something else meanwhile. */
bool player_output(double position[PLAYER_JOINTS], double velocity[PLAYER_JOINTS]);

#endif /* BARC_PLAYER_H */
