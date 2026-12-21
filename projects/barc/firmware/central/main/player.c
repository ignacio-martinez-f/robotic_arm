// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * player.c - the trajectory ring and its playback.
 *
 * It gets its clock and lock from player_port.h and a chunk as a
 * player_chunk_t, so that the same file runs on the board and in the host
 * tests.
 *
 * WHY
 *   Neither the USB cable nor WiFi can carry a control loop at motor rate,
 *   so the host does not send set-points: it resamples a planned trajectory
 *   to a fixed period and ships it in chunks (arm_interfaces/TrajectoryChunk)
 *   into a ring that this file plays back with the board's own clock. In the
 *   mock variant "playing" a sample means making it the position the session
 *   reports on /joint_states, so the host's model follows the planned path
 *   exactly as the real arm would; in the hw variant the same playhead feeds
 *   the step generator.
 *
 * WHAT IT OWNS
 *   The ring (PLAYER_RING_CAPACITY samples, static), the playback state
 *   (ExecStatus: IDLE, FILLING, PLAYING, STOPPING, HOLDING and the error),
 *   the position being reported, and the emergency stop with its two
 *   sources, the physical button and the host's Estop. All of it is plain
 *   memory behind one lock, apart from the micro-ROS entities, so a session
 *   that drops and comes back finds it as it was; while the session is gone
 *   no chunk arrives, the ring runs dry and the arm stops on its own
 *   (UNDERRUN).
 *
 * WHAT IT DOES
 *   - Appends a chunk only when its first_index is the next sample expected;
 *     repeated and out-of-order chunks are dropped without a word, since the
 *     host sends again from loaded_index. A chunk of a new trajectory_id is
 *     taken only while IDLE or HOLDING, and must start at sample 0.
 *   - Starts playing when PLAYER_START_FILL samples are in, or at the `last`
 *     mark if the trajectory is shorter.
 *   - Advances a playhead at period_ms per sample on every tick and
 *     interpolates linearly between the two samples around it.
 *   - Stops one way, whatever the reason (STOP, the ring running dry, a
 *     chunk that breaks the contract): the playback clock slows down along
 *     the samples already loaded, so the arm brakes on its path, as fast as
 *     the braking acceleration of each joint allows (ARM_STOP_ACCEL); then
 *     the ring is emptied and the position held.
 *   - The emergency stop is the exception, and it comes first. Its sources
 *     only set a flag (s_stop_wanted), and every tick applies that flag
 *     BEFORE it advances the playhead: the playback holds where it is within
 *     a tick, with no ramp, however many chunks are waiting. The ring is
 *     emptied, the state is HOLDING with ESTOP, the drives are reported cut,
 *     and every chunk is dropped until both sources have released it; then
 *     the state is IDLE with no trajectory. (In the hw variant arm_hw.c
 *     takes the hold from here, brakes the steps and cuts the drivers once
 *     the brake is done.)
 *
 * WHAT IT DOES NOT DO
 *   It computes nothing about the trajectory and never talks to ROS: the
 *   session (uros.c) hands it the chunks and orders and publishes what it
 *   reports.
 */
#include <math.h>
#include <stdatomic.h>
#include <string.h>

#include "arm_default.h"
#include "player.h"
#include "player_port.h"

#define ST_IDLE      CONTRACT_STATE_IDLE
#define ST_FILLING   CONTRACT_STATE_FILLING
#define ST_PLAYING   CONTRACT_STATE_PLAYING
#define ST_STOPPING  CONTRACT_STATE_STOPPING
#define ST_HOLDING   CONTRACT_STATE_HOLDING

#define ERR_NONE     CONTRACT_ERROR_NONE
#define ERR_UNDERRUN CONTRACT_ERROR_UNDERRUN
#define ERR_STOPPED  CONTRACT_ERROR_STOPPED
#define ERR_ESTOP    CONTRACT_ERROR_ESTOP
#define ERR_REJECTED CONTRACT_ERROR_REJECTED

#define STOP_NONE    CONTRACT_STOP_NONE
#define STOP_BUTTON  CONTRACT_STOP_BUTTON
#define STOP_HOST    CONTRACT_STOP_HOST

#define CHUNK_SAMPLES CONTRACT_SAMPLES_PER_CHUNK

_Static_assert(ARM_JOINT_COUNT == PLAYER_JOINTS, "a chunk carries every joint of the arm");

/* How hard each joint may brake along the path, rad/s^2: 90 % of its
 * acceleration limit (config/arm_default.h, where the table and its source
 * are). A stop takes as long as the fastest of these allows and no less:
 * there is no fixed ramp. */
static double BRAKE_ACCEL[PLAYER_JOINTS] = ARM_STOP_ACCEL;

/* Sets the braking acceleration per joint [rad/s^2]. */
void player_set_brake_accel(const double accel[PLAYER_JOINTS])
{
    player_port_lock();
    for (int j = 0; j < PLAYER_JOINTS; j++) {
        BRAKE_ACCEL[j] = accel[j];
    }
    player_port_unlock();
}

/* What counts as a joint that moves, rad/s: one below it brakes nothing. */
#define BRAKE_MOVING   1e-6

/* The samples a stop is judged to need ahead, over what braking from the
 * current speed at constant deceleration would cover: the path may speed up
 * further on, and a ring that runs out before the arm has stopped stops it
 * harder than BRAKE_ACCEL (see the STOPPING tick). */
#define BRAKE_MARGIN   1.5

/* The least playback rate the path's acceleration is measured at, so a
 * nearly stopped clock still looks a little way ahead (brake_rate). */
#define BRAKE_SPAN_MIN 0.05

/* One slot more than the reported capacity: the sample the playhead is
 * leaving keeps its slot while the ring is full ahead of it. */
#define RING_SLOTS     (PLAYER_RING_CAPACITY + 1)
#define SLOT(i)        ((i) % RING_SLOTS)

typedef struct {
    float position[PLAYER_JOINTS];
    float velocity[PLAYER_JOINTS];
} sample_t;

static sample_t s_ring[RING_SLOTS];

/* The STOP_* bits the sources ask for, set from any task without the lock.
 * The playback applies them to P.stop (stop_apply) before anything else. */
static atomic_uint s_stop_wanted;

/* Everything below is guarded by the port's lock. Indices are counts within
 * the trajectory, as ExecStatus reports them. */
static struct {
    uint32_t id;
    uint32_t loaded;        /* samples received */
    uint32_t executed;      /* samples reached by the playhead */
    uint16_t period_ms;
    bool     last_in;       /* the `last` mark has arrived */
    uint8_t  state;
    uint8_t  error;

    double   head;          /* playhead, in samples */
    double   speed;         /* playback clock rate: 1 playing, down to 0 stopping */
    int64_t  tick_us;       /* time of the previous tick */

    uint8_t  stop;          /* STOP_* bits applied; the drives are cut unless 0 */
    int64_t  stop_at_us;    /* when the last stop engaged */
    double   stop_head;     /* the playhead it held at; -1 if nothing moved */
    bool     ever_played;
    double   position[PLAYER_JOINTS];
    double   velocity[PLAYER_JOINTS];
    uint32_t changes;
} P;

/* ── Helpers, called with the lock held ─────────────────────────────────── */

/* The trajectory's sample period [us]. */
static double period_us(void)
{
    return (double)P.period_ms * 1000.0;
}

/* The path's velocity at a playhead position: the samples' velocity,
 * interpolated as output_at_head does, without the playback rate. */
static void path_velocity(double head, double v[PLAYER_JOINTS])
{
    uint32_t i = (uint32_t)head;
    double   f = head - (double)i;
    if (i >= P.loaded - 1) {
        i = P.loaded - 1;
        f = 0.0;
    }
    const sample_t *a = &s_ring[SLOT(i)];
    const sample_t *b = (i + 1 < P.loaded) ? &s_ring[SLOT(i + 1)] : a;
    for (int j = 0; j < PLAYER_JOINTS; j++) {
        v[j] = a->velocity[j] + f * (b->velocity[j] - a->velocity[j]);
    }
}

/* How fast the playback rate may fall now [1/s], braking from rate s over
 * the next dt_s seconds; INFINITY when nothing moves.
 *
 * Playing the path at rate s, a joint whose path velocity is v and path
 * acceleration a moves at s*v and accelerates at
 *
 *     s' * v  +  s^2 * a
 *
 * so with s' = -k, along its motion it accelerates at s^2*a*sign(v) - k*|v|.
 * That stays within +-BRAKE_ACCEL when k <= (BRAKE_ACCEL + s^2*a*sign(v)) /
 * |v|, and the rate falls at the largest k every joint allows. A path that
 * is speeding up leaves more room to brake, one that is slowing down less;
 * one that already slows down harder than BRAKE_ACCEL gets k = 0, and the
 * arm only follows it. The brake never asks a joint for more than its
 * BRAKE_ACCEL, or than the path was asking already.
 *
 * `a` is measured over the stretch this tick covers, not at the playhead:
 * where the path turns from speeding up to slowing down inside the tick,
 * the point would still say "speeding up" and the brake would add to the
 * path's own deceleration for one tick. */
static double brake_rate(double s, double dt_s)
{
    double v[PLAYER_JOINTS], v2[PLAYER_JOINTS];
    const double span = (s > BRAKE_SPAN_MIN ? s : BRAKE_SPAN_MIN) * dt_s * 1000.0 /
                        (double)P.period_ms;               /* samples */
    const double span_s = span * (double)P.period_ms / 1000.0;
    path_velocity(P.head, v);
    path_velocity(P.head + span, v2);
    double k = INFINITY;
    for (int j = 0; j < PLAYER_JOINTS; j++) {
        const double speed = fabs(v[j]);
        if (speed < BRAKE_MOVING) {
            continue;
        }
        const double a     = (v2[j] - v[j]) / span_s;
        const double along = s * s * (v[j] > 0.0 ? a : -a);
        const double room  = BRAKE_ACCEL[j] + along;
        const double kj    = (room > 0.0 ? room : 0.0) / speed;
        if (kj < k) {
            k = kj;
        }
    }
    return k;
}

/* Samples a stop needs ahead of the playhead, from the current rate: what
 * braking at each joint's BRAKE_ACCEL covers (rate^2 / 2k of path time),
 * with BRAKE_MARGIN. The path's own acceleration is left out: this is a
 * judgement of distance for the ring running dry, not the braking itself.
 * Below this many ahead with no `last` mark, the ring is running dry. */
static double brake_samples(void)
{
    double v[PLAYER_JOINTS];
    path_velocity(P.head, v);
    double k = INFINITY;
    for (int j = 0; j < PLAYER_JOINTS; j++) {
        const double speed = fabs(v[j]);
        if (speed >= BRAKE_MOVING && BRAKE_ACCEL[j] / speed < k) {
            k = BRAKE_ACCEL[j] / speed;
        }
    }
    if (isinf(k)) {
        return 1.0;
    }
    const double path_s = P.speed * P.speed / (2.0 * k);
    return BRAKE_MARGIN * path_s * 1000.0 / (double)P.period_ms + 1.0;
}

/* How many more samples the ring can take: the capacity minus what is loaded
 * and not yet reached by the playhead. It is what ExecStatus.free_slots tells
 * the host to pace its chunks. */
static uint16_t free_slots(void)
{
    return (uint16_t)(PLAYER_RING_CAPACITY - (P.loaded - P.executed));
}

/* Changes the playback state and error, and counts a change (for the
 * session's immediate publish) only when either differs. */
static void set_state(uint8_t state, uint8_t error)
{
    if (P.state != state || P.error != error) {
        P.state = state;
        P.error = error;
        P.changes++;
    }
}

/* Updates the count of samples the playhead has reached (ExecStatus.
 * executed_index): the sample it is in, never more than what is loaded. */
static void track_executed(void)
{
    uint32_t reached = (uint32_t)P.head + 1;
    P.executed = reached < P.loaded ? reached : P.loaded;
}

/* The reported position and velocity at the playhead. */
static void output_at_head(void)
{
    uint32_t i = (uint32_t)P.head;
    double   f = P.head - (double)i;
    if (i >= P.loaded) {
        i = P.loaded - 1;
        f = 0.0;
    }
    const sample_t *a = &s_ring[SLOT(i)];
    const sample_t *b = (i + 1 < P.loaded) ? &s_ring[SLOT(i + 1)] : a;
    for (int j = 0; j < PLAYER_JOINTS; j++) {
        P.position[j] = a->position[j] + f * (b->position[j] - a->position[j]);
        P.velocity[j] = (a->velocity[j] + f * (b->velocity[j] - a->velocity[j])) * P.speed;
    }
}

/* Still where it is: empty the ring and hold. */
static void hold_here(uint8_t error)
{
    for (int j = 0; j < PLAYER_JOINTS; j++) {
        P.velocity[j] = 0.0;
    }
    P.speed  = 0.0;
    P.loaded = P.executed;
    set_state(ST_HOLDING, error);
}

/* The one way to stop: from the next tick the playback brakes (the
 * STOPPING tick). */
static void start_stop(uint8_t error)
{
    if (P.state == ST_FILLING) {
        /* Nothing has moved yet: nothing to brake. */
        P.executed = 0;
        hold_here(error);
        return;
    }
    if (P.state != ST_PLAYING) {
        return;
    }
    set_state(ST_STOPPING, error);
}

/* No trajectory: after CLEAR, or once the emergency stop is released. */
static void clear_to_idle(void)
{
    P.id        = 0;
    P.loaded    = 0;
    P.executed  = 0;
    P.period_ms = 0;
    P.last_in   = false;
    P.speed     = 0.0;
    P.changes++;
    set_state(ST_IDLE, ERR_NONE);
}

/* The emergency stop, as its sources ask for it now. The first source to
 * engage holds the playback where the last tick left it: no ramp, the ring
 * emptied, the drives cut. A second source adds itself; a release takes
 * only its own source away, and the last one goes back to IDLE. */
static void stop_apply(void)
{
    const uint8_t wanted = (uint8_t)atomic_load(&s_stop_wanted);
    if (wanted == P.stop) {
        return;
    }
    const uint8_t before = P.stop;
    P.stop = wanted;
    P.changes++;
    if (before == STOP_NONE) {
        P.stop_at_us = player_port_now_us();
        P.stop_head  = (P.state == ST_PLAYING || P.state == ST_STOPPING) ? P.head : -1.0;
        if (P.state == ST_FILLING) {
            P.executed = 0;
        } else if (P.state == ST_PLAYING || P.state == ST_STOPPING) {
            track_executed();
        }
        hold_here(ERR_ESTOP);
    } else if (wanted == STOP_NONE) {
        clear_to_idle();
    }
}

/* Starts the playback from the first sample at full rate. */
static void start_playing(void)
{
    P.head        = 0.0;
    P.speed       = 1.0;
    P.tick_us     = player_port_now_us();
    P.ever_played = true;
    track_executed();
    output_at_head();
    set_state(ST_PLAYING, ERR_NONE);
}

/* Whether a chunk's sample count is within the contract's 1..32. */
static bool count_ok(uint8_t count)
{
    return count >= 1 && count <= CHUNK_SAMPLES;
}

/* Copies a chunk's samples into the ring after the loaded ones, notes the
 * `last` mark, and starts playing once PLAYER_START_FILL samples are in or the
 * trajectory is complete. */
static void append(const player_chunk_t *c)
{
    for (uint32_t s = 0; s < c->count; s++) {
        sample_t *dst = &s_ring[SLOT(P.loaded + s)];
        memcpy(dst->position, &c->position[s * PLAYER_JOINTS], sizeof(dst->position));
        memcpy(dst->velocity, &c->velocity[s * PLAYER_JOINTS], sizeof(dst->velocity));
    }
    P.loaded += c->count;
    if (c->last) {
        P.last_in = true;
    }
    if (P.state == ST_FILLING && (P.loaded >= PLAYER_START_FILL || P.last_in)) {
        start_playing();
    }
}

/* The first chunk of a new trajectory id: resets the ring and takes the
 * chunk, or rejects it when it does not start at sample 0 or its period or
 * count is invalid. */
static player_chunk_result_t start_new(const player_chunk_t *c)
{
    P.id        = c->trajectory_id;
    P.loaded    = 0;
    P.executed  = 0;
    P.head      = 0.0;
    P.speed     = 0.0;
    P.last_in   = false;
    P.period_ms = c->period_ms;
    /* A new id is news even when the state reads the same. */
    P.changes++;
    if (c->first_index != 0 || c->period_ms == 0 || !count_ok(c->count)) {
        set_state(ST_HOLDING, ERR_REJECTED);
        return PLAYER_CHUNK_REJECTED;
    }
    set_state(ST_FILLING, ERR_NONE);
    append(c);
    return PLAYER_CHUNK_APPENDED;
}

/* ── Playback clock ─────────────────────────────────────────────────────── */

/* One step of the playback clock: applies the emergency stop first, then
 * advances the playhead (PLAYING) or brakes it along the path (STOPPING),
 * reports the position, and stops by itself when the ring runs dry or the
 * trajectory ends. Called every PLAYER_TICK_US by the port. */
void player_tick(void)
{
    const int64_t now = player_port_now_us();
    player_port_lock();
    const double dt_us = (double)(now - P.tick_us);
    P.tick_us = now;

    /* The emergency stop first: once it holds, nothing below plays. */
    stop_apply();

    if (P.state == ST_PLAYING) {
        const double end = (double)(P.loaded - 1);
        P.head += dt_us / period_us();
        if (P.last_in && P.head >= end) {
            P.head = end;
            output_at_head();
            P.executed = P.loaded;
            hold_here(ERR_NONE);
        } else {
            if (P.head > end) {
                P.head = end;
            }
            track_executed();
            output_at_head();
            if (!P.last_in && end - P.head <= brake_samples()) {
                start_stop(ERR_UNDERRUN);
            }
        }
    } else if (P.state == ST_STOPPING) {
        const double end  = (double)(P.loaded - 1);
        const double dt_s = dt_us / 1e6;
        double k = brake_rate(P.speed, dt_s);
        if (!P.last_in) {
            /* THE RING ENDS BEFORE THE PATH DOES. Whatever the joints may
             * take, the playback stops by the last sample it has: past it
             * there is no path to brake along. Harder than BRAKE_ACCEL if it
             * has to, which BRAKE_MARGIN is there to make rare. With the
             * `last` mark in there is no such end: the path itself comes to
             * rest there. */
            const double ahead_s = (end - P.head) * period_us() / 1e6;
            if (ahead_s <= 0.0) {
                k = INFINITY;
            } else if (P.speed * P.speed / (2.0 * ahead_s) > k) {
                k = P.speed * P.speed / (2.0 * ahead_s);
            }
        }
        double rate = isinf(k) ? 0.0 : P.speed - k * dt_s;
        if (rate < 0.0) {
            rate = 0.0;
        }
        P.head += 0.5 * (P.speed + rate) * dt_us / period_us();
        P.speed = rate;
        if (P.head >= end) {
            P.head = end;
            rate = 0.0;
        }
        track_executed();
        output_at_head();
        if (rate <= 0.0) {
            hold_here(P.error);
        }
    }
    player_port_unlock();
}

/* ── Interface ──────────────────────────────────────────────────────────── */

/* Empties the ring and goes to IDLE; the stop flags are cleared. */
void player_reset(void)
{
    player_port_lock();
    memset(&P, 0, sizeof(P));
    memset(s_ring, 0, sizeof(s_ring));
    atomic_store(&s_stop_wanted, 0u);
    P.state   = ST_IDLE;
    P.error   = ERR_NONE;
    P.tick_us = player_port_now_us();
    player_port_unlock();
}

/* Takes a chunk from the session, with the rules of WHAT IT DOES: refused
 * while a stop holds; a new id only when idle or holding; the next expected
 * index only, with the same period; and a chunk that breaks the contract
 * stops the trajectory. */
player_chunk_result_t player_offer_chunk(const player_chunk_t *c)
{
    player_chunk_result_t result = PLAYER_CHUNK_DROPPED;
    player_port_lock();
    /* A stop asked for before this chunk arrived acts before it. */
    stop_apply();
    const bool holds_one = P.state == ST_FILLING || P.state == ST_PLAYING ||
                           P.state == ST_STOPPING;
    if (P.stop != STOP_NONE) {
        /* Not REJECTED: ExecStatus.stop already says why. */
        result = PLAYER_CHUNK_STOPPED;
    } else if (c->trajectory_id == 0) {
        result = PLAYER_CHUNK_DROPPED;
    } else if (c->trajectory_id != P.id) {
        /* Another trajectory is loaded: the host preempts with STOP first. */
        result = holds_one ? PLAYER_CHUNK_DROPPED : start_new(c);
    } else if (P.state == ST_FILLING || P.state == ST_PLAYING) {
        if (P.last_in || c->first_index != P.loaded) {
            result = PLAYER_CHUNK_DROPPED;
        } else if (c->period_ms != P.period_ms || !count_ok(c->count) ||
                   c->count > free_slots()) {
            start_stop(ERR_REJECTED);
            result = PLAYER_CHUNK_REJECTED;
        } else {
            append(c);
            result = PLAYER_CHUNK_APPENDED;
        }
    }
    player_port_unlock();
    return result;
}

/* ExecCommand for the trajectory held: CLEAR frees a trajectory that is not
 * moving; anything else stops. Ignored for another id and while a stop
 * holds. */
void player_command(uint8_t command, uint32_t trajectory_id)
{
    player_port_lock();
    stop_apply();
    /* While the emergency stop holds the arm is already HOLDING, and only
     * the release takes it out of there. */
    if (P.stop == STOP_NONE && trajectory_id != 0 && trajectory_id == P.id) {
        const bool still = P.state == ST_FILLING || P.state == ST_HOLDING;
        if (command == CONTRACT_COMMAND_CLEAR && still) {
            clear_to_idle();
        } else {
            /* STOP, CLEAR on a moving arm, or a command this firmware does
             * not know: all of them stop, the harmless reading. */
            start_stop(ERR_STOPPED);
        }
    }
    player_port_unlock();
}

/* Test scenario 2 of the session: drops the ring ahead of the playhead down
 * to what a stop needs, so the playback finds it dry. */
void player_drain(void)
{
    player_port_lock();
    if (P.state == ST_PLAYING) {
        /* Keep only what a stop needs; the playback finds the ring dry on
         * its next tick and stops the way it would for a host that fell
         * behind. */
        const uint32_t keep = (uint32_t)P.head + 1 + (uint32_t)ceil(brake_samples());
        if (keep < P.loaded) {
            P.loaded = keep;
        }
        P.last_in = false;
    } else if (P.state == ST_FILLING) {
        start_stop(ERR_UNDERRUN);
    }
    player_port_unlock();
}

/* Sets or clears one source's bit in the wanted stop flags. */
static void stop_source(unsigned bit, bool on)
{
    if (on) {
        atomic_fetch_or(&s_stop_wanted, bit);
    } else {
        atomic_fetch_and(&s_stop_wanted, ~bit);
    }
}

/* The physical button as a source of the stop. */
void player_set_estop(bool pressed)
{
    stop_source(STOP_BUTTON, pressed);
}

bool player_estop_pressed(void)
{
    return (atomic_load(&s_stop_wanted) & STOP_BUTTON) != 0;
}

void player_set_stop_source(uint8_t bit, bool on)
{
    stop_source(bit, on);
}

void player_set_host_stop(bool engaged)
{
    stop_source(STOP_HOST, engaged);
}

/* The STOP_* bits holding now, after applying any flag waiting. */
uint8_t player_stop(void)
{
    player_port_lock();
    stop_apply();
    const uint8_t stop = P.stop;
    player_port_unlock();
    return stop;
}

double player_playhead(void)
{
    player_port_lock();
    const bool moving = P.state == ST_PLAYING || P.state == ST_STOPPING;
    const double head = moving ? P.head : -1.0;
    player_port_unlock();
    return head;
}

void player_last_stop(int64_t *at_us, double *head)
{
    player_port_lock();
    *at_us = P.stop_at_us;
    *head  = P.stop_head;
    player_port_unlock();
}

/* Fills `out` with the status in one piece, under the lock. */
void player_status(player_status_t *out)
{
    player_port_lock();
    stop_apply();
    out->trajectory_id  = P.id;
    out->executed_index = P.executed;
    out->loaded_index   = P.loaded;
    out->free_slots     = free_slots();
    out->ring_capacity  = PLAYER_RING_CAPACITY;
    out->period_ms      = P.period_ms;
    out->state          = P.state;
    out->error          = P.error;
    out->stop           = P.stop;

    player_port_unlock();
}

uint32_t player_changes(void)
{
    player_port_lock();
    const uint32_t changes = P.changes;
    player_port_unlock();
    return changes;
}

bool player_output(double position[PLAYER_JOINTS], double velocity[PLAYER_JOINTS])
{
    player_port_lock();
    const bool played = P.ever_played;
    memcpy(position, P.position, sizeof(P.position));
    memcpy(velocity, P.velocity, sizeof(P.velocity));
    player_port_unlock();
    return played;
}
