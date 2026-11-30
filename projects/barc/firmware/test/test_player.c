/*
 * test_player.c - the trajectory ring and its braking (central/main/player.c),
 * on the host, with a clock moved by hand.
 *
 * A small host plays BARC's side of the contract: it ships a trajectory in
 * chunks of 32 only while the ring has room for a whole one, marks the last,
 * and the test ticks the player at its real period (PLAYER_TICK_US). Each
 * case checks what arm_interfaces/README.md says the firmware must do.
 */
#include <math.h>
#include <string.h>

#include "arm_default.h"
#include "player.h"
#include "player_port_host.h"
#include "test_util.h"

#define J        PLAYER_JOINTS
#define CHUNK    CONTRACT_SAMPLES_PER_CHUNK
#define PERIOD   10                   /* ms per sample, as arm_control sends */
#define MAX_N    1000

static const double STOP_ACCEL[J] = ARM_STOP_ACCEL;
static const double MAX_ACCEL[J]  = ARM_JOINT_MAX_ACCEL;

/* A constant-velocity path: joint j moves at VEL[j] from 0. */
static const double VEL[J] = {0.30, 0.20, -0.20, 0.30, 0.30, -0.30};

static float s_pos[MAX_N * J];
static float s_vel[MAX_N * J];
static uint32_t s_n;        /* samples in the trajectory */
static uint32_t s_sent;     /* next sample the host sends */
static uint32_t s_id = 1;

static void make_path(uint32_t n)
{
    s_n = n;
    s_sent = 0;
    for (uint32_t s = 0; s < n; s++) {
        for (int j = 0; j < J; j++) {
            s_pos[s * J + j] = (float)(VEL[j] * s * PERIOD / 1000.0);
            s_vel[s * J + j] = (float)VEL[j];
        }
    }
}

static player_chunk_result_t send_chunk(uint32_t id, uint32_t first, uint8_t count, bool last)
{
    const player_chunk_t c = {
        .trajectory_id = id,
        .first_index   = first,
        .period_ms     = PERIOD,
        .last          = last,
        .count         = count,
        .position      = &s_pos[first * J],
        .velocity      = &s_vel[first * J],
    };
    return player_offer_chunk(&c);
}

/* The host's flow control: a chunk only when a whole one fits. With
 * `upto` below s_n the host stops sending there (a host that fell behind). */
static void feed(uint32_t upto, bool mark_last)
{
    player_status_t st;
    for (;;) {
        player_status(&st);
        if (s_sent >= upto) {
            return;
        }
        const uint32_t left = upto - s_sent;
        const uint8_t count = (uint8_t)(left < CHUNK ? left : CHUNK);
        if (st.free_slots < count) {
            return;
        }
        const bool last = mark_last && s_sent + count == s_n;
        if (send_chunk(s_id, s_sent, count, last) != PLAYER_CHUNK_APPENDED) {
            return;
        }
        s_sent += count;
    }
}

static void tick(void)
{
    host_clock_advance(PLAYER_TICK_US);
    player_tick();
}

static void start_case(uint32_t n)
{
    host_clock_set(1000000);
    player_reset();
    s_id++;
    make_path(n);
}

static uint8_t state(void)
{
    player_status_t st;
    player_status(&st);
    return st.state;
}

static uint8_t error(void)
{
    player_status_t st;
    player_status(&st);
    return st.error;
}

/* ── Cases ──────────────────────────────────────────────────────────────── */

static void test_braking_table(void)
{
    for (int j = 0; j < J; j++) {
        CHECK(fabs(STOP_ACCEL[j] - ARM_STOP_ACCEL_FRACTION * MAX_ACCEL[j]) < 1e-9);
    }
}

static void test_idle(void)
{
    start_case(0);
    player_status_t st;
    player_status(&st);
    CHECK(st.state == CONTRACT_STATE_IDLE);
    CHECK(st.error == CONTRACT_ERROR_NONE);
    CHECK(st.ring_capacity == PLAYER_RING_CAPACITY);
    CHECK(st.free_slots == PLAYER_RING_CAPACITY);
    CHECK(st.stop == CONTRACT_STOP_NONE);
    CHECK(st.energised);
    double p[J], v[J];
    CHECK(!player_output(p, v));
}

/* Plays to the end: the start fill, the playhead's pace, the last position
 * held, every sample executed. */
static void test_play_to_end(void)
{
    start_case(300);
    send_chunk(s_id, 0, CHUNK, false);
    s_sent = CHUNK;
    CHECK(state() == CONTRACT_STATE_FILLING);           /* 32 < start fill */
    feed(s_n, true);
    CHECK(state() == CONTRACT_STATE_PLAYING);

    int ticks = 0;
    while (state() == CONTRACT_STATE_PLAYING && ticks < 10000) {
        tick();
        feed(s_n, true);
        ticks++;
    }
    player_status_t st;
    player_status(&st);
    CHECK(st.state == CONTRACT_STATE_HOLDING);
    CHECK(st.error == CONTRACT_ERROR_NONE);
    CHECK(st.executed_index == 300);
    /* 299 sample periods of 10 ms, at 2 ms a tick. */
    const double played_ms = ticks * PLAYER_TICK_US / 1000.0;
    CHECK(fabs(played_ms - 2990.0) <= 2.0);
    double p[J], v[J];
    CHECK(player_output(p, v));
    for (int j = 0; j < J; j++) {
        CHECK(fabs(p[j] - s_pos[299 * J + j]) < 1e-6);
        CHECK(v[j] == 0.0);
    }
}

/* Follows the ring while playing: every reported position lies on the path
 * at the playhead. */
static void test_follows_path(void)
{
    start_case(200);
    feed(s_n, true);
    for (int t = 0; t < 500 && state() == CONTRACT_STATE_PLAYING; t++) {
        tick();
        feed(s_n, true);
        const double head = player_playhead();
        double p[J], v[J];
        player_output(p, v);
        if (head >= 0.0) {
            for (int j = 0; j < J; j++) {
                CHECK(fabs(p[j] - VEL[j] * head * PERIOD / 1000.0) < 1e-5);
            }
        }
    }
}

/* STOP brakes along the path: no joint decelerates harder than its
 * ARM_STOP_ACCEL, the joint that binds decelerates at it, and the stop
 * lasts max(|v| / a) and covers half of it in path time. */
static void test_stop_along_path(void)
{
    start_case(400);
    feed(s_n, true);
    for (int t = 0; t < 500; t++) {           /* 1 s in */
        tick();
        feed(s_n, true);
    }
    CHECK(state() == CONTRACT_STATE_PLAYING);
    double p0[J], v_prev[J];
    player_output(p0, v_prev);
    const double head0 = player_playhead();

    player_command(CONTRACT_COMMAND_STOP, s_id);
    CHECK(state() == CONTRACT_STATE_STOPPING);
    CHECK(error() == CONTRACT_ERROR_STOPPED);

    double worst_ratio = 0.0;     /* deceleration / STOP_ACCEL, worst joint */
    int ticks = 0;
    while (state() == CONTRACT_STATE_STOPPING && ticks < 5000) {
        tick();
        ticks++;
        double p[J], v[J];
        player_output(p, v);
        for (int j = 0; j < J; j++) {
            const double decel = (fabs(v_prev[j]) - fabs(v[j])) / (PLAYER_TICK_US / 1e6);
            const double ratio = decel / STOP_ACCEL[j];
            if (ratio > worst_ratio) {
                worst_ratio = ratio;
            }
            v_prev[j] = v[j];
        }
    }
    CHECK(state() == CONTRACT_STATE_HOLDING);
    CHECK(error() == CONTRACT_ERROR_STOPPED);
    CHECK(worst_ratio <= 1.0 + 1e-6);
    CHECK(worst_ratio >= 0.99);       /* the binding joint brakes at its limit */

    double t_stop = 0.0;              /* max |v| / a: the stop's length */
    for (int j = 0; j < J; j++) {
        if (fabs(VEL[j]) / STOP_ACCEL[j] > t_stop) {
            t_stop = fabs(VEL[j]) / STOP_ACCEL[j];
        }
    }
    const double stop_ms = ticks * PLAYER_TICK_US / 1000.0;
    CHECK(fabs(stop_ms - t_stop * 1000.0) <= 2.0 * PLAYER_TICK_US / 1000.0);

    /* Along the path: the playhead advanced half the stop in path time, and
     * the arm stays on the path. */
    double p[J], v[J];
    player_output(p, v);
    const double head_samples = (t_stop / 2.0) * 1000.0 / PERIOD;
    for (int j = 0; j < J; j++) {
        const double expected = p0[j] + VEL[j] * head_samples * PERIOD / 1000.0;
        CHECK(fabs(p[j] - expected) < 0.002 * fabs(VEL[j]) + 1e-4);
        CHECK(v[j] == 0.0);
    }
    (void)head0;

    /* Still afterwards, and the next trajectory plays. */
    for (int t = 0; t < 50; t++) {
        tick();
    }
    double p2[J];
    player_output(p2, v);
    for (int j = 0; j < J; j++) {
        CHECK(p2[j] == p[j]);
    }
    s_id++;
    make_path(100);
    feed(s_n, true);
    CHECK(state() == CONTRACT_STATE_PLAYING);
}

/* The host falls behind: the ring runs dry before the `last` mark, and the
 * playback brakes within what it has, never past the last sample loaded,
 * and still within ARM_STOP_ACCEL (BRAKE_MARGIN). */
static void test_underrun(void)
{
    start_case(400);
    feed(96, false);                          /* 0.96 s, then nothing */
    CHECK(state() == CONTRACT_STATE_PLAYING);
    double v_prev[J] = {0};
    double worst_ratio = 0.0;
    for (int t = 0; t < 1000 && state() != CONTRACT_STATE_HOLDING; t++) {
        tick();
        double p[J], v[J];
        player_output(p, v);
        if (state() == CONTRACT_STATE_STOPPING || state() == CONTRACT_STATE_HOLDING) {
            for (int j = 0; j < J; j++) {
                const double decel = (fabs(v_prev[j]) - fabs(v[j])) / (PLAYER_TICK_US / 1e6);
                if (decel / STOP_ACCEL[j] > worst_ratio) {
                    worst_ratio = decel / STOP_ACCEL[j];
                }
            }
        }
        memcpy(v_prev, v, sizeof(v));
    }
    player_status_t st;
    player_status(&st);
    CHECK(st.state == CONTRACT_STATE_HOLDING);
    CHECK(st.error == CONTRACT_ERROR_UNDERRUN);
    CHECK(st.executed_index <= 96);
    CHECK(worst_ratio <= 1.0 + 1e-6);
    double p[J], v[J];
    player_output(p, v);
    for (int j = 0; j < J; j++) {
        CHECK(fabs(p[j]) <= fabs(s_pos[95 * J + j]) + 1e-6);
    }
}

/* Which chunks the ring takes: the next one only. */
static void test_chunk_rules(void)
{
    start_case(200);
    CHECK(send_chunk(s_id, 0, CHUNK, false) == PLAYER_CHUNK_APPENDED);
    CHECK(send_chunk(s_id, 0, CHUNK, false) == PLAYER_CHUNK_DROPPED);      /* repeated */
    CHECK(send_chunk(s_id, 64, CHUNK, false) == PLAYER_CHUNK_DROPPED);     /* a gap */
    CHECK(send_chunk(s_id + 7, 0, CHUNK, false) == PLAYER_CHUNK_DROPPED);  /* another id */
    CHECK(send_chunk(0, 0, CHUNK, false) == PLAYER_CHUNK_DROPPED);         /* id 0 */
    CHECK(send_chunk(s_id, CHUNK, CHUNK, false) == PLAYER_CHUNK_APPENDED);
    player_status_t st;
    player_status(&st);
    CHECK(st.loaded_index == 64);
    CHECK(st.free_slots == PLAYER_RING_CAPACITY - (st.loaded_index - st.executed_index));

    /* A new trajectory must start at sample 0. */
    start_case(200);
    CHECK(send_chunk(s_id, CHUNK, CHUNK, false) == PLAYER_CHUNK_REJECTED);
    CHECK(state() == CONTRACT_STATE_HOLDING);
    CHECK(error() == CONTRACT_ERROR_REJECTED);
    player_command(CONTRACT_COMMAND_CLEAR, s_id);
    CHECK(state() == CONTRACT_STATE_IDLE);

    /* A chunk with a count of 0 breaks the contract too. */
    start_case(200);
    CHECK(send_chunk(s_id, 0, 0, false) == PLAYER_CHUNK_REJECTED);
}

/* More than the ring has room for breaks the contract: the trajectory
 * stops along its path. */
static void test_overflow(void)
{
    start_case(MAX_N);
    uint32_t first = 0;
    for (int i = 0; i < 12; i++) {                /* 384 of 400 */
        CHECK(send_chunk(s_id, first, CHUNK, false) == PLAYER_CHUNK_APPENDED);
        first += CHUNK;
    }
    CHECK(state() == CONTRACT_STATE_PLAYING);
    CHECK(send_chunk(s_id, first, CHUNK, false) == PLAYER_CHUNK_REJECTED);
    CHECK(state() == CONTRACT_STATE_STOPPING);
    CHECK(error() == CONTRACT_ERROR_REJECTED);
}

/* The emergency stop: within a tick, no ramp, the ring emptied, the drives
 * reported cut, chunks dropped; two sources latched apart. */
static void test_estop(void)
{
    start_case(400);
    feed(s_n, true);
    for (int t = 0; t < 250; t++) {
        tick();
        feed(s_n, true);
    }
    double p_before[J], v[J];
    player_output(p_before, v);

    player_set_host_stop(true);
    tick();
    player_status_t st;
    player_status(&st);
    CHECK(st.state == CONTRACT_STATE_HOLDING);
    CHECK(st.error == CONTRACT_ERROR_ESTOP);
    CHECK(st.stop == CONTRACT_STOP_HOST);
    CHECK(!st.energised);
    CHECK(st.loaded_index == st.executed_index);      /* the ring emptied */
    double p[J];
    player_output(p, v);
    for (int j = 0; j < J; j++) {
        CHECK(p[j] == p_before[j]);                   /* held where it was: no ramp */
        CHECK(v[j] == 0.0);
    }
    for (int t = 0; t < 20; t++) {
        tick();
    }
    player_output(p, v);
    for (int j = 0; j < J; j++) {
        CHECK(p[j] == p_before[j]);
    }

    /* Chunks are dropped while it holds, of any trajectory. */
    CHECK(send_chunk(s_id, st.loaded_index, CHUNK, false) == PLAYER_CHUNK_STOPPED);
    CHECK(send_chunk(s_id + 1, 0, CHUNK, false) == PLAYER_CHUNK_STOPPED);

    /* The button on top: both; each source releases only itself. */
    player_set_estop(true);
    CHECK(player_stop() == CONTRACT_STOP_BOTH);
    player_set_host_stop(false);
    CHECK(player_stop() == CONTRACT_STOP_BUTTON);
    CHECK(state() == CONTRACT_STATE_HOLDING);
    player_set_estop(false);
    player_status(&st);
    CHECK(st.stop == CONTRACT_STOP_NONE);
    CHECK(st.state == CONTRACT_STATE_IDLE);
    CHECK(st.trajectory_id == 0);
    /* Stage 2 keeps the link mock's behaviour: released, the drives are
     * reported powered again. PLAN.md, decision 2 (they stay off until
     * Drives) arrives with the contract's version 2 (Stage 3). */
    CHECK(st.energised);
}

/* The status is published on every change: the counter moves with them. */
static void test_changes(void)
{
    start_case(100);
    const uint32_t c0 = player_changes();
    feed(s_n, true);
    CHECK(player_changes() != c0);
    const uint32_t c1 = player_changes();
    tick();
    CHECK(player_changes() == c1);    /* playing on: no change */
    player_set_host_stop(true);
    CHECK(player_stop() == CONTRACT_STOP_HOST);
    CHECK(player_changes() != c1);
    player_set_host_stop(false);
    (void)player_stop();
}

int main(void)
{
    test_braking_table();
    test_idle();
    test_play_to_end();
    test_follows_path();
    test_stop_along_path();
    test_underrun();
    test_chunk_rules();
    test_overflow();
    test_estop();
    test_changes();
    return TEST_RESULT();
}
