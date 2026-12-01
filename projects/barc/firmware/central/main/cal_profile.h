/*
 * cal_profile.h - the calibration tests' motions (PLAN.md, "Calibration",
 * rows 2-4; Stage 7). One joint moves, relative to where it stands; the
 * firmware streams setpoint and readings and the host analyses them
 * (tools/cal_analyze.py). Pure logic: the host tests compile it
 * (test/test_cal_profile.c).
 *
 * | Test      | Motion (s0: where the joint stands)                             |
 * |-----------|------------------------------------------------------------------|
 * | reduction | dwell 1 s, move to s0+amp, dwell 1 s, back to s0, dwell 1 s      |
 * | backlash  | dwell 1 s, then `reps` times: to s0-amp and up to s0, dwell      |
 * |           | 1.5 s; to s0+amp and down to s0, dwell 1.5 s                     |
 * | step      | dwell 1 s, the setpoint jumps to s0+amp, dwell 2 s, jumps back,  |
 * |           | dwell 2 s                                                         |
 * | sweep     | dwell 1 s, s0 + amp sin(2 pi (f0 t + (f1-f0) t^2 / 2T)) for T s, |
 * |           | dwell 1 s                                                         |
 *
 * Moves are trapezoids at CAL_MOVE_FRACTION of the joint's max velocity and
 * acceleration. A jump is a jump of the setpoint: the step follower (and the
 * PID) decide how the joint gets there, within the joint's limits -- that is
 * what the step test measures. A sweep whose speed or acceleration would
 * pass CAL_SWEEP_FRACTION of the joint's limits is refused.
 */
#ifndef BARC_CAL_PROFILE_H
#define BARC_CAL_PROFILE_H

#include <stdbool.h>
#include <stddef.h>

#define CAL_MOVE_FRACTION   0.25
#define CAL_SWEEP_FRACTION  0.50
#define CAL_MAX_SEGMENTS    48

#define CAL_AMP_MIN_DEG     0.5
#define CAL_AMP_MAX_DEG     45.0
#define CAL_STEP_MAX_DEG    10.0
#define CAL_REPS_MAX        10
#define CAL_FREQ_MAX_HZ     10.0
#define CAL_SWEEP_MIN_S     2.0
#define CAL_SWEEP_MAX_S     60.0

typedef enum { CAL_REDUCTION, CAL_BACKLASH, CAL_STEP, CAL_SWEEP } cal_kind_t;

typedef struct {
    cal_kind_t kind;
    double amp_deg;
    int    reps;                /* backlash */
    double f0, f1, seconds;     /* sweep */
} cal_params_t;

typedef enum { SEG_DWELL, SEG_MOVE, SEG_JUMP, SEG_CHIRP } cal_seg_kind_t;

typedef struct {
    cal_seg_kind_t kind;
    double to;                  /* MOVE, JUMP: where, rad */
    double duration;            /* s (MOVE: computed when it starts) */
} cal_seg_t;

typedef struct {
    cal_seg_t seg[CAL_MAX_SEGMENTS];
    int    count, cur;
    double t;                   /* in the current segment, s */
    double s0, pos, from;       /* rad: the start, the setpoint, the move's start */
    double vel, acc;            /* the moves' limits */
    double amp, f0, f1, T;      /* the sweep */
    bool   done;
} cal_profile_t;

/* Build the test for a joint standing at `start` (rad) whose limits are
 * vmax and amax. False, and why, when a parameter is out of range. */
bool cal_profile_start(cal_profile_t *p, const cal_params_t *params, double start,
                       double vmax, double amax, char *why, size_t size);

/* Advance by dt: the setpoint now (rad). Returns false once the test is over
 * (the setpoint then stays at its last value, s0). */
bool cal_profile_next(cal_profile_t *p, double dt, double *setpoint);

/* How long the whole test lasts, s. */
double cal_profile_duration(const cal_profile_t *p);

const char *cal_kind_name(cal_kind_t k);

/* The console's `cal` arguments:
 *   reduction J DEG | backlash J DEG [REPS] | step J DEG |
 *   sweep J DEG F0 F1 SECONDS | stop
 * Fills the parameters and the joint (1..6); *stop is true for `cal stop`.
 * False, and why, when the line is not one of those. */
bool cal_parse(const char *args, cal_params_t *out, int *joint, bool *stop, char *why,
               size_t size);

#endif /* BARC_CAL_PROFILE_H */
