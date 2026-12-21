// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * cal_profile.c - the calibration tests' motions (cal_profile.h).
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "cal_profile.h"

#define DEG (M_PI / 180.0)

/* The test's name as the console and the log say it. */
const char *cal_kind_name(cal_kind_t k)
{
    switch (k) {
    case CAL_REDUCTION: return "reduction";
    case CAL_BACKLASH:  return "backlash";
    case CAL_STEP:      return "step";
    case CAL_SWEEP:     return "sweep";
    }
    return "?";
}

/* Appends a segment, if there is room. */
static void add(cal_profile_t *p, cal_seg_kind_t kind, double to, double duration)
{
    if (p->count < CAL_MAX_SEGMENTS) {
        p->seg[p->count++] = (cal_seg_t){.kind = kind, .to = to, .duration = duration};
    }
}

/* A trapezoid (or triangle) over distance d at v, a: its duration. */
static double move_time(double d, double v, double a)
{
    d = fabs(d);
    if (d * a <= v * v) {
        return 2.0 * sqrt(d / a);                   /* never reaches v */
    }
    return d / v + v / a;
}

/* Where the trapezoid is after t, as a fraction-free distance from 0. */
static double move_at(double d, double v, double a, double t)
{
    const double sign = d < 0 ? -1.0 : 1.0;
    d = fabs(d);
    const double T = move_time(d, v, a);
    if (t >= T) {
        return sign * d;
    }
    double vp = v;
    if (d * a <= v * v) {
        vp = sqrt(d * a);                           /* the triangle's peak */
    }
    const double ta = vp / a;                       /* accelerating */
    double s;
    if (t < ta) {
        s = 0.5 * a * t * t;
    } else if (t < T - ta) {
        s = 0.5 * a * ta * ta + vp * (t - ta);
    } else {
        const double r = T - t;
        s = d - 0.5 * a * r * r;
    }
    return sign * s;
}

/* Checks the parameters against the joint's limits and lays out the test's
 * segments, with each move's duration. */
bool cal_profile_start(cal_profile_t *p, const cal_params_t *q, double start, double vmax,
                       double amax, char *why, size_t size)
{
    memset(p, 0, sizeof *p);
    p->s0 = p->pos = start;
    p->vel = vmax * CAL_MOVE_FRACTION;
    p->acc = amax * CAL_MOVE_FRACTION;
    const double amp = q->amp_deg * DEG;
    const double top = q->kind == CAL_STEP ? CAL_STEP_MAX_DEG : CAL_AMP_MAX_DEG;
    if (!(q->amp_deg >= CAL_AMP_MIN_DEG && q->amp_deg <= top) || !(vmax > 0) || !(amax > 0)) {
        snprintf(why, size, "amplitude %.4g deg: %.1f to %.0f", q->amp_deg, CAL_AMP_MIN_DEG, top);
        return false;
    }
    add(p, SEG_DWELL, 0, 1.0);
    switch (q->kind) {
    case CAL_REDUCTION:
        add(p, SEG_MOVE, start + amp, 0);
        add(p, SEG_DWELL, 0, 1.0);
        add(p, SEG_MOVE, start, 0);
        add(p, SEG_DWELL, 0, 1.0);
        break;
    case CAL_BACKLASH:
        if (q->reps < 1 || q->reps > CAL_REPS_MAX) {
            snprintf(why, size, "repetitions: 1 to %d", CAL_REPS_MAX);
            return false;
        }
        for (int r = 0; r < q->reps; r++) {
            add(p, SEG_MOVE, start - amp, 0);
            add(p, SEG_MOVE, start, 0);             /* approached going up */
            if (q->wait) {
                add(p, SEG_DWELL, 0, 0.5);          /* settle, then the operator */
                add(p, SEG_WAIT, +1, 0);
            } else {
                add(p, SEG_DWELL, 0, 1.5);
            }
            add(p, SEG_MOVE, start + amp, 0);
            add(p, SEG_MOVE, start, 0);             /* approached going down */
            if (q->wait) {
                add(p, SEG_DWELL, 0, 0.5);
                add(p, SEG_WAIT, -1, 0);
            } else {
                add(p, SEG_DWELL, 0, 1.5);
            }
        }
        break;
    case CAL_STEP:
        add(p, SEG_JUMP, start + amp, 0);
        add(p, SEG_DWELL, 0, 2.0);
        add(p, SEG_JUMP, start, 0);
        add(p, SEG_DWELL, 0, 2.0);
        break;
    case CAL_SWEEP: {
        const double w1 = 2.0 * M_PI * q->f1;
        if (!(q->f0 > 0 && q->f1 >= q->f0 && q->f1 <= CAL_FREQ_MAX_HZ)) {
            snprintf(why, size, "frequencies: 0 < f0 <= f1 <= %.0f Hz", CAL_FREQ_MAX_HZ);
            return false;
        }
        if (!(q->seconds >= CAL_SWEEP_MIN_S && q->seconds <= CAL_SWEEP_MAX_S)) {
            snprintf(why, size, "duration: %.0f to %.0f s", CAL_SWEEP_MIN_S, CAL_SWEEP_MAX_S);
            return false;
        }
        if (amp * w1 > CAL_SWEEP_FRACTION * vmax || amp * w1 * w1 > CAL_SWEEP_FRACTION * amax) {
            snprintf(why, size, "too fast for the joint: lower the amplitude or f1");
            return false;
        }
        p->amp = amp;
        p->f0 = q->f0;
        p->f1 = q->f1;
        p->T = q->seconds;
        add(p, SEG_CHIRP, start, q->seconds);
        add(p, SEG_DWELL, 0, 1.0);
        break;
    }
    }
    /* The moves' durations, from where each starts. */
    double at = start;
    for (int i = 0; i < p->count; i++) {
        cal_seg_t *s = &p->seg[i];
        if (s->kind == SEG_MOVE) {
            s->duration = move_time(s->to - at, p->vel, p->acc);
            at = s->to;
        } else if (s->kind == SEG_JUMP) {
            at = s->to;
        }
    }
    for (int i = 0; i < p->count; i++) {
        if (p->seg[i].kind == SEG_WAIT) {
            p->seg[i].duration = 0;             /* its end is the release */
        }
    }
    p->from = start;
    return true;
}

/* The sum of the segments' durations; a wait counts as 0. */
double cal_profile_duration(const cal_profile_t *p)
{
    double d = 0;
    for (int i = 0; i < p->count; i++) {
        d += p->seg[i].duration;
    }
    return d;
}

/* Moves the clock by `dt` and computes the setpoint, passing to the next
 * segment (carrying the time left) when one ends; a wait holds until
 * released. */
bool cal_profile_next(cal_profile_t *p, double dt, double *setpoint)
{
    p->t += dt;
    while (!p->done) {
        const cal_seg_t *s = &p->seg[p->cur];
        if (s->kind == SEG_JUMP) {
            p->pos = s->to;
        } else if (s->kind == SEG_MOVE) {
            p->pos = p->from + move_at(s->to - p->from, p->vel, p->acc, fmin(p->t, s->duration));
        } else if (s->kind == SEG_CHIRP) {
            const double t = fmin(p->t, p->T);
            const double phase = p->f0 * t + (p->f1 - p->f0) * t * t / (2.0 * p->T);
            p->pos = p->s0 + p->amp * sin(2.0 * M_PI * phase);
            if (p->t >= p->T) {
                p->pos = p->s0;
            }
        }
        if (s->kind == SEG_WAIT) {
            if (!p->released) {
                p->t = 0;                           /* holds where it is */
                break;
            }
            p->released = false;
        } else if (p->t < s->duration) {
            break;
        }
        /* The segment is over: on to the next, carrying the time left. */
        p->t -= s->duration;
        if (s->kind == SEG_MOVE || s->kind == SEG_JUMP) {
            p->pos = s->to;
        }
        p->from = p->pos;
        if (++p->cur >= p->count) {
            p->done = true;
        } else if (p->seg[p->cur].kind == SEG_WAIT) {
            p->waits++;
            p->released = false;
        }
    }
    *setpoint = p->pos;
    return !p->done;
}

/* Parses the console's `cal` arguments (see cal_profile.h). */
bool cal_parse(const char *args, cal_params_t *out, int *joint, bool *stop, bool *next,
               char *why, size_t size)
{
    static const char *USAGE =
        "cal reduction J DEG | backlash J DEG [REPS] | step J DEG | sweep J DEG F0 F1 S | stop | next";
    char kind[16] = "";
    double v[5] = {0};
    int n = sscanf(args, "%15s %lf %lf %lf %lf %lf", kind, &v[0], &v[1], &v[2], &v[3], &v[4]);
    memset(out, 0, sizeof *out);
    *stop = false;
    *next = false;
    *joint = 0;
    if (n >= 1 && strcmp(kind, "stop") == 0 && n == 1) {
        *stop = true;
        return true;
    }
    if (n >= 1 && strcmp(kind, "next") == 0 && n == 1) {
        *next = true;
        return true;
    }
    int want_min, want_max;
    if (strcmp(kind, "reduction") == 0) {
        out->kind = CAL_REDUCTION;
        want_min = want_max = 3;
    } else if (strcmp(kind, "backlash") == 0) {
        out->kind = CAL_BACKLASH;
        want_min = 3;
        want_max = 4;
    } else if (strcmp(kind, "step") == 0) {
        out->kind = CAL_STEP;
        want_min = want_max = 3;
    } else if (strcmp(kind, "sweep") == 0) {
        out->kind = CAL_SWEEP;
        want_min = want_max = 6;
    } else {
        snprintf(why, size, "%s", USAGE);
        return false;
    }
    if (n < want_min || n > want_max || v[0] != floor(v[0]) || v[0] < 1 || v[0] > 6) {
        snprintf(why, size, "%s", USAGE);
        return false;
    }
    *joint = (int)v[0];
    out->amp_deg = v[1];
    out->reps = out->kind == CAL_BACKLASH ? (n == 4 ? (int)v[2] : 3) : 0;
    if (out->kind == CAL_BACKLASH && n == 4 && v[2] != floor(v[2])) {
        snprintf(why, size, "%s", USAGE);
        return false;
    }
    if (out->kind == CAL_SWEEP) {
        out->f0 = v[2];
        out->f1 = v[3];
        out->seconds = v[4];
    }
    return true;
}

/* Ends the wait the test is in, if it is in one. */
void cal_profile_release(cal_profile_t *p)
{
    if (!p->done && p->seg[p->cur].kind == SEG_WAIT) {
        p->released = true;
    }
}

/* Whether the test is in a wait; if so, its direction and number. */
bool cal_profile_waiting(const cal_profile_t *p, int *dir, int *number)
{
    if (p->done || p->seg[p->cur].kind != SEG_WAIT) {
        return false;
    }
    *dir = p->seg[p->cur].to > 0 ? 1 : -1;
    *number = p->waits;
    return true;
}
