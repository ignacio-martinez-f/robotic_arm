// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * test_cal_profile.c - the calibration tests' motions
 * (central/main/cal_profile.c).
 */
#include <math.h>
#include <string.h>

#include "cal_profile.h"
#include "test_util.h"

#define DEG (M_PI / 180.0)
#define DT 0.002
#define VMAX 2.0
#define AMAX 1.0

static char why[96];

/* Runs a test to its end: the setpoints, at most n. */
static int play(cal_profile_t *p, double *out, int n)
{
    int k = 0;
    double s;
    while (cal_profile_next(p, DT, &s) && k < n) {
        out[k++] = s;
    }
    return k;
}

static double buf[200000];

static void test_reduction(void)
{
    cal_profile_t p;
    const cal_params_t q = {.kind = CAL_REDUCTION, .amp_deg = 30.0};
    CHECK(cal_profile_start(&p, &q, 0.5, VMAX, AMAX, why, sizeof why));
    const int n = play(&p, buf, 200000);
    CHECK(fabs(n * DT - cal_profile_duration(&p)) < 2 * DT);
    double top = -1e9, vmax = 0, amax = 0;
    for (int k = 1; k < n; k++) {
        top = fmax(top, buf[k]);
        const double v = (buf[k] - buf[k - 1]) / DT;
        vmax = fmax(vmax, fabs(v));
        if (k > 1) {
            amax = fmax(amax, fabs(v - (buf[k - 1] - buf[k - 2]) / DT) / DT);
        }
    }
    CHECK(fabs(top - (0.5 + 30 * DEG)) < 1e-9);
    CHECK(vmax <= VMAX * CAL_MOVE_FRACTION + 1e-6);
    CHECK(amax <= AMAX * CAL_MOVE_FRACTION * 1.01 + 1e-6);
    CHECK(fabs(buf[0] - 0.5) < 1e-12);              /* the first dwell */
    double s;
    CHECK(!cal_profile_next(&p, DT, &s) && fabs(s - 0.5) < 1e-12);  /* back where it was */
}

/* Each dwell of the backlash test is approached from the side it says. */
static void test_backlash(void)
{
    cal_profile_t p;
    const cal_params_t q = {.kind = CAL_BACKLASH, .amp_deg = 5.0, .reps = 3};
    CHECK(cal_profile_start(&p, &q, 0.0, VMAX, AMAX, why, sizeof why));
    const int n = play(&p, buf, 200000);
    int dwells = 0, up = 0, down = 0, still = 0;
    double before = 0;
    for (int k = 1; k < n; k++) {
        if (buf[k] == buf[k - 1] && buf[k] == 0.0) {
            if (++still == 1 && k > 600) {           /* a dwell begins (past the first) */
                dwells++;
                if (before < 0) {
                    up++;
                } else {
                    down++;
                }
            }
        } else {
            still = 0;
            if (buf[k] != 0.0) {
                before = buf[k];          /* the side it comes from */
            }
        }
    }
    CHECK(dwells == 6 && up == 3 && down == 3);
    if (!(dwells == 6 && up == 3 && down == 3)) {
        fprintf(stderr, "  dwells %d up %d down %d\n", dwells, up, down);
    }
    const cal_params_t bad = {.kind = CAL_BACKLASH, .amp_deg = 5.0, .reps = 0};
    CHECK(!cal_profile_start(&p, &bad, 0.0, VMAX, AMAX, why, sizeof why));
    CHECK(strstr(why, "repetitions") != NULL);
}

static void test_step(void)
{
    cal_profile_t p;
    const cal_params_t q = {.kind = CAL_STEP, .amp_deg = 4.0};
    CHECK(cal_profile_start(&p, &q, 0.0, VMAX, AMAX, why, sizeof why));
    const int n = play(&p, buf, 200000);
    CHECK(buf[(int)(0.99 / DT)] == 0.0);
    CHECK(fabs(buf[(int)(1.01 / DT)] - 4.0 * DEG) < 1e-12);    /* jumped */
    CHECK(fabs(buf[(int)(2.99 / DT)] - 4.0 * DEG) < 1e-12);
    CHECK(buf[(int)(3.01 / DT)] == 0.0);
    CHECK(fabs(n * DT - 5.0) < 2 * DT);
    const cal_params_t big = {.kind = CAL_STEP, .amp_deg = 20.0};
    CHECK(!cal_profile_start(&p, &big, 0.0, VMAX, AMAX, why, sizeof why));
}

static void test_sweep(void)
{
    cal_profile_t p;
    cal_params_t q = {.kind = CAL_SWEEP, .amp_deg = 2.0, .f0 = 0.2, .f1 = 0.5, .seconds = 10};
    CHECK(cal_profile_start(&p, &q, 0.1, VMAX, AMAX, why, sizeof why));
    const int n = play(&p, buf, 200000);
    CHECK(fabs(n * DT - 12.0) < 2 * DT);
    double lo = 1e9, hi = -1e9;
    for (int k = 0; k < n; k++) {
        lo = fmin(lo, buf[k]);
        hi = fmax(hi, buf[k]);
    }
    CHECK(fabs(hi - (0.1 + 2 * DEG)) < 1e-4 && fabs(lo - (0.1 - 2 * DEG)) < 1e-4);
    double s;
    CHECK(!cal_profile_next(&p, DT, &s) && fabs(s - 0.1) < 1e-12);
    /* Too fast for the joint: 10 deg at 5 Hz is 5.5 rad/s. */
    q.amp_deg = 10;
    q.f1 = 5;
    CHECK(!cal_profile_start(&p, &q, 0.0, VMAX, AMAX, why, sizeof why));
    CHECK(strstr(why, "too fast") != NULL);
    q.amp_deg = 1;
    q.f0 = 2;
    q.f1 = 1;
    CHECK(!cal_profile_start(&p, &q, 0.0, VMAX, AMAX, why, sizeof why));
    q.f0 = 0.1;
    q.seconds = 1;
    CHECK(!cal_profile_start(&p, &q, 0.0, VMAX, AMAX, why, sizeof why));
}

static void test_amplitudes(void)
{
    cal_profile_t p;
    const cal_params_t small = {.kind = CAL_REDUCTION, .amp_deg = 0.1};
    CHECK(!cal_profile_start(&p, &small, 0.0, VMAX, AMAX, why, sizeof why));
    const cal_params_t big = {.kind = CAL_REDUCTION, .amp_deg = 90};
    CHECK(!cal_profile_start(&p, &big, 0.0, VMAX, AMAX, why, sizeof why));
    const cal_params_t neg = {.kind = CAL_REDUCTION, .amp_deg = -10};
    CHECK(!cal_profile_start(&p, &neg, 0.0, VMAX, AMAX, why, sizeof why));
    CHECK(strcmp(cal_kind_name(CAL_SWEEP), "sweep") == 0);
}

static void test_parse(void)
{
    cal_params_t q;
    int j;
    bool stop, next;
    CHECK(cal_parse("reduction 2 30", &q, &j, &stop, &next, why, sizeof why));
    CHECK(q.kind == CAL_REDUCTION && j == 2 && q.amp_deg == 30 && !stop);
    CHECK(cal_parse("backlash 1 3", &q, &j, &stop, &next, why, sizeof why) && q.reps == 3);
    CHECK(cal_parse("backlash 1 3 5", &q, &j, &stop, &next, why, sizeof why) && q.reps == 5);
    CHECK(cal_parse("step 6 2.5", &q, &j, &stop, &next, why, sizeof why) && q.amp_deg == 2.5);
    CHECK(cal_parse("sweep 3 2 0.1 2 20", &q, &j, &stop, &next, why, sizeof why));
    CHECK(q.kind == CAL_SWEEP && q.f0 == 0.1 && q.f1 == 2 && q.seconds == 20);
    CHECK(cal_parse("stop", &q, &j, &stop, &next, why, sizeof why) && stop);
    CHECK(cal_parse("next", &q, &j, &stop, &next, why, sizeof why) && next && !stop);
    CHECK(!cal_parse("step 7 2", &q, &j, &stop, &next, why, sizeof why));
    CHECK(!cal_parse("step 2", &q, &j, &stop, &next, why, sizeof why));
    CHECK(!cal_parse("step 2.5 2", &q, &j, &stop, &next, why, sizeof why));
    CHECK(!cal_parse("backlash 1 3 2.5", &q, &j, &stop, &next, why, sizeof why));
    CHECK(!cal_parse("sweep 3 2 0.1 2", &q, &j, &stop, &next, why, sizeof why));
    CHECK(!cal_parse("dance 1 2", &q, &j, &stop, &next, why, sizeof why));
    CHECK(strstr(why, "cal reduction") != NULL);
    CHECK(!cal_parse("", &q, &j, &stop, &next, why, sizeof why));
}

/* Measured from outside: each dwell waits for the operator, as long as it
 * takes, and says which way the joint came. */
static void test_backlash_waits(void)
{
    cal_profile_t p;
    const cal_params_t q = {.kind = CAL_BACKLASH, .amp_deg = 5.0, .reps = 2, .wait = true};
    CHECK(cal_profile_start(&p, &q, 0.0, VMAX, AMAX, why, sizeof why));
    double s;
    int dir, n, seen = 0, ways[4];
    for (int k = 0; k < 400000 && cal_profile_next(&p, DT, &s); k++) {
        if (cal_profile_waiting(&p, &dir, &n)) {
            CHECK(s == 0.0);                        /* held at the start */
            if (k % 1000 == 999) {                  /* 2 s later the operator measured */
                CHECK(n == seen + 1);
                ways[seen++] = dir;
                cal_profile_release(&p);
            }
        }
    }
    CHECK(seen == 4);
    CHECK(ways[0] == 1 && ways[1] == -1 && ways[2] == 1 && ways[3] == -1);
    CHECK(!cal_profile_waiting(&p, &dir, &n));
}

int main(void)
{
    test_backlash_waits();
    test_parse();
    test_reduction();
    test_backlash();
    test_step();
    test_sweep();
    test_amplitudes();
    return TEST_RESULT();
}
