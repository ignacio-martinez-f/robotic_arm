// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * following.c - the following monitor (following.h).
 */
#include <math.h>

#include "following.h"

static double   LIMIT[ARM_JOINT_COUNT];             /* rad */
static uint32_t TIME_MS = ARM_FOLLOWING_TIME_MS;

void following_configure(const arm_config_t *c)
{
    for (int j = 0; j < ARM_JOINT_COUNT; j++) {
        LIMIT[j] = c->following_limit_deg[j] * M_PI / 180.0;
    }
    TIME_MS = (uint32_t)c->following_time_ms;
}

static struct {
    bool     apart[ARM_JOINT_COUNT];
    uint32_t since[ARM_JOINT_COUNT];
    double   error[ARM_JOINT_COUNT];
    int      tripped;
} F;

void following_reset(void)
{
    for (int j = 0; j < ARM_JOINT_COUNT; j++) {
        F.apart[j] = false;
        F.since[j] = 0;
        F.error[j] = 0.0;
    }
    F.tripped = 0;
}

int following_tick(const double ordered_rad[ARM_JOINT_COUNT],
                   const double measured_rad[ARM_JOINT_COUNT], uint8_t watch, uint32_t now_ms)
{
    int trips = 0;
    for (int j = 0; j < ARM_JOINT_COUNT; j++) {
        F.error[j] = measured_rad[j] - ordered_rad[j];
        if (!(watch & (1u << j)) || fabs(F.error[j]) <= LIMIT[j]) {
            F.apart[j] = false;
            continue;
        }
        if (!F.apart[j]) {
            F.apart[j] = true;
            F.since[j] = now_ms;
        }
        if (!F.tripped && !trips && now_ms - F.since[j] >= TIME_MS) {
            trips = j + 1;
        }
    }
    if (trips) {
        F.tripped = trips;
    }
    return trips;
}

int following_tripped(void)
{
    return F.tripped;
}

double following_error(int j)
{
    return F.error[j];
}
