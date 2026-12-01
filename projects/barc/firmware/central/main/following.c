/*
 * following.c - the following monitor (following.h).
 */
#include <math.h>

#include "following.h"

static const double LIMIT[ARM_JOINT_COUNT] = ARM_FOLLOWING_LIMIT_RAD;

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
        if (!F.tripped && !trips && now_ms - F.since[j] >= ARM_FOLLOWING_TIME_MS) {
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
