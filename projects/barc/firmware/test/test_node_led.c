// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * test_node_led.c - the node's LED (node/node_led.c): off when healthy,
 * blinking only for a button or a fault (the owner, 2026-12-09).
 */
#include "node_led.h"
#include "test_util.h"

/* How many times the LED changes over `ms` from `t0`, in 20 ms passes. */
static unsigned changes(uint32_t t0, uint32_t ms, bool up, bool sensors, bool held)
{
    unsigned n = 0;
    bool last = node_led_on(t0, up, sensors, held);
    for (uint32_t k = 10; k <= ms; k += 10) {    /* counts, not times: t0 + k wraps */
        const bool on = node_led_on(t0 + k, up, sensors, held);
        n += on != last;
        last = on;
    }
    return n;
}

static void test_healthy_is_off(void)
{
    node_led_reset();
    CHECK(changes(0, 5000, true, true, false) == 0);
    CHECK(!node_led_on(1234, true, true, false));
}

static void test_link_down_blinks_5_hz(void)
{
    node_led_reset();
    CHECK(changes(0, 1000, false, true, false) == 10);   /* 5 on, 5 off a second */
    CHECK(changes(0, 1000, false, false, true) == 10);    /* first over the rest */
}

static void test_sensor_lost_blinks_2_hz(void)
{
    node_led_reset();
    CHECK(changes(0, 1000, true, false, false) == 4);
    CHECK(changes(0, 1000, true, false, true) == 4);      /* over a held button */
}

static void test_button_held_blinks_1_hz(void)
{
    node_led_reset();
    CHECK(changes(0, 2000, true, true, true) == 4);
    CHECK(changes(0, 2000, true, true, false) == 0);      /* released: off */
}

static void test_action_flashes_then_off(void)
{
    node_led_reset();
    node_led_action(10000);
    CHECK(changes(10000, 990, true, true, false) >= 18);  /* 10 Hz for a second */
    CHECK(changes(11000, 3000, true, true, false) == 0);  /* then off again */
    CHECK(!node_led_on(11000, true, true, false));
}

static void test_action_near_the_clock_wrap(void)
{
    node_led_reset();
    node_led_action(0xFFFFFF00u);
    CHECK(changes(0xFFFFFF00u, 500, true, true, false) >= 8);
    CHECK(changes(0xFFFFFF00u + 1100u, 2000, true, true, false) == 0);
}

int main(void)
{
    test_healthy_is_off();
    test_link_down_blinks_5_hz();
    test_sensor_lost_blinks_2_hz();
    test_button_held_blinks_1_hz();
    test_action_flashes_then_off();
    test_action_near_the_clock_wrap();
    return TEST_RESULT();
}
