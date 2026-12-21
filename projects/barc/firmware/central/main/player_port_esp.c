// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * player_port_esp.c - the player on the ESP32-P4: esp_timer for the clock,
 * a spinlock for the state, and a periodic esp_timer that runs the tick.
 */
#include "freertos/FreeRTOS.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "arm_default.h"
#include "player.h"
#include "player_port.h"
#include "player_port_esp.h"

#define TAG "player"

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

/* The player's clock: esp_timer. */
int64_t player_port_now_us(void)
{
    return esp_timer_get_time();
}

/* The player's lock: a spinlock critical section. */
void player_port_lock(void)
{
    taskENTER_CRITICAL(&s_lock);
}

/* Leaves the critical section. */
void player_port_unlock(void)
{
    taskEXIT_CRITICAL(&s_lock);
}

/* The periodic timer's callback: one step of the playback. */
static void tick(void *arg)
{
    (void)arg;
    player_tick();
}

/* Resets the player and starts the periodic tick, then logs the ring and the
 * braking figures it runs with. */
void player_start(void)
{
    static const double accel[ARM_JOINT_COUNT] = ARM_STOP_ACCEL;
    player_reset();
    const esp_timer_create_args_t args = {
        .callback        = tick,
        .name            = "player",
        .dispatch_method = ESP_TIMER_TASK,
    };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, PLAYER_TICK_US));
    ESP_LOGI(TAG, "ring of %d samples, start fill %d, tick %d us, braking at "
             "%.2f %.2f %.2f %.2f %.3f %.2f rad/s2",
             PLAYER_RING_CAPACITY, PLAYER_START_FILL, PLAYER_TICK_US,
             accel[0], accel[1], accel[2], accel[3], accel[4], accel[5]);
}
