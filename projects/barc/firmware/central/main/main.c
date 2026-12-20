// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * main.c - PCB-Central firmware (ESP32-P4).
 *
 * mock variant (PLAN.md, Stage 2): the link mock brought into the repo. No
 * drivers and no CAN: the player plays the ring and the session reports the
 * samples as the joint states, so BARC's side is tried without the arm.
 *
 * hw variant (Stage 5): drives the arm. arm_hw_boot first loads the 74HC595
 * with "all disabled" (it powers up with random outputs: PLAN.md, "The
 * boards"), then starts the control task, which plays the ring into the
 * steppers and keeps the stops whether a session is up or not.
 *
 * Both: the transport, USB or WiFi, is chosen at boot (link.c), and the
 * micro-ROS session speaks contract 2 (uros.c, uros_v2.c).
 */
#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_app_desc.h"
#include "esp_log.h"

#include "config_store.h"
#include "console_port.h"
#include "uros.h"
#if CONFIG_BARC_VARIANT_HW
#include "arm_hw.h"
#define VARIANT_NAME "hw"
#else
#include "player.h"
#include "player_port_esp.h"
#define VARIANT_NAME "mock"
#endif

#define TAG "main"

/* The micro-ROS session keeps rcl, rmw and the XRCE buffers on this stack. */
#define UROS_TASK_STACK  12288
#define UROS_TASK_PRIO   5
#define UROS_TASK_CORE   0

void app_main(void)
{
#if CONFIG_BARC_VARIANT_HW
    arm_hw_boot();                  /* the drivers disabled before anything else */
#else
    config_store_boot();
    player_start();
    arm_config_t cfg;
    config_store_active(&cfg);
    player_set_brake_accel(cfg.stop_accel);
#endif
    console_port_init();
    ESP_LOGI(TAG, "PCB-Central %s, variant " VARIANT_NAME, esp_app_get_description()->version);
    if (xTaskCreatePinnedToCore(uros_task, "uros", UROS_TASK_STACK, NULL,
                                UROS_TASK_PRIO, NULL, UROS_TASK_CORE) != pdPASS) {
        ESP_LOGE(TAG, "could not start the micro-ROS session task");
    }
}
