/*
 * main.c - PCB-Central firmware (ESP32-P4).
 *
 * mock variant (PLAN.md, Stage 2): the link mock brought into the repo. No
 * drivers and no CAN: the player plays the ring and the session reports the
 * samples as the joint states, so BARC's side is tried without the arm.
 * The transport, USB or WiFi, is chosen at boot (link.c).
 *
 * hw variant: still empty. It drives the arm from Stage 5, which first
 * loads the 74HC595 with "all disabled" (it powers up with random outputs:
 * PLAN.md, "The boards"). Until then, the hw image is not to be flashed on
 * a board wired to the drivers.
 */
#include "sdkconfig.h"

#if CONFIG_BARC_VARIANT_MOCK
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_app_desc.h"
#include "esp_log.h"

#include "player_port_esp.h"
#include "uros.h"

#define TAG "main"

/* The micro-ROS session keeps rcl, rmw and the XRCE buffers on this stack. */
#define UROS_TASK_STACK  12288
#define UROS_TASK_PRIO   5
#define UROS_TASK_CORE   0
#endif

void app_main(void)
{
#if CONFIG_BARC_VARIANT_MOCK
    ESP_LOGI(TAG, "PCB-Central %s, variant mock", esp_app_get_description()->version);
    player_start();
    if (xTaskCreatePinnedToCore(uros_task, "uros", UROS_TASK_STACK, NULL,
                                UROS_TASK_PRIO, NULL, UROS_TASK_CORE) != pdPASS) {
        ESP_LOGE(TAG, "could not start the micro-ROS session task");
    }
#endif
}
