// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

/*
 * main.c - the central board's firmware (PCB-Central, ESP32-P4): app_main.
 *
 * WHAT IT IS
 *   The entry point of the board that sits between BARC (the host computer)
 *   and the arm. app_main runs once at boot, brings up what the variant
 *   needs, starts the micro-ROS session task and returns; everything after
 *   that runs in tasks.
 *
 * WHY IT EXISTS
 *   The board has two variants, chosen when the firmware is built
 *   (CONFIG_BARC_VARIANT_HW). They share the session, the console, the
 *   transports and the player, and differ in what stands under the player.
 *   This file is the one place where the two boots are told apart.
 *
 * THE TWO VARIANTS
 *   hw: drives the arm. It has the drivers, the CAN bus with the joint node,
 *   the STOP button and the flash store.
 *   mock: no drivers and no CAN. The player plays the ring and the session
 *   reports the samples as the joint states, so BARC's side can be tried
 *   without the arm.
 *
 * THE BOOT, IN THE ORDER THE CODE DOES IT
 *   hw:
 *     1. arm_hw_boot: the 74HC595 loaded with "all disabled" first (it
 *        powers up with random outputs), then the STOP button, the flash,
 *        the configuration, the steppers, the CAN bus, the arm's state, the
 *        player, and last the store task, the control task and its 2 ms
 *        timer (arm_hw.c).
 *     2. console_port_init.
 *     3. A log line with the version and the variant.
 *     4. The micro-ROS session task is created.
 *   mock:
 *     1. config_store_boot (the configuration, from the flash block or the
 *        defaults).
 *     2. player_start: the ring is reset and the playback tick starts.
 *     3. The stop braking of the active configuration is given to the player.
 *     4. console_port_init, the log line and the session task, as in hw.
 *
 * WHAT RUNS AFTER app_main RETURNS
 *   - The session task "uros" (uros.c, uros_v2.c; core 0, priority 5): it
 *     chooses the transport, USB or WiFi, at boot (link.c), waits for the
 *     agent and speaks contract 3 with BARC. It also starts the console on
 *     the USB serial line in WiFi mode.
 *   - hw only: the control task "arm" (core 1, every PLAYER_TICK_US), which
 *     plays the ring into the steppers and keeps the stops whether a session
 *     is up or not, and the store task "arm_store" (arm_hw.c).
 *   - mock only: the player's own periodic tick (player_port_esp.c).
 *
 * WHAT IT DOES NOT DO
 *   It runs no control, holds no state and opens no session: arm_hw.c and
 *   uros.c do. If the session task cannot be created it only logs the error;
 *   in hw the control task keeps running.
 *
 * WHERE THINGS ARE (main/, and config/arm_default.h)
 *   main.c            this file: app_main, the boot of each variant.
 *   uros.c, uros.h    the micro-ROS session task: transport, agent, the
 *                     entities of the session loop.
 *   uros_v2.c, .h     the contract's entities (firmware, drivers, encoders,
 *                     tool, console) hooked into the session.
 *   contract.h        the constants of arm_interfaces as plain C.
 *   contract_check.c  compile-time check of contract.h against the messages.
 *   link.c, link.h    the choice of transport, USB or WiFi, at boot.
 *   link_uart.c       micro-ROS over UART0 (USB mode).
 *   link_udp.c        micro-ROS over UDP (WiFi mode).
 *   link_softap.c     WiFi mode: the board is the access point.
 *   link_transports.h the transports as link.c uses them (internal).
 *   reset_listener.c  restarts the chip on a UDP magic packet (WiFi mode).
 *   console.c, .h     the console's commands (pure logic).
 *   console_port.c, .h the console on the board: its lock, the variant's
 *                     hooks, the micro-ROS and serial ways in.
 *   player.c, .h      the trajectory ring and its playback, the stop latch
 *                     and the braking along the path (pure logic).
 *   player_port.h     what the player needs from its platform (clock, lock).
 *   player_port_esp.c, .h  the player on the ESP32-P4: clock, lock, tick.
 *   arm_config.c, .h  the configuration, its flash block and its keys.
 *   config_store.c, .h  the configuration on the board: NVS and the three
 *                     copies (active, saved, staged).
 *   drives.c, .h      the masks of the six drivers and who may change them.
 *   arm_hw.c, .h      hw: the control task and the session's side of it.
 *   arm_checks.c, .h  the arming checklist (pure logic).
 *   following.c, .h   the monitor of a joint that does not follow its order.
 *   step_follow.c, .h joint targets to step rates, and the emergency brake.
 *   closed_loop.c, .h the PID on the encoder and the backlash offset.
 *   cal_profile.c, .h the motions of the calibration tests and their
 *                     console arguments.
 *   joint_unwrap.c, .h  the node's encoder words to joint angles.
 *   central_link.c, .h  the central's side of the link with the node.
 *   node_words.c, .h  the node's events in words, for BARC's log.
 *   hw_io.h           the interface of the board's drivers (hw).
 *   hw_stepper.c      the step generator, one MCPWM timer per joint.
 *   hw_enables.c      the drivers' enable lines through the 74HC595.
 *   hw_stop_button.c  the STOP button (normally closed contact, fail-safe).
 *   hw_can.c          the CAN bus (TWAI controller).
 *   hw_store.c        the flash store of the encoder turns (NVS).
 *   ../config/arm_default.h  the compiled defaults of the arm's
 *                     configuration: reductions, directions, limits,
 *                     timeouts, tilt, PID and backlash.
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

/* Log tag of this file. */
#define TAG "main"

/* The micro-ROS session task: stack [bytes] (it keeps rcl, rmw and the XRCE
 * buffers there), priority and core. */
#define UROS_TASK_STACK  12288
#define UROS_TASK_PRIO   5
#define UROS_TASK_CORE   0

/* Boots the variant (see the header), starts the session task and returns. */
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
