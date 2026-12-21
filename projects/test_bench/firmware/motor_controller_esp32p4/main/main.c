// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// =============================================================================
// main.c — Controller firmware of the NEMA test bench (ESP32-P4)
// =============================================================================
//
// WHY IT EXISTS
//   The bench drives one NEMA23 stepper (TB6600 driver) and reads its joint
//   angle from the RP2040 sensor node (AS5600 encoder). This board is the
//   controller: it runs the motion control loop and is the micro-ROS client the
//   PC talks to. The PC never drives the motor pins; it only sends targets.
//
// WHAT IT RECEIVES
//   CAN (TWAI, 250 kbps, GPIO20 TX / GPIO21 RX): position, event, status and
//     calibration frames from the RP2040 sensor node. The frame layout is
//     defined in sensor_node_rp2040/can_protocol.cpp and config.h; this side is
//     pico_encoder.c.
//   micro-ROS (XRCE-DDS over UDP, agent at CONFIG_UROS_AGENT_IP/PORT):
//     velocity targets, link-ping requests and the /esp32/* service calls. The
//     list of names is in uros.h; the implementation is uros.c.
//   UDP :9999 (reset listener): a datagram starting with the reset magic string
//     restarts the chip. It does not depend on micro-ROS (wifi_reset_listener.h).
//
// WHAT IT SENDS
//   CAN: configuration frames and requests (CFG_MOTOR, CFG_GEAR, CMD_ZERO,
//     REQ_STATUS, REQ_CALIB) to the sensor node, from pico_encoder.c.
//   micro-ROS: /joint_states at 25 Hz, /control_status on change, link-ping
//     echo (uros.c).
//   STEP/DIR pulses to the stepper driver: STEP on GPIO22 through RMT with DMA,
//     DIR on GPIO23 (motor.c).
//   I2C: none. The AS5600 is read by the RP2040, not by this board.
//
// STEPS OF app_main, IN ORDER
//   1. pico_encoder_init    (TWAI driver start)
//   2. motor_init           (RMT channel and DIR pin, PID with zero gains)
//   3. direction inversion and PID gains of the first active joint in NODE_CONFIG
//   4. wifi_init_ap         (esp-hosted over SDIO to the C6 radio; the P4 is the
//                            SoftAP, 192.168.4.1; waits for AP_START)
//   5. wifi_reset_listener_start
//   6. three tasks: motor_task (Core 1), uros_task and pico_encoder_task (Core 0)
//   If the SoftAP does not start, app_main returns before step 5 and no task
//   runs: the motor stays still.
//
// WHAT IT DOES NOT DO
//   It does not read the encoder itself, does not decide targets (the PC's
//   motion_controller does) and does not call uros_init_transport (the UDP
//   socket is opened inside uros_task).
//
// WHERE THINGS ARE
//   motor.c / pid.c        step generation, velocity ramp, S-curve and PID
//   pico_encoder.c         CAN link to the sensor node
//   uros.c                 micro-ROS node, topics and services
//   wifi.c                 SoftAP bring-up
//   wifi_reset_listener.c  UDP remote reset
//   node_config.h          per-joint configuration and CAN pins
// =============================================================================

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_rom_sys.h"
#include "esp_log.h"

#include "motor.h"
#include "uros.h"
#include "pico_encoder.h"
#include "node_config.h"
#include "wifi.h"
#include "wifi_reset_listener.h"

/* Entry point: brings up the CAN link, the motor and the SoftAP, then starts
 * the three tasks. Runs once at boot and returns after creating the tasks. */
void app_main(void) {
    esp_rom_printf("APP step 1: pico_encoder_init\n");
    pico_encoder_init();

    esp_rom_printf("APP step 2: motor_init\n");
    motor_init();

    esp_rom_printf("APP step 3: dir_invert + pid_gains\n");
    for (int i = 0; i < 6; i++) {
        if (NODE_CONFIG[i].active) {
            atomic_store(&g_motor_dir_invert, NODE_CONFIG[i].dir_invert ? 1 : 0);
            motor_set_pid_gains(NODE_CONFIG[i].pid_kp, NODE_CONFIG[i].pid_ki, NODE_CONFIG[i].pid_kd);
            break;
        }
    }

    esp_rom_printf("APP step 4: wifi_init_ap\n");
    if (!wifi_init_ap()) {
        ESP_LOGE("main", "WiFi SoftAP failed — abort");
        return;
    }

    /* Remote-reset UDP listener. Independent of micro-ROS, so it works even if
     * the XRCE session is stuck. The host triggers it with `reset_p4.sh wifi`
     * (magic packet to 192.168.4.1:9999). */
    esp_rom_printf("APP step 5: wifi_reset_listener\n");
    wifi_reset_listener_start();

    esp_rom_printf("APP step 6: tasks\n");

    xTaskCreatePinnedToCore(motor_task,        "MotorTask",    4096,  NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(uros_task,         "URosTask",     10000, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(pico_encoder_task, "PicoEncTask",  4096,  NULL, 5, NULL, 0);
}
