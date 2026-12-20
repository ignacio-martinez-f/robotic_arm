// SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
// SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

// =============================================================================
// main.c — NEMA digital twin, ESP32-P4 firmware with WiFi SoftAP
// =============================================================================
//
// The P4 runs its own SoftAP; the host (arthos-ix) connects as a STA client,
// so there is a single radio hop to the controller.
//
// Topology:
//   arthos-ix (wlo1 STA) ─air─► C6 radio (SoftAP) ─SDIO─► P4
//   Subnet 192.168.4.0/24, P4 = 192.168.4.1, arthos-ix = 192.168.4.2 (P4 DHCP).
//
// Boot:
//   1. pico_encoder_init    (TWAI 250 kbps on GPIO20/21)
//   2. motor_init           (RMT/PID on GPIO22/23)
//   3. dir_invert + PID gains from NODE_CONFIG
//   4. wifi_init_ap         (esp-hosted SDIO → C6 → SoftAP, waits for AP_START)
//   5. wifi_reset_listener  (UDP :9999 remote reset, at .4.1)
//   6. tasks (motor on Core 1, uros + pico_encoder on Core 0)
//
// Transport: micro-ROS UDP, agent IP from CONFIG_UROS_AGENT_IP/PORT.
// The agent runs on arthos-ix; the P4 sends UDP to .4.2.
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

    /* Remote-reset UDP listener. Independent of micro-ROS — works even if the
     * XRCE session is stuck. Triggered from the host via reset_p4.sh wifi
     * (magic packet to 192.168.4.1:9999). */
    esp_rom_printf("APP step 5: wifi_reset_listener\n");
    wifi_reset_listener_start();

    esp_rom_printf("APP step 6: tasks\n");

    xTaskCreatePinnedToCore(motor_task,        "MotorTask",    4096,  NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(uros_task,         "URosTask",     10000, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(pico_encoder_task, "PicoEncTask",  4096,  NULL, 5, NULL, 0);
}
