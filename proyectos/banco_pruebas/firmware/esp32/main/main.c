// =============================================================================
// main.c — NEMA Digital Twin, Firmware ESP32-P4 + WiFi SoftAP
// (firmware_espidf_p4_softap/)
// =============================================================================
//
// Variante SoftAP del firmware del DT V2. Misma arquitectura que la STA
// (firmware_espidf_p4_wifi) — solo cambia el rol del WiFi: en lugar de
// asociarse a un AP externo (XIAO C6 standalone), el P4 levanta su propio
// SoftAP y arthos-ix se conecta como STA cliente.
//
// Topología:
//   arthos-ix (wlo1 STA) ─aire─► C6 integrado (SoftAP) ─SDIO─► P4
//   1 salto de radio, sin AP intermedio. Subnet 192.168.4.0/24,
//   P4 = 192.168.4.1, arthos-ix = 192.168.4.2 (DHCP del P4).
//
// Boot:
//   1. pico_encoder_init    (TWAI 250 kbps en GPIO20/21)
//   2. motor_init           (RMT/PID en GPIO22/23)
//   3. dir_invert + PID gains de NODE_CONFIG
//   4. wifi_init_ap         (esp-hosted SDIO → C6 → SoftAP, espera AP_START)
//   5. wifi_reset_listener  (UDP :9999 reset remoto, ahora en .4.1)
//   6. tasks (motor en Core1, uros + pico_encoder en Core0)
//
// Transporte: micro-ROS UDP, IP del agente desde CONFIG_UROS_AGENT_IP/PORT.
// El agente corre en arthos-ix; el P4 le envía UDP al .4.2.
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

    /* Listener UDP de reset remoto. Independiente de micro-ROS — funciona
     * incluso si la sesión XRCE queda colgada. Disparable desde el host vía
     * reset_p4.sh wifi (magic packet a 192.168.4.1:9999). */
    esp_rom_printf("APP step 5: wifi_reset_listener\n");
    wifi_reset_listener_start();

    esp_rom_printf("APP step 6: tasks\n");

    xTaskCreatePinnedToCore(motor_task,        "MotorTask",    4096,  NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(uros_task,         "URosTask",     10000, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(pico_encoder_task, "PicoEncTask",  4096,  NULL, 5, NULL, 0);
}
