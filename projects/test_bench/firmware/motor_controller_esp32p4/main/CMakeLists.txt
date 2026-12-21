# Sources of the main component and the ESP-IDF components it uses.
# micro_ros_espidf_component is not in the repository: scripts/bootstrap.sh
# links it into components/ (see projects/test_bench/dependencies.md).
idf_component_register(
    SRCS         "main.c" "motor.c" "pid.c" "uros.c" "wifi.c"
                 "wifi_reset_listener.c" "pico_encoder.c"
    INCLUDE_DIRS "."
    REQUIRES     "nvs_flash" "esp_wifi" "esp_event" "esp_netif"
                 "micro_ros_espidf_component"
                 "driver" "esp_driver_rmt" "esp_driver_gpio"
                 "esp_timer" "esp_pm"
)
