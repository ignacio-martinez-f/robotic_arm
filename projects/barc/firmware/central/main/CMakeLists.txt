# The board's sources. The pure logic (player.c) has no board header: the
# host tests compile the same file (test/).
# Both variants: the session, the transports, the player, the drivers' rules.
set(srcs "main.c" "contract_check.c"
    "player.c" "uros.c" "uros_v2.c" "drives.c"
    "arm_config.c" "config_store.c" "console.c" "console_port.c"
    "link.c" "link_uart.c" "link_udp.c" "link_softap.c" "reset_listener.c")
if(CONFIG_BARC_VARIANT_MOCK)
    # The player's clock as an esp_timer of its own.
    list(APPEND srcs "player_port_esp.c")
else()
    # The arm (Stage 5): the control task and its pure logic (host-tested),
    # and the board's drivers (hw_io.h). The player's port is the same file:
    # its clock and lock; the control task runs the tick.
    list(APPEND srcs "player_port_esp.c" "arm_hw.c"
        "step_follow.c" "joint_unwrap.c" "following.c" "arm_checks.c"
        "closed_loop.c" "cal_profile.c"
        "central_link.c" "node_words.c"
        "hw_enables.c" "hw_stepper.c" "hw_stop_button.c" "hw_can.c" "hw_store.c")
endif()

idf_component_register(
    SRCS          ${srcs}
    INCLUDE_DIRS  "." "../config" "../../common"
    # barc_network.h, generated from config/network.* (central/CMakeLists.txt)
    PRIV_INCLUDE_DIRS "${CMAKE_BINARY_DIR}/barc_generated"
    REQUIRES      "micro_ros_espidf_component"
    PRIV_REQUIRES "esp_timer" "esp_driver_uart" "esp_wifi" "esp_netif" "esp_event"
                  "nvs_flash" "lwip" "esp_app_format" "soc"
                  # hw: the steps, the enables and the button, and TWAI (in
                  # "driver" on IDF 5.3)
                  "esp_driver_gpio" "esp_driver_mcpwm" "driver"
)
