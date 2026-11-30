# The board's sources. The pure logic (player.c) has no board header: the
# host tests compile the same file (test/).
set(srcs "main.c" "contract_check.c")
if(CONFIG_BARC_VARIANT_MOCK)
    list(APPEND srcs
        "player.c" "player_port_esp.c" "uros.c" "uros_v2.c" "drives.c"
        "link.c" "link_uart.c" "link_udp.c" "link_softap.c" "reset_listener.c")
endif()

idf_component_register(
    SRCS          ${srcs}
    INCLUDE_DIRS  "." "../config" "../../common"
    # barc_network.h, generated from config/network.* (central/CMakeLists.txt)
    PRIV_INCLUDE_DIRS "${CMAKE_BINARY_DIR}/barc_generated"
    REQUIRES      "micro_ros_espidf_component"
    PRIV_REQUIRES "esp_timer" "esp_driver_uart" "esp_wifi" "esp_netif" "esp_event"
                  "nvs_flash" "lwip" "esp_app_format" "soc"
)
