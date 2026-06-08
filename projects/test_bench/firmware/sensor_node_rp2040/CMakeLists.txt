cmake_minimum_required(VERSION 3.13)
include(pico_sdk_import.cmake)

project(sensor_node C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 11)

pico_sdk_init()

add_executable(sensor_node
    main.cpp
    as5600.cpp
    storage.cpp
    can_protocol.cpp
    mcp2515_lib/mcp2515.cpp
)

target_include_directories(sensor_node PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(sensor_node
    pico_stdlib
    hardware_i2c
    hardware_spi
    hardware_gpio
    hardware_flash
    hardware_sync
)

# USB CDC enabled for the BOOTSEL / 1200-baud reflash trick during development.
pico_enable_stdio_usb(sensor_node 1)
pico_enable_stdio_uart(sensor_node 0)
pico_add_extra_outputs(sensor_node)
