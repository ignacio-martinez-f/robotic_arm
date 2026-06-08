cmake_minimum_required(VERSION 3.13)
include(pico_sdk_import.cmake)

project(fase5_pico_can C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 11)

pico_sdk_init()

add_executable(fase5_pico_can
    main.cpp
    mcp2515_lib/mcp2515.cpp
)

target_include_directories(fase5_pico_can PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}
)

target_link_libraries(fase5_pico_can
    pico_stdlib
    hardware_i2c
    hardware_spi
    hardware_gpio
    hardware_flash
    hardware_sync
)

# USB CDC activo para permitir reflasheo via BOOTSEL trick (1200 baud) durante
# desarrollo. En producción puede desactivarse para liberar el USB.
pico_enable_stdio_usb(fase5_pico_can 1)
pico_enable_stdio_uart(fase5_pico_can 0)
pico_add_extra_outputs(fase5_pico_can)
