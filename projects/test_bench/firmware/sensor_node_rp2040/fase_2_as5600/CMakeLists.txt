cmake_minimum_required(VERSION 3.13)
include(pico_sdk_import.cmake)

project(as5600_read C CXX ASM)
set(CMAKE_C_STANDARD 11)

pico_sdk_init()

add_executable(as5600_read main.c)

target_link_libraries(as5600_read
    pico_stdlib
    hardware_i2c
    hardware_flash
    hardware_sync
)

pico_enable_stdio_usb(as5600_read 1)
pico_enable_stdio_uart(as5600_read 0)
pico_add_extra_outputs(as5600_read)
