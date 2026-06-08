cmake_minimum_required(VERSION 3.13)
include(pico_sdk_import.cmake)

project(fase4_pico C CXX ASM)
set(CMAKE_C_STANDARD 11)

pico_sdk_init()

add_executable(fase4_pico main.c)

target_link_libraries(fase4_pico
    pico_stdlib
    hardware_uart
    hardware_i2c
    hardware_gpio
    hardware_flash
    hardware_sync
)

pico_enable_stdio_usb(fase4_pico 1)
pico_enable_stdio_uart(fase4_pico 0)
pico_add_extra_outputs(fase4_pico)
