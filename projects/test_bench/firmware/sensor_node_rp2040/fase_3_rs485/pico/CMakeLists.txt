cmake_minimum_required(VERSION 3.13)
include(pico_sdk_import.cmake)

project(rs485_pico C CXX ASM)
set(CMAKE_C_STANDARD 11)

pico_sdk_init()

add_executable(rs485_pico main.c)

target_link_libraries(rs485_pico
    pico_stdlib
    hardware_uart
)

pico_enable_stdio_usb(rs485_pico 1)
pico_enable_stdio_uart(rs485_pico 0)
pico_add_extra_outputs(rs485_pico)
