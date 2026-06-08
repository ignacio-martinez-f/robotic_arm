cmake_minimum_required(VERSION 3.13)
include(pico_sdk_import.cmake)

project(uart_directo C CXX ASM)
set(CMAKE_C_STANDARD 11)

pico_sdk_init()

add_executable(uart_directo main.c)

target_link_libraries(uart_directo
    pico_stdlib
    hardware_uart
    hardware_gpio
)

pico_enable_stdio_usb(uart_directo 1)
pico_enable_stdio_uart(uart_directo 0)
pico_add_extra_outputs(uart_directo)
