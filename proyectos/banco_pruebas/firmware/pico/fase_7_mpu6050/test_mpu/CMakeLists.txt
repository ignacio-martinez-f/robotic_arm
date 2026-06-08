cmake_minimum_required(VERSION 3.13)
include(pico_sdk_import.cmake)

project(fase7_mpu_test C CXX ASM)
set(CMAKE_C_STANDARD 11)

pico_sdk_init()

add_executable(fase7_mpu_test main.c)

target_link_libraries(fase7_mpu_test
    pico_stdlib
    hardware_i2c
    hardware_gpio
)

# USB CDC para el monitor serie (printf) y reflasheo via 1200-baud trick
pico_enable_stdio_usb(fase7_mpu_test 1)
pico_enable_stdio_uart(fase7_mpu_test 0)
pico_add_extra_outputs(fase7_mpu_test)
