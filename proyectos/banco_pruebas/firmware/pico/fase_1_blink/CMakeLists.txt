cmake_minimum_required(VERSION 3.13)

# Importar el SDK — debe estar antes de project()
include(pico_sdk_import.cmake)

project(fase_1_blink C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

# Inicializar el SDK
pico_sdk_init()

add_executable(blink
    main.c
)

# Vincular biblioteca estándar del Pico
target_link_libraries(blink pico_stdlib)

# Salida por USB (serial monitor via /dev/ttyACM0)
pico_enable_stdio_usb(blink 1)
pico_enable_stdio_uart(blink 0)

# Generar .uf2 y .bin además del ELF
pico_add_extra_outputs(blink)
