# PCB-Nodo firmware (RP2040-Plus), Pico SDK.
#
#   cmake -S node -B node/build -DPICO_SDK_PATH=~/pico/pico-sdk && cmake --build node/build
#
# (node/build.sh does it.) PICO_SDK_PATH comes from -D, from the environment,
# or defaults to ~/pico/pico-sdk, where arthos-IX has it.
cmake_minimum_required(VERSION 3.13)

set(BARC_FIRMWARE_DIR "${CMAKE_CURRENT_LIST_DIR}/..")

if(NOT PICO_SDK_PATH)
    if(DEFINED ENV{PICO_SDK_PATH})
        set(PICO_SDK_PATH "$ENV{PICO_SDK_PATH}")
    else()
        set(PICO_SDK_PATH "$ENV{HOME}/pico/pico-sdk")
    endif()
endif()
get_filename_component(PICO_SDK_PATH "${PICO_SDK_PATH}" ABSOLUTE)
if(NOT EXISTS "${PICO_SDK_PATH}/pico_sdk_init.cmake")
    message(FATAL_ERROR "No Pico SDK at ${PICO_SDK_PATH} (set PICO_SDK_PATH)")
endif()
set(PICO_SDK_PATH "${PICO_SDK_PATH}" CACHE PATH "Pico SDK" FORCE)

# The generic 2 MB board: the zeros' flash sector (node_config.h) is the last
# sector of that size. The RP2040-Plus also has boards of its own in the SDK
# (waveshare_rp2040_plus_4mb / _16mb), which size the flash exactly;
# docs/en/firmware/node.md has the choice.
set(PICO_BOARD pico CACHE STRING "Pico SDK board")

include("${PICO_SDK_PATH}/pico_sdk_init.cmake")

file(STRINGS "${CMAKE_CURRENT_LIST_DIR}/version.txt" BARC_NODE_VERSION LIMIT_COUNT 1)
string(STRIP "${BARC_NODE_VERSION}" BARC_NODE_VERSION)
project(barc_node VERSION ${BARC_NODE_VERSION} LANGUAGES C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

# The SDK and compiler versions pinned in toolchains.env; another version
# stops the configuration unless BARC_ALLOW_OTHER_TOOLCHAIN=ON.
file(STRINGS "${BARC_FIRMWARE_DIR}/toolchains.env" sdk_line REGEX "^PICO_SDK_VERSION=")
string(REGEX REPLACE "^PICO_SDK_VERSION=" "" sdk_want "${sdk_line}")
file(STRINGS "${BARC_FIRMWARE_DIR}/toolchains.env" gcc_line REGEX "^ARM_GCC_VERSION=")
string(REGEX REPLACE "^ARM_GCC_VERSION=" "" gcc_want "${gcc_line}")
set(barc_mismatch "")
if(NOT PICO_SDK_VERSION_STRING STREQUAL sdk_want)
    list(APPEND barc_mismatch "Pico SDK ${PICO_SDK_VERSION_STRING}, pinned ${sdk_want}")
endif()
if(NOT CMAKE_C_COMPILER_VERSION STREQUAL gcc_want)
    list(APPEND barc_mismatch "arm-none-eabi-gcc ${CMAKE_C_COMPILER_VERSION}, pinned ${gcc_want}")
endif()
if(barc_mismatch)
    if(BARC_ALLOW_OTHER_TOOLCHAIN)
        message(WARNING "${barc_mismatch}")
    else()
        message(FATAL_ERROR "${barc_mismatch} (toolchains.env). "
                "-DBARC_ALLOW_OTHER_TOOLCHAIN=ON builds anyway.")
    endif()
endif()

pico_sdk_init()

add_executable(barc_node
    node_main.cpp
    node_hw.cpp
    node_i2c.cpp
    node_flash.cpp
    node_can.cpp
    node_buttons.c
    node_led.c
    node_link.c
    node_tool.c
    mcp2515/mcp2515.cpp
)
target_include_directories(barc_node PRIVATE
    "${CMAKE_CURRENT_LIST_DIR}"
    "${BARC_FIRMWARE_DIR}/common"
)
# The version (version.txt), whole and in parts for NODE_STATUS.
target_compile_definitions(barc_node PRIVATE
    BARC_NODE_VERSION="${BARC_NODE_VERSION}"
    BARC_NODE_VERSION_MAJOR=${PROJECT_VERSION_MAJOR}
    BARC_NODE_VERSION_MINOR=${PROJECT_VERSION_MINOR}
    BARC_NODE_VERSION_PATCH=${PROJECT_VERSION_PATCH}
    # The console never holds the loop more than one pass when the host
    # stops reading (the SDK's default is 500 ms).
    PICO_STDIO_USB_STDOUT_TIMEOUT_US=20000
)
# Warnings on the node's own sources only (not the SDK's, nor the MCP2515
# driver's, which is kept as ported).
set_source_files_properties(
    node_main.cpp node_hw.cpp node_i2c.cpp node_flash.cpp node_can.cpp
    node_buttons.c node_led.c node_link.c node_tool.c
    PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra"
)
target_link_libraries(barc_node
    pico_stdlib
    hardware_spi
    hardware_gpio
    hardware_flash
    hardware_sync
    hardware_pwm
    hardware_clocks
)
# USB stdio carries the node's console; the UART is off.
pico_enable_stdio_usb(barc_node 1)
pico_enable_stdio_uart(barc_node 0)
pico_add_extra_outputs(barc_node)
