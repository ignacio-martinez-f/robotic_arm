# PCB-Central firmware (ESP32-P4).
#
# One code base, two variants, picked by the defaults file passed on the
# command line (build.sh does it):
#
#   idf.py -B build_hw   -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.hw"   build
#   idf.py -B build_mock -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.mock" build
#
# hw drives the arm; mock has no drivers and no CAN and plays the ring as its
# joint states. Each variant keeps its resolved
# sdkconfig inside its own build directory.
cmake_minimum_required(VERSION 3.16)

if(SDKCONFIG_DEFAULTS MATCHES "sdkconfig\\.hw")
    set(BARC_VARIANT hw)
elseif(SDKCONFIG_DEFAULTS MATCHES "sdkconfig\\.mock")
    set(BARC_VARIANT mock)
else()
    message(FATAL_ERROR
        "Choose a variant: -DSDKCONFIG_DEFAULTS=\"sdkconfig.defaults;sdkconfig.hw\" "
        "or -DSDKCONFIG_DEFAULTS=\"sdkconfig.defaults;sdkconfig.mock\" (or use build.sh)")
endif()
message(STATUS "PCB-Central variant: ${BARC_VARIANT}")

set(SDKCONFIG "${CMAKE_BINARY_DIR}/sdkconfig")

set(BARC_FIRMWARE_DIR "${CMAKE_CURRENT_LIST_DIR}/..")
set(BARC_TOOLS_DIR "${BARC_FIRMWARE_DIR}/tools")
set(BARC_UROS_COMPONENT "${CMAKE_CURRENT_LIST_DIR}/components/micro_ros_espidf_component")

# ---- micro-ROS and arm_interfaces ----
# micro-ROS, pinned (tools/fetch_micro_ros.sh), and arm_interfaces copied into
# its build (tools/sync_arm_interfaces.sh). Both run here, before the
# component's own configure builds libmicroros.
execute_process(
    COMMAND bash "${BARC_TOOLS_DIR}/fetch_micro_ros.sh" "${BARC_UROS_COMPONENT}"
    RESULT_VARIABLE barc_fetch_ret)
if(NOT barc_fetch_ret EQUAL 0)
    message(FATAL_ERROR "fetch_micro_ros.sh failed (${barc_fetch_ret})")
endif()
execute_process(
    COMMAND bash "${BARC_TOOLS_DIR}/sync_arm_interfaces.sh"
            "${BARC_UROS_COMPONENT}" "${CMAKE_CURRENT_LIST_DIR}"
    RESULT_VARIABLE barc_sync_ret)
if(NOT barc_sync_ret EQUAL 0)
    message(FATAL_ERROR "sync_arm_interfaces.sh failed (${barc_sync_ret})")
endif()

# ---- Reconfigure triggers ----
# Configure again (and so sync again) whenever arm_interfaces or the pins
# change: a new message file is seen too, the glob being checked on every
# build.
file(GLOB_RECURSE barc_contract_files CONFIGURE_DEPENDS
    "${BARC_FIRMWARE_DIR}/../ros2_ws/src/arm_interfaces/msg/*"
    "${BARC_FIRMWARE_DIR}/../ros2_ws/src/arm_interfaces/CMakeLists.txt"
    "${BARC_FIRMWARE_DIR}/../ros2_ws/src/arm_interfaces/package.xml")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    ${barc_contract_files}
    "${CMAKE_CURRENT_LIST_DIR}/micro_ros/sources.lock"
    "${CMAKE_CURRENT_LIST_DIR}/micro_ros/colcon.meta"
    "${BARC_TOOLS_DIR}/fetch_micro_ros.sh"
    "${BARC_TOOLS_DIR}/uros_pinned_clone.sh"
    "${BARC_TOOLS_DIR}/sync_arm_interfaces.sh")

# ---- The arm's WiFi network ----
# config/network.local if the user made one, else the generic
# config/network.defaults (docs/en/firmware/central.md).
# Read here on every configure, and the configure runs again when either
# file changes, so an edit takes effect on the next build without touching
# the sdkconfig. barc_network.h is what the code includes.
set(barc_net_defaults "${CMAKE_CURRENT_LIST_DIR}/config/network.defaults")
set(barc_net_local "${CMAKE_CURRENT_LIST_DIR}/config/network.local")
if(EXISTS "${barc_net_local}")
    set(barc_net_file "${barc_net_local}")
else()
    set(barc_net_file "${barc_net_defaults}")
endif()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${barc_net_defaults}" "${CMAKE_CURRENT_LIST_DIR}/config")

# Reads the KEY=VALUE lines of file into variables named <prefix>_<KEY> in the
# caller's scope (comment and blank lines are skipped).
function(barc_read_env file prefix)
    file(STRINGS "${file}" lines ENCODING UTF-8)
    foreach(line IN LISTS lines)
        if(line MATCHES "^[ \t]*([A-Z_]+)=(.*)$")
            string(STRIP "${CMAKE_MATCH_2}" value)
            set(${prefix}_${CMAKE_MATCH_1} "${value}" PARENT_SCOPE)
        endif()
    endforeach()
endfunction()
barc_read_env("${barc_net_file}" BARC_NET)
barc_read_env("${barc_net_defaults}" BARC_NET_DEFAULT)

# Checks of the network values: every key present, SSID up to 32 characters,
# a WPA2 password of 8 to 63 characters (or empty, an open network), channel
# 1 to 13, an IPv4 agent address and a numeric port.
foreach(key ARM_NETWORK ARM_NETWORK_CHANNEL AGENT_ADDRESS AGENT_UDP_PORT)
    if(NOT DEFINED BARC_NET_${key} OR BARC_NET_${key} STREQUAL "")
        message(FATAL_ERROR "${barc_net_file}: ${key} is missing")
    endif()
endforeach()
if(NOT DEFINED BARC_NET_ARM_NETWORK_PASSWORD)
    message(FATAL_ERROR "${barc_net_file}: ARM_NETWORK_PASSWORD is missing (empty is an open network)")
endif()
string(LENGTH "${BARC_NET_ARM_NETWORK}" barc_len)
if(barc_len GREATER 32)
    message(FATAL_ERROR "${barc_net_file}: ARM_NETWORK has ${barc_len} characters; at most 32")
endif()
string(LENGTH "${BARC_NET_ARM_NETWORK_PASSWORD}" barc_len)
if(barc_len GREATER 0 AND (barc_len LESS 8 OR barc_len GREATER 63))
    message(FATAL_ERROR "${barc_net_file}: ARM_NETWORK_PASSWORD has ${barc_len} characters; "
            "WPA2 takes 8 to 63, or empty for an open network")
endif()
if(NOT BARC_NET_ARM_NETWORK_CHANNEL MATCHES "^([1-9]|1[0-3])$")
    message(FATAL_ERROR "${barc_net_file}: ARM_NETWORK_CHANNEL must be 1 to 13")
endif()
if(NOT BARC_NET_AGENT_ADDRESS MATCHES "^[0-9]+\\.[0-9]+\\.[0-9]+\\.[0-9]+$")
    message(FATAL_ERROR "${barc_net_file}: AGENT_ADDRESS must be an IPv4 address")
endif()
if(NOT BARC_NET_AGENT_UDP_PORT MATCHES "^[0-9]+$")
    message(FATAL_ERROR "${barc_net_file}: AGENT_UDP_PORT must be a number")
endif()

# Generic: the password still is the one published in network.defaults.
if(BARC_NET_ARM_NETWORK_PASSWORD STREQUAL BARC_NET_DEFAULT_ARM_NETWORK_PASSWORD)
    set(BARC_NETWORK_IS_GENERIC 1)
    message(WARNING "The arm's WiFi uses the GENERIC password of config/network.defaults, "
            "public in the repository. Copy it to config/network.local and change it there.")
else()
    set(BARC_NETWORK_IS_GENERIC 0)
endif()
message(STATUS "The arm's network: '${BARC_NET_ARM_NETWORK}', agent "
        "${BARC_NET_AGENT_ADDRESS}:${BARC_NET_AGENT_UDP_PORT} (from ${barc_net_file})")

# ---- barc_network.h ----
# Escapes value as the contents of a C string literal and returns it in out.
function(barc_c_string out value)
    string(REPLACE "\\" "\\\\" value "${value}")
    string(REPLACE "\"" "\\\"" value "${value}")
    set(${out} "${value}" PARENT_SCOPE)
endfunction()
barc_c_string(BARC_NETWORK_SSID_C "${BARC_NET_ARM_NETWORK}")
barc_c_string(BARC_NETWORK_PASSWORD_C "${BARC_NET_ARM_NETWORK_PASSWORD}")
file(MAKE_DIRECTORY "${CMAKE_BINARY_DIR}/barc_generated")
file(WRITE "${CMAKE_BINARY_DIR}/barc_generated/barc_network.h.tmp"
"/* Generated by central/CMakeLists.txt from ${barc_net_file}. Do not edit. */
#ifndef BARC_NETWORK_H
#define BARC_NETWORK_H
#define BARC_NETWORK_SSID       \"${BARC_NETWORK_SSID_C}\"
#define BARC_NETWORK_PASSWORD   \"${BARC_NETWORK_PASSWORD_C}\"
#define BARC_NETWORK_CHANNEL    ${BARC_NET_ARM_NETWORK_CHANNEL}
#define BARC_AGENT_ADDRESS      \"${BARC_NET_AGENT_ADDRESS}\"
#define BARC_AGENT_UDP_PORT     \"${BARC_NET_AGENT_UDP_PORT}\"
#define BARC_NETWORK_IS_GENERIC ${BARC_NETWORK_IS_GENERIC}
#endif
")
# Rewritten only when it changes, so an unchanged network rebuilds nothing.
configure_file("${CMAKE_BINARY_DIR}/barc_generated/barc_network.h.tmp"
               "${CMAKE_BINARY_DIR}/barc_generated/barc_network.h" COPYONLY)

# ---- ESP-IDF project ----
include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# Both variants resolve the same managed components (main/idf_component.yml:
# esp_hosted and esp_wifi_remote); their exact tree is pinned in this lock,
# kept in git (the repo's .gitignore leaves out files named dependencies.lock).
idf_build_set_property(DEPENDENCIES_LOCK "${CMAKE_CURRENT_LIST_DIR}/dependencies.lock.esp32p4")

# The ESP-IDF version the firmware is pinned to (toolchains.env); another one
# is refused unless BARC_ALLOW_OTHER_TOOLCHAIN is set.
file(STRINGS "${BARC_FIRMWARE_DIR}/toolchains.env" barc_idf_line REGEX "^IDF_VERSION=")
string(REGEX REPLACE "^IDF_VERSION=v?" "" barc_idf_want "${barc_idf_line}")
set(barc_idf_have "${IDF_VERSION_MAJOR}.${IDF_VERSION_MINOR}.${IDF_VERSION_PATCH}")
if(NOT barc_idf_have STREQUAL barc_idf_want)
    if(BARC_ALLOW_OTHER_TOOLCHAIN)
        message(WARNING "ESP-IDF ${barc_idf_have}, not the pinned ${barc_idf_want}")
    else()
        message(FATAL_ERROR
            "ESP-IDF ${barc_idf_have}, but the firmware is pinned to ${barc_idf_want} "
            "(toolchains.env). -DBARC_ALLOW_OTHER_TOOLCHAIN=ON builds anyway.")
    endif()
endif()

# The board's version comes from version.txt (ESP-IDF reads it as PROJECT_VER).
project(barc_central)
