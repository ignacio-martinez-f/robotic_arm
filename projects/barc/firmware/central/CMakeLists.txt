# PCB-Central firmware (ESP32-P4).
#
# One code base, two variants, picked by the defaults file passed on the
# command line (build.sh does it):
#
#   idf.py -B build_hw   -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.hw"   build
#   idf.py -B build_mock -DSDKCONFIG_DEFAULTS="sdkconfig.defaults;sdkconfig.mock" build
#
# hw drives the arm; mock has no drivers and no CAN and plays the ring as its
# joint states (PLAN.md, decision 10). Each variant keeps its resolved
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

include($ENV{IDF_PATH}/tools/cmake/project.cmake)

# The ESP-IDF the proven tests were built with (toolchains.env).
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
