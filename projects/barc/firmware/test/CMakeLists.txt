# Host unit tests of the firmware's pure logic: plain gcc, no board, no SDK.
#
#   test/run.sh            (configure, build, ctest)
#
# Each test is one executable that returns 0 on success; test_util.h has the
# CHECK macro. The logic under test lives in files with no board headers, so
# the same source is compiled here and on the MCU.
cmake_minimum_required(VERSION 3.16)
project(barc_firmware_tests C CXX)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Werror)

set(FW_DIR "${CMAKE_CURRENT_LIST_DIR}/..")
include_directories("${CMAKE_CURRENT_LIST_DIR}" "${FW_DIR}/common" "${FW_DIR}/central/config")

enable_testing()

# The shared CAN header builds as C on both boards and as C++ (the node's
# proven code is C++): one test in each language.
add_executable(test_can_protocol test_can_protocol.c)
add_test(NAME can_protocol COMMAND test_can_protocol)
add_executable(test_can_protocol_cxx test_can_protocol_cxx.cpp)
add_test(NAME can_protocol_cxx COMMAND test_can_protocol_cxx)
