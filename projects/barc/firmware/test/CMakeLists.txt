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
include_directories("${CMAKE_CURRENT_LIST_DIR}" "${FW_DIR}/common" "${FW_DIR}/central/config"
                    "${FW_DIR}/central/main")

enable_testing()

# The shared CAN header builds as C on both boards and as C++ (the node's
# proven code is C++): one test in each language.
add_executable(test_can_protocol test_can_protocol.c)
add_test(NAME can_protocol COMMAND test_can_protocol)
add_executable(test_can_protocol_cxx test_can_protocol_cxx.cpp)
add_test(NAME can_protocol_cxx COMMAND test_can_protocol_cxx)

# The central's trajectory ring and braking: the board's own player.c, with
# a clock the test moves (player_port_host.c).
add_executable(test_player test_player.c player_port_host.c "${FW_DIR}/central/main/player.c")
target_link_libraries(test_player m)
add_test(NAME player COMMAND test_player)

# The drivers' masks and their rules (central/main/drives.c), contract 2.
add_executable(test_drives test_drives.c "${FW_DIR}/central/main/drives.c")
add_test(NAME drives COMMAND test_drives)

# The node's pure logic (node/): its buttons, its side of the boards' link,
# and the tool's ports in every situation (Stage 4).
include_directories("${FW_DIR}/node")
add_executable(test_node_buttons test_node_buttons.c "${FW_DIR}/node/node_buttons.c")
add_test(NAME node_buttons COMMAND test_node_buttons)
add_executable(test_node_led test_node_led.c "${FW_DIR}/node/node_led.c")
target_include_directories(test_node_led PRIVATE "${FW_DIR}/node")
add_test(NAME node_led COMMAND test_node_led)
add_executable(test_node_link test_node_link.c "${FW_DIR}/node/node_link.c")
add_test(NAME node_link COMMAND test_node_link)
add_executable(test_node_tool test_node_tool.c "${FW_DIR}/node/node_tool.c")
add_test(NAME node_tool COMMAND test_node_tool)

# The central's hw variant (Stage 5): the step follower and the emergency
# brake, the encoders' unwrapping (J4's turns), and the watchers: the
# following monitor, the arming checklist, the central's side of the link,
# the node's events in words.
set(CENTRAL_MAIN "${FW_DIR}/central/main")
add_executable(test_step_follow test_step_follow.c "${CENTRAL_MAIN}/step_follow.c"
               "${CENTRAL_MAIN}/arm_config.c")
target_link_libraries(test_step_follow m)
add_test(NAME step_follow COMMAND test_step_follow)
add_executable(test_joint_unwrap test_joint_unwrap.c "${CENTRAL_MAIN}/joint_unwrap.c"
               "${CENTRAL_MAIN}/arm_config.c")
target_link_libraries(test_joint_unwrap m)
add_test(NAME joint_unwrap COMMAND test_joint_unwrap)
add_executable(test_central_checks test_central_checks.c "${CENTRAL_MAIN}/following.c"
               "${CENTRAL_MAIN}/arm_checks.c" "${CENTRAL_MAIN}/central_link.c"
               "${CENTRAL_MAIN}/node_words.c" "${CENTRAL_MAIN}/arm_config.c")
target_link_libraries(test_central_checks m)
add_test(NAME central_checks COMMAND test_central_checks)

# The configuration (Stage 6): defaults, the flash block, the keys, and the
# console that reads and writes them.
add_executable(test_arm_config test_arm_config.c "${CENTRAL_MAIN}/arm_config.c")
target_link_libraries(test_arm_config m)
add_test(NAME arm_config COMMAND test_arm_config)
add_executable(test_console test_console.c "${CENTRAL_MAIN}/console.c" "${CENTRAL_MAIN}/arm_config.c")
target_link_libraries(test_console m)
add_test(NAME console COMMAND test_console)

# The closed loop and the calibration (Stage 7): the PID, the backlash, the
# follower with the PID on a joint that loses steps, the tests' motions.
add_executable(test_closed_loop test_closed_loop.c "${CENTRAL_MAIN}/closed_loop.c"
               "${CENTRAL_MAIN}/step_follow.c" "${CENTRAL_MAIN}/arm_config.c")
target_link_libraries(test_closed_loop m)
add_test(NAME closed_loop COMMAND test_closed_loop)
add_executable(test_cal_profile test_cal_profile.c "${CENTRAL_MAIN}/cal_profile.c")
target_link_libraries(test_cal_profile m)
add_test(NAME cal_profile COMMAND test_cal_profile)

# The host's calibration analysis (tools/cal_analyze.py, Stage 7): synthetic
# recordings of every test, analysed back. Standard library only.
add_test(NAME cal_analyze COMMAND python3 "${FW_DIR}/tools/test_cal_analyze.py")
