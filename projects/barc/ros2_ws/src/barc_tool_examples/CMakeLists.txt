# Examples of BARC external tools, in Python and C++, for a third party to copy:
# a screwdriver written from scratch and an adapter to a gripper's ROS 2 driver.
# C++ ones are built here; Python ones are installed under the names *_py.
cmake_minimum_required(VERSION 3.16)
project(barc_tool_examples)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(barc_tool_sdk REQUIRED)
find_package(control_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# A driver from scratch, in C++ ...
add_executable(screwdriver_cpp src/screwdriver.cpp)
target_link_libraries(screwdriver_cpp barc_tool_sdk::barc_tool_sdk)
install(TARGETS screwdriver_cpp DESTINATION lib/${PROJECT_NAME})

# ... and the same in Python.
install(PROGRAMS scripts/screwdriver.py
  DESTINATION lib/${PROJECT_NAME} RENAME screwdriver_py)

# An adapter to a driver that already exists, in C++ ...
add_executable(gripper_adapter_cpp src/gripper_adapter.cpp)
target_link_libraries(gripper_adapter_cpp
  barc_tool_sdk::barc_tool_sdk
  ${control_msgs_TARGETS}
  ${sensor_msgs_TARGETS})
install(TARGETS gripper_adapter_cpp DESTINATION lib/${PROJECT_NAME})

# ... and in Python.
install(PROGRAMS scripts/gripper_adapter.py
  DESTINATION lib/${PROJECT_NAME} RENAME gripper_adapter_py)

# The stand-in for the maker's driver: ros2_control on mock hardware.
install(DIRECTORY gripper_driver DESTINATION share/${PROJECT_NAME})

# Their sheets, to fit them in BARC or hold them to the contract with check.
install(DIRECTORY sheets DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # The examples, started as BARC starts a tool, held to the contract.
  ament_add_pytest_test(test_contract test/test_contract.py TIMEOUT 300
    ENV EXAMPLES_LIB=${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}
        EXAMPLES_SHARE=${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME})
  # What new_tool writes, built and started: four packages, so it takes a while.
  ament_add_pytest_test(test_generated test/test_generated.py TIMEOUT 600)
  # check on the examples' sheets, in both languages, and on broken tools.
  ament_add_pytest_test(test_check test/test_check.py TIMEOUT 600
    ENV EXAMPLES_SHARE=${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME})
  ament_add_pytest_test(test_flake8 test/test_flake8.py TIMEOUT 60)
endif()

ament_package()
