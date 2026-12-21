cmake_minimum_required(VERSION 3.16)
project(barc_tool_sdk)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(barc_interfaces REQUIRED)

# C++: a library that a tool's package links (find_package(barc_tool_sdk),
# target_link_libraries(my_node barc_tool_sdk::barc_tool_sdk)).
add_library(barc_tool_sdk src/barc_tool.cpp)
target_include_directories(barc_tool_sdk PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(barc_tool_sdk PUBLIC
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${barc_interfaces_TARGETS})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS barc_tool_sdk
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

# Python: the same, as the module barc_tool_sdk.
ament_python_install_package(${PROJECT_NAME})

# The generator of a tool's package: ros2 run barc_tool_sdk new_tool NAME ...
install(PROGRAMS scripts/new_tool DESTINATION lib/${PROJECT_NAME})
# The checker of a tool: ros2 run barc_tool_sdk check SHEET ...
install(PROGRAMS scripts/check DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_python_sdk test/test_python_sdk.py TIMEOUT 60)
  ament_add_pytest_test(test_new_tool test/test_new_tool.py TIMEOUT 60)
  ament_add_pytest_test(test_sheet test/test_sheet.py TIMEOUT 60)
  ament_add_pytest_test(test_check_domain test/test_check_domain.py TIMEOUT 60)
  ament_add_pytest_test(test_flake8 test/test_flake8.py TIMEOUT 60)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rclcpp_action barc_interfaces)
ament_package()
