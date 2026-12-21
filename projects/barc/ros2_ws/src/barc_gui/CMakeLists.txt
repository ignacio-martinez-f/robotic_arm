cmake_minimum_required(VERSION 3.16)
project(barc_gui)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# Qt generates code for signals: without this, every class with Q_OBJECT fails
# to link with an error that does not mention Qt.
set(CMAKE_AUTOMOC ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcutils REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
find_package(ament_index_cpp REQUIRED)
find_package(barc_interfaces REQUIRED)
# The firmware contract (version 2): ArmFault and EncoderState.
find_package(arm_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_rendering REQUIRED)
# /help reads barc_input_router's command catalogue, a YAML file.
find_package(yaml-cpp REQUIRED)

# The library: everything but main, so that the tests can link it.
# The HEADERS are in the list on purpose. AUTOMOC pairs `src/x.cpp` with
# `src/x.hpp`; these live in include/barc_gui/, another path, so without them
# listed moc generates nothing. The symptom is a link error about vtables and
# undefined signals that does not mention Qt anywhere.
add_library(barc_gui_lib
  src/texts.cpp
  src/translator.cpp
  src/units.cpp
  src/bridge.cpp
  src/fonts.cpp
  src/clickable.cpp
  src/no_wheel_combo.cpp
  src/mode_panel.cpp
  src/log_panel.cpp
  src/command_line.cpp
  src/status_panels.cpp
  src/tabs.cpp
  src/routines_tab.cpp
  src/view.cpp
  src/window.cpp
  src/pad_map.cpp
  src/teach.cpp
  src/tool_tab.cpp
  src/commands.cpp
  include/barc_gui/bridge.hpp
  include/barc_gui/commands.hpp
  include/barc_gui/fonts.hpp
  include/barc_gui/clickable.hpp
  include/barc_gui/no_wheel_combo.hpp
  include/barc_gui/mode_panel.hpp
  include/barc_gui/log_panel.hpp
  include/barc_gui/command_line.hpp
  include/barc_gui/pad_map.hpp
  include/barc_gui/teach.hpp
  include/barc_gui/tool_tab.hpp
  include/barc_gui/status_panels.hpp
  include/barc_gui/tabs.hpp
  include/barc_gui/routines_tab.hpp
  include/barc_gui/view.hpp
  include/barc_gui/window.hpp
)
target_include_directories(barc_gui_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(barc_gui_lib PUBLIC
  Qt5::Widgets
  rviz_common::rviz_common
  rviz_rendering::rviz_rendering
  yaml-cpp::yaml-cpp)
ament_target_dependencies(barc_gui_lib PUBLIC
  rclcpp barc_interfaces arm_interfaces ament_index_cpp
  sensor_msgs std_msgs moveit_msgs geometry_msgs tf2 tf2_ros
  rviz_common rviz_rendering)

add_executable(barc_gui src/main.cpp)
target_link_libraries(barc_gui barc_gui_lib)
# main.cpp routines rviz_common's own log through rcutils.
ament_target_dependencies(barc_gui rcutils)

install(TARGETS barc_gui DESTINATION lib/${PROJECT_NAME})
# The icons are the only thing this package reads at run time from share/:
# window.cpp finds them with get_package_share_directory. The 3D view needs
# nothing else -- view.cpp builds it with createDisplay and loads no .rviz, so
# no configuration directory is installed here.
install(DIRECTORY icons DESTINATION share/${PROJECT_NAME} OPTIONAL)

install(TARGETS barc_gui_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_texts test/test_texts.cpp)
  target_link_libraries(test_texts barc_gui_lib)
  ament_add_gtest(test_pad_map test/test_pad_map.cpp)
  target_link_libraries(test_pad_map barc_gui_lib)
  # What the Status tab lets be pressed (the drives strip, the driver
  # toggles, Set zero): plain functions, no display needed.
  ament_add_gtest(test_status_logic test/test_status_logic.cpp)
  target_link_libraries(test_status_logic barc_gui_lib)

  # This test READS THE SOURCES, so it needs to know where they are. It gets
  # the directory instead of a copy of the files: a copy goes stale, and a test
  # that looks at a stale copy passes while the fault is in the real one.
  ament_add_gtest(test_keys test/test_keys.cpp)
  target_link_libraries(test_keys barc_gui_lib)
  target_compile_definitions(test_keys PRIVATE
    SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")

  # The catalogue from the SOURCE tree, next door, for the same reason: the
  # installed copy could be another checkout's.
  ament_add_gtest(test_commands test/test_commands.cpp)
  target_link_libraries(test_commands barc_gui_lib)
  target_compile_definitions(test_commands PRIVATE
    SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    CATALOGUE="${CMAKE_CURRENT_SOURCE_DIR}/../barc_input_router/config/commands.yaml")
endif()

ament_export_include_directories(include)
ament_export_libraries(barc_gui_lib)
ament_package()
