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
# The firmware's messages: ArmFault and EncoderState.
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
  src/alarm_dialog.cpp
  src/alarms_panel.cpp
  src/bridge.cpp
  src/bridge_port.cpp
  src/bridge_readings.cpp
  src/bridge_requests.cpp
  src/bridge_teach.cpp
  src/bridge_translation.cpp
  src/clickable.cpp
  src/command_line.cpp
  src/commands.cpp
  src/control_mode_panel.cpp
  src/coordinates_panel.cpp
  src/drivers_panel.cpp
  src/fonts.cpp
  src/joints_panel.cpp
  src/link_panel.cpp
  src/link_panel_draw.cpp
  src/link_port.cpp
  src/log_panel.cpp
  src/mode_panel.cpp
  src/motion_tab.cpp
  src/motion_tab_goals.cpp
  src/motion_tab_jog.cpp
  src/no_wheel_combo.cpp
  src/nodes_panel.cpp
  src/number_text.cpp
  src/pad_canvas.cpp
  src/pad_map.cpp
  src/position_panel.cpp
  src/routine_table.cpp
  src/routines_tab.cpp
  src/routines_tab_list.cpp
  src/routines_tab_run.cpp
  src/separators.cpp
  src/spinner.cpp
  src/status_logic.cpp
  src/status_look.cpp
  src/teach_ask.cpp
  src/teach_cells.cpp
  src/teach_mini.cpp
  src/teach_tab.cpp
  src/teach_tab_steps.cpp
  src/texts.cpp
  src/tool_tab.cpp
  src/tool_tab_build.cpp
  src/tool_tab_library.cpp
  src/tool_tab_orders.cpp
  src/translator.cpp
  src/units.cpp
  src/view.cpp
  src/window.cpp
  src/window_commands.cpp
  src/window_help.cpp
  src/window_language.cpp
  src/window_layout.cpp
  src/window_restart.cpp
  src/window_teach.cpp
  src/window_updates.cpp
  src/wrapped_tip.cpp
  include/barc_gui/alarm_dialog.hpp
  include/barc_gui/alarms_panel.hpp
  include/barc_gui/bridge.hpp
  include/barc_gui/clamped_label.hpp
  include/barc_gui/clickable.hpp
  include/barc_gui/colors.hpp
  include/barc_gui/command_line.hpp
  include/barc_gui/commands.hpp
  include/barc_gui/control_mode_panel.hpp
  include/barc_gui/coordinates_panel.hpp
  include/barc_gui/drivers_panel.hpp
  include/barc_gui/fonts.hpp
  include/barc_gui/joints_panel.hpp
  include/barc_gui/link_panel.hpp
  include/barc_gui/link_port.hpp
  include/barc_gui/log_panel.hpp
  include/barc_gui/mode_panel.hpp
  include/barc_gui/motion_tab.hpp
  include/barc_gui/no_wheel_combo.hpp
  include/barc_gui/nodes_panel.hpp
  include/barc_gui/number_text.hpp
  include/barc_gui/pad_canvas.hpp
  include/barc_gui/pad_drawing.hpp
  include/barc_gui/pad_map.hpp
  include/barc_gui/position_panel.hpp
  include/barc_gui/readings.hpp
  include/barc_gui/routine_table.hpp
  include/barc_gui/routines_tab.hpp
  include/barc_gui/separators.hpp
  include/barc_gui/spinner.hpp
  include/barc_gui/status_logic.hpp
  include/barc_gui/status_look.hpp
  include/barc_gui/teach_ask.hpp
  include/barc_gui/teach_cells.hpp
  include/barc_gui/teach_mini.hpp
  include/barc_gui/teach_tab.hpp
  include/barc_gui/texts.hpp
  include/barc_gui/tool_tab.hpp
  include/barc_gui/units.hpp
  include/barc_gui/view.hpp
  include/barc_gui/window.hpp
  include/barc_gui/wrapped_tip.hpp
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
