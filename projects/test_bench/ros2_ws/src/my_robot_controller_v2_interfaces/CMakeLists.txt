cmake_minimum_required(VERSION 3.8)
project(my_robot_controller_v2_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ControllerState.msg"
  "msg/ControlStatus.msg"
  "srv/SafetyAction.srv"
  "srv/PositionIncrement.srv"
  "srv/GetRouterProfile.srv"
  "srv/GetControllerState.srv"
  "srv/Esp32SetPositionTarget.srv"
  "msg/RouterProfile.msg"
  "srv/GetConfig.srv"
  "srv/SetConfig.srv"
  "srv/ListConfigKeys.srv"
  "msg/ConfigChange.msg"
  "action/MoveToPosition.action"
  DEPENDENCIES builtin_interfaces
)

ament_package()
