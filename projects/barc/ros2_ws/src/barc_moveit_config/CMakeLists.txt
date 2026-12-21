cmake_minimum_required(VERSION 3.22)
project(barc_moveit_config)

# Data-only package: the planner configuration (config/) and the launch files
# of the MoveIt Setup Assistant (launch/).
find_package(ament_cmake REQUIRED)

ament_package()

# The pattern comes from the Setup Assistant's template and matches no file
# (a PATTERN is matched against the end of the path, and the file is
# setup_assistant.launch.py), so all of launch/ is installed. That is what
# lets `ros2 launch barc_moveit_config setup_assistant.launch.py` reopen this
# package in the Assistant, with .setup_assistant below.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
    PATTERN "setup_assistant.launch" EXCLUDE)
endif()

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
# The Setup Assistant reads .setup_assistant when the package is opened again.
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})
