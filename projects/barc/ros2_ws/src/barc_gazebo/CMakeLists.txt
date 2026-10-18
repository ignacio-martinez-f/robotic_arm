cmake_minimum_required(VERSION 3.8)
project(barc_gazebo)

find_package(ament_cmake REQUIRED)

# Data-only package: simulation assembly, controllers and launch.
install(
  DIRECTORY urdf config launch worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
