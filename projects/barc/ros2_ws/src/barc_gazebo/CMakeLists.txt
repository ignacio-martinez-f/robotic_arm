cmake_minimum_required(VERSION 3.8)
project(barc_gazebo)

find_package(ament_cmake REQUIRED)

# Data-only package: simulation assembly, controllers, launch, the worlds and
# the objects they include (models/, on GZ_SIM_RESOURCE_PATH).
install(
  DIRECTORY urdf config launch worlds models
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
