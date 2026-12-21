cmake_minimum_required(VERSION 3.8)
project(barc_gazebo)

find_package(ament_cmake REQUIRED)

# Data-only package: simulation assembly, controllers, launch, the worlds and
# the objects they include (models/, on GZ_SIM_RESOURCE_PATH).
install(
  DIRECTORY urdf config launch worlds models
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # The arm spawned again for a tool change comes back where it was: the
  # sources are read, not the installed copy, like barc_description's test.
  ament_add_pytest_test(test_respawn_posture test/test_respawn_posture.py
    ENV BARC_GAZEBO_DIR=${CMAKE_CURRENT_SOURCE_DIR})
  # The base correction reaches joint_1 through the simulation xacro.
  ament_add_pytest_test(test_base_correction test/test_base_correction.py
    ENV BARC_GAZEBO_DIR=${CMAKE_CURRENT_SOURCE_DIR})
endif()

ament_package()
