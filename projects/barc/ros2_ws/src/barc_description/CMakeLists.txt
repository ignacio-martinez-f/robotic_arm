cmake_minimum_required(VERSION 3.8)
project(barc_description)

find_package(ament_cmake REQUIRED)

# Data-only package: installs the model (urdf, meshes), the launch file and
# the RViz configuration.
install(
  DIRECTORY urdf meshes launch rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)

  # urdf/arm_no_tool.urdf is the flattening of arm.urdf.xacro, and the two are
  # read by different consumers (MoveIt takes the flat one, Gazebo the xacro).
  # The test re-runs xacro and compares, so it has to see the sources: the
  # installed copy under share/ could pass on a stale snapshot while the real
  # files drift apart. ARM_DESCRIPTION_DIR hands it the source folder.
  ament_add_pytest_test(test_urdf_sync test/test_urdf_sync.py
    ENV ARM_DESCRIPTION_DIR=${CMAKE_CURRENT_SOURCE_DIR})
  # The base-correction arguments of the xacro move joint_1 and nothing else.
  ament_add_pytest_test(test_base_correction test/test_base_correction.py
    ENV ARM_DESCRIPTION_DIR=${CMAKE_CURRENT_SOURCE_DIR})
endif()

ament_package()
