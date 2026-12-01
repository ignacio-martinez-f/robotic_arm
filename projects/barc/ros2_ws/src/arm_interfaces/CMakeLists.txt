cmake_minimum_required(VERSION 3.8)
project(arm_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# No DEPENDENCIES on purpose: the arm's firmware compiles these messages inside
# its micro-ROS build, and every package listed here would have to be compiled
# there too.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TrajectoryChunk.msg"
  "msg/ExecStatus.msg"
  "msg/ExecCommand.msg"
  "msg/Estop.msg"
  "msg/Drives.msg"
  # Contract version 2 (FirmwareInfo.CONTRACT_VERSION): projects/barc/firmware, Stage 3.
  "msg/FirmwareInfo.msg"
  "msg/ArmFault.msg"
  "msg/ConsoleLine.msg"
  "msg/EncoderState.msg"
  "msg/ZeroJoint.msg"
  "msg/ControlMode.msg"
  "msg/ToolConfig.msg"
  "msg/ToolOutputs.msg"
  "msg/ToolStatus.msg"
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)

  # The Python in test/ is the only Python in the package.
  ament_add_pytest_test(test_flake8 test/test_flake8.py)
  ament_add_pytest_test(test_package_xml test/test_package_xml.py)
  # The firmware reads these messages as a fixed byte layout, so a field that
  # moves, grows or changes type breaks the arm silently; this test says so.
  ament_add_pytest_test(test_contract test/test_contract.py)
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
