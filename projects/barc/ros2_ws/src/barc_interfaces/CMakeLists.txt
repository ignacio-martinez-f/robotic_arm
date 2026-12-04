cmake_minimum_required(VERSION 3.8)
project(barc_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SystemState.msg"
  "msg/ExecutionState.msg"
  "msg/JogStep.msg"
  "msg/EventLog.msg"
  "msg/Waypoint.msg"
  "msg/RoutineSummary.msg"
  "msg/RoutineCatalogue.msg"
  "msg/PlaybackState.msg"
  "msg/RoutineStep.msg"
  "msg/ToolArg.msg"
  "msg/ToolState.msg"
  "msg/ToolChannel.msg"
  "msg/ToolEntry.msg"
  "msg/ToolLibrary.msg"
  "msg/Heartbeat.msg"
  "msg/Alarm.msg"
  "msg/ActiveAlarms.msg"
  "msg/ControllerBinding.msg"
  "msg/ControllerBindings.msg"
  "msg/LinkOption.msg"
  "msg/LinkPort.msg"
  "msg/LinkState.msg"
  "msg/TeachState.msg"
  "msg/ArmPosition.msg"
  "msg/WorkZero.msg"
  "msg/NamedValue.msg"
  "msg/ExternalToolState.msg"
  "msg/ArmReadiness.msg"
  "msg/SignalDecl.msg"
  "msg/VariableDecl.msg"
  "msg/WatchDecl.msg"
  "msg/RoutineCapture.msg"
  "msg/RoutineValue.msg"
  "msg/RoutineValues.msg"

  "srv/SetMode.srv"
  "srv/SetReferenceFrame.srv"
  "srv/SetWorkSpace.srv"
  "srv/SetZero.srv"
  "srv/RaiseAlarm.srv"
  "srv/SetPlayback.srv"
  "srv/SaveWaypoint.srv"
  "srv/LoadRoutine.srv"
  "srv/ListRoutines.srv"
  "srv/EditRoutine.srv"
  "srv/SetLibraryPath.srv"
  "srv/ToolCommand.srv"
  "srv/SetTool.srv"
  "srv/EditTool.srv"
  "srv/TriggerAction.srv"
  "srv/SimulateFault.srv"
  "srv/Translate.srv"
  "srv/SetPort.srv"
  "srv/TeachCommand.srv"
  "srv/SetDrives.srv"
  "srv/SetDriver.srv"
  "srv/ZeroJoint.srv"
  "srv/SetControlMode.srv"

  "action/MoveToPosition.action"
  "action/ExecuteRoutine.action"
  "action/ToolAction.action"

  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
