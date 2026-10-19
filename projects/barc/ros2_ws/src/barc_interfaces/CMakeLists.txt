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
  "msg/RouteSummary.msg"
  "msg/RouteCatalogue.msg"
  "msg/PlaybackState.msg"
  "msg/RouteStep.msg"
  "msg/ToolState.msg"
  "msg/ToolChannel.msg"
  "msg/ToolEntry.msg"
  "msg/ToolLibrary.msg"
  "msg/Heartbeat.msg"
  "msg/ArmFault.msg"
  "msg/Alarm.msg"
  "msg/ActiveAlarms.msg"
  "msg/ControllerBinding.msg"
  "msg/ControllerBindings.msg"
  "msg/LinkOption.msg"
  "msg/LinkPort.msg"
  "msg/LinkState.msg"
  "msg/TeachState.msg"

  "srv/SetMode.srv"
  "srv/SetReferenceFrame.srv"
  "srv/SetWorkSpace.srv"
  "srv/SetZero.srv"
  "srv/RaiseAlarm.srv"
  "srv/SetPlayback.srv"
  "srv/SaveWaypoint.srv"
  "srv/LoadRoute.srv"
  "srv/ListRoutes.srv"
  "srv/EditRoute.srv"
  "srv/SetLibraryPath.srv"
  "srv/ToolCommand.srv"
  "srv/SetTool.srv"
  "srv/EditTool.srv"
  "srv/TriggerAction.srv"
  "srv/SimulateFault.srv"
  "srv/Translate.srv"
  "srv/SetPort.srv"
  "srv/TeachCommand.srv"

  "action/MoveToPosition.action"
  "action/ExecuteRoute.action"

  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
