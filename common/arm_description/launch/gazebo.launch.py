"""Spawn the arm in Gazebo Harmonic with gz_ros2_control.

Brings up:
  * Gazebo (empty world) via ros_gz_sim
  * robot_state_publisher (sim time)
  * the arm entity (spawned from /robot_description)
  * a /clock bridge (ros_gz_bridge)
  * joint_state_broadcaster + arm_controller (JointTrajectoryController)

The controllers are loaded after the entity is spawned so the
gz_ros2_control controller_manager is already up.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (Command, LaunchConfiguration,
                                  PathJoinSubstitution)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("arm_description")
    ros_gz_sim = FindPackageShare("ros_gz_sim")
    model = PathJoinSubstitution([pkg, "urdf", "arm.urdf.xacro"])

    include_tool = LaunchConfiguration("include_tool")
    start_rviz = LaunchConfiguration("rviz")
    gz_args = LaunchConfiguration("gz_args")

    # Let Gazebo resolve the package:// (model://) mesh URIs to real files.
    # gz searches GZ_SIM_RESOURCE_PATH for "arm_description/meshes/...", so it
    # must contain the parent of this package's share directory.
    set_resource_path = SetEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH",
        os.pathsep.join([
            os.path.dirname(get_package_share_directory("arm_description")),
            os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
        ]))

    # ParameterValue(..., value_type=str) keeps the xacro output a string
    # (otherwise launch tries to parse robot_description as YAML and fails).
    robot_description = {
        "robot_description": ParameterValue(
            Command(["xacro ", model, " sim_gz:=true", " include_tool:=", include_tool]),
            value_type=str),
        "use_sim_time": True,
    }

    # Gazebo with an empty world. gz_args default opens the GUI; for a headless
    # run (e.g. over SSH) pass gz_args:="-s -r -v1 empty.sdf" (-s = server only).
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([ros_gz_sim, "launch", "gz_sim.launch.py"])),
        launch_arguments={"gz_args": gz_args}.items(),
    )

    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               output="screen", parameters=[robot_description])

    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-topic", "robot_description",
                            "-name", "arm", "-z", "0.0"])

    clock_bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", output="screen",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"])

    jsb_spawner = Node(package="controller_manager", executable="spawner",
                       arguments=["joint_state_broadcaster"], output="screen")
    arm_spawner = Node(package="controller_manager", executable="spawner",
                       arguments=["arm_controller"], output="screen")

    rviz = Node(package="rviz2", executable="rviz2", output="screen",
                condition=IfCondition(start_rviz),
                arguments=["-d", PathJoinSubstitution([pkg, "rviz", "arm.rviz"])],
                parameters=[{"use_sim_time": True}])

    return LaunchDescription([
        set_resource_path,
        DeclareLaunchArgument("include_tool", default_value="true",
                              description="Attach the tricolor 3-axis tool marker"),
        DeclareLaunchArgument("rviz", default_value="false",
                              description="Also open RViz"),
        DeclareLaunchArgument("gz_args", default_value="-r -v4 empty.sdf",
                              description="Gazebo args; use '-s -r -v1 empty.sdf' for headless"),
        gazebo,
        rsp,
        clock_bridge,
        spawn,
        # Chain: entity spawned -> load joint_state_broadcaster -> load arm_controller
        RegisterEventHandler(OnProcessExit(target_action=spawn,
                                           on_exit=[jsb_spawner])),
        RegisterEventHandler(OnProcessExit(target_action=jsb_spawner,
                                           on_exit=[arm_spawner])),
        rviz,
    ])
