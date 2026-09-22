"""Spawn the arm in Gazebo Harmonic with gz_ros2_control.

Brings up Gazebo (empty world), robot_state_publisher (sim time), the arm
entity, a /clock bridge, and the joint_state_broadcaster + arm_controller.
The robot_description is the simulation assembly (arm.gazebo.xacro), which
pulls the shared model from arm_description and adds the Gazebo layer.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    sim_pkg = FindPackageShare("sim_gazebo")
    desc_pkg = FindPackageShare("arm_description")
    ros_gz_sim = FindPackageShare("ros_gz_sim")
    model = PathJoinSubstitution([sim_pkg, "urdf", "arm.gazebo.xacro"])

    start_rviz = LaunchConfiguration("gz_rviz")
    gz_args = LaunchConfiguration("gz_args")

    # Gazebo resolves package:// (model://) mesh URIs via GZ_SIM_RESOURCE_PATH.
    # The meshes live in arm_description, so point it at that package's share parent.
    set_resource_path = SetEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH",
        os.pathsep.join([
            os.path.dirname(get_package_share_directory("arm_description")),
            os.path.join(get_package_share_directory("sim_gazebo"), "worlds"),
            os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
        ]))

    robot_description = {
        "robot_description": ParameterValue(
            Command(["xacro ", model]),
            value_type=str),
        "use_sim_time": True,
    }

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([ros_gz_sim, "launch", "gz_sim.launch.py"])),
        launch_arguments={"gz_args": gz_args}.items(),
    )
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               output="screen", parameters=[robot_description])
    spawn = Node(package="ros_gz_sim", executable="create", output="screen",
                 arguments=["-topic", "robot_description", "-name", "arm", "-z", "0.0"])
    clock_bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", output="screen",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"])
    jsb = Node(package="controller_manager", executable="spawner",
               arguments=["joint_state_broadcaster"], output="screen")
    arm_ctrl = Node(package="controller_manager", executable="spawner",
                    arguments=["arm_controller"], output="screen")
    rviz = Node(package="rviz2", executable="rviz2", output="screen",
                condition=IfCondition(start_rviz),
                arguments=["-d", PathJoinSubstitution([desc_pkg, "rviz", "arm.rviz"])],
                parameters=[{"use_sim_time": True}])

    return LaunchDescription([
        set_resource_path,
        # Named gz_rviz, not rviz: an included launch file inherits the parent's
        # launch configurations, and sim_moveit.launch.py has its own "rviz".
        DeclareLaunchArgument("gz_rviz", default_value="false", description="Also open RViz"),
        # Our own world (sim_gazebo/worlds/arm_world.sdf), not the stock
        # empty.sdf: its lighting is controlled, so model colours keep their
        # saturation and the look does not depend on the installed Gazebo.
        # GZ_SIM_RESOURCE_PATH below already covers this package's share dir.
        DeclareLaunchArgument("gz_args", default_value=[
                                  "-r -v4 --gui-config ",
                                  PathJoinSubstitution([sim_pkg, "config", "gui.config"]),
                                  " arm_world.sdf"],
                              description="Gazebo args; use '-s -r -v1 arm_world.sdf' for headless"),
        gazebo, rsp, clock_bridge, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[arm_ctrl])),
        rviz,
    ])
