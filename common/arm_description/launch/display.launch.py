"""Display the arm in RViz2 with a joint_state_publisher_gui (no physics).

Quick kinematic/visual check, equivalent to the old RViz workflow.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("arm_description")
    model = PathJoinSubstitution([pkg, "urdf", "arm.urdf.xacro"])
    rviz_cfg = PathJoinSubstitution([pkg, "rviz", "arm.rviz"])

    include_tool = LaunchConfiguration("include_tool")

    # Build the description from xacro; sim_gz:=false drops the ros2_control
    # plugin (RViz does not need it and has no controller_manager running).
    # ParameterValue(..., value_type=str) keeps it a string (not parsed as YAML).
    robot_description = {
        "robot_description": ParameterValue(
            Command(["xacro ", model, " sim_gz:=false", " include_tool:=", include_tool]),
            value_type=str)
    }

    return LaunchDescription([
        DeclareLaunchArgument("include_tool", default_value="true",
                              description="Attach the tricolor 3-axis tool marker"),

        Node(package="robot_state_publisher", executable="robot_state_publisher",
             output="screen", parameters=[robot_description]),

        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             output="screen"),

        Node(package="rviz2", executable="rviz2", output="screen",
             arguments=["-d", rviz_cfg]),
    ])
