# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Display the arm in RViz2 with a joint_state_publisher_gui (no physics).

Quick kinematic and visual check of the model: sliders move the joints,
nothing is planned or simulated.
"""
from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("barc_description")
    model = PathJoinSubstitution([pkg, "urdf", "arm.urdf.xacro"])
    rviz_cfg = PathJoinSubstitution([pkg, "rviz", "arm.rviz"])

    # Build the model from xacro (pure model; the Gazebo layer lives in barc_gazebo).
    # ParameterValue(..., value_type=str) keeps the result a string: without it
    # the launch system would parse the URDF text as YAML.
    robot_description = {
        "robot_description": ParameterValue(
            Command(["xacro ", model]),
            value_type=str)
    }

    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             output="screen", parameters=[robot_description]),

        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             output="screen"),

        Node(package="rviz2", executable="rviz2", output="screen",
             arguments=["-d", rviz_cfg]),
    ])
