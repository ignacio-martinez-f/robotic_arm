# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Bring up link_manager on its own.

Not how the system normally starts: launch_barc.sh runs the node with
`ros2 run` and passes it the port to open. This file is for the node alone --
putting it back after it died (it adopts the stack it finds up, so nothing is
duplicated), or trying it against a system that is already running.

  ros2 launch barc_link_manager link_manager.launch.py                   # no port
  ros2 launch barc_link_manager link_manager.launch.py initial_port:=sim
  ros2 launch barc_link_manager link_manager.launch.py initial_port:=sim \
        initial_option:=cube_stacking.sdf
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Declare initial_port and initial_option and start the node with them as
    string parameters.
    """
    return LaunchDescription([
        DeclareLaunchArgument(
            "initial_port", default_value="",
            description="Port to open at birth: '' (none), sim, usb, wifi"),
        DeclareLaunchArgument(
            "initial_option", default_value="",
            description="Option of that port (the world, for sim); '' = default"),
        Node(
            package="barc_link_manager", executable="link_manager",
            name="link_manager", output="screen",
            parameters=[{
                # As strings even when empty: an empty launch argument would
                # otherwise reach the node without a type.
                "initial_port": ParameterValue(
                    LaunchConfiguration("initial_port"), value_type=str),
                "initial_option": ParameterValue(
                    LaunchConfiguration("initial_option"), value_type=str),
            }],
        ),
    ])
