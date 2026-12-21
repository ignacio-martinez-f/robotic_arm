# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Bring up input_router on its own.

This is not how the system normally starts: launch_barc.sh runs the node
with `ros2 run`, and anyone who wants the whole thing goes through there. This
file is for the router alone -- trying a change to it against a system that is
already up, or putting it back after stop.sh took it down -- without having to
remember its parameters by hand.

The pad is NOT launched here. It has its own node and its own launch file,
gamepad_driver.launch.py, and that is also where the joy_node comes from. If
this file started one too, launching both would leave TWO joy_node publishing
on /joy, which fails without an error: just duplicated messages and a pad that
looks like it is sticking.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """The launch description: input_router alone, with its teach_routine argument."""
    teach_routine = LaunchConfiguration("teach_routine")

    return LaunchDescription([
        DeclareLaunchArgument("teach_routine", default_value="taught",
                              description="routine the pad teaches points into"),

        Node(
            package="barc_input_router", executable="input_router", name="input_router",
            parameters=[{
                "teach_routine": teach_routine,
            }],
        ),
    ])
