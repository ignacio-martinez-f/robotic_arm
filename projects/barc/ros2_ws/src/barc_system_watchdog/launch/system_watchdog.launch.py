# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""system_watchdog.

Exposes startup_grace: during that margin the node publishes /link_ok but
judges no node, so it can be launched before the rest without alarming on a
system that is only half up.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    grace = LaunchConfiguration("startup_grace")
    button = LaunchConfiguration("simulated_estop_button")

    return LaunchDescription([
        DeclareLaunchArgument("startup_grace", default_value="20.0",
                              description="seconds before judging starts"),
        DeclareLaunchArgument("simulated_estop_button", default_value="true",
                              description="whether the button can be "
                                          "simulated at all; never over USB "
                                          "or WiFi, whatever this says"),
        Node(
            package="barc_system_watchdog", executable="system_watchdog",
            name="system_watchdog",
            parameters=[{
                "startup_grace": grace,
                "simulated_estop_button": button,
            }],
        ),
    ])
