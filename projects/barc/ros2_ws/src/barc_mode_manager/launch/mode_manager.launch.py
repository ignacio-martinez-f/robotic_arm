# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Bring up mode_manager on its own.

The states it reports: IDLE and TEACH, the two a caller may ask for through
set_mode; JOG, MOVE and AUTO, which follow from the work motion_controller
reports; ESTOP and ALARM, entered through ~/estop and ~/raise_alarm; and
NO_PORT and DISCONNECTED, derived from /link_state.

Useful to exercise the authority logic in isolation: with no motion_controller
and no system_watchdog publishing, the node keeps its configured defaults and
still serves every request. With no link_manager it stays in NO_PORT, and a
/link_state published by hand moves it on.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Declare `require_link` and start the mode_manager node with it."""
    return LaunchDescription([
        DeclareLaunchArgument(
            "require_link", default_value="false",
            description="Refuse motion until /link_ok is true. "
                        "Off by default so the node works alone, "
                        "without system_watchdog publishing /link_ok."),
        Node(
            package="barc_mode_manager",
            executable="mode_manager",
            name="mode_manager",
            output="screen",
            parameters=[{
                "require_link_for_motion": LaunchConfiguration("require_link"),
                # The frame jog and cartesian goals start in, and the frames an
                # operator may pick: the node's own defaults, stated here.
                "default_frame": "base_link",
                "available_frames": ["base_link", "tcp"],
            }],
        ),
    ])
