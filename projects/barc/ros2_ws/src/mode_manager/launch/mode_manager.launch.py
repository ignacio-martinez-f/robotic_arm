"""Bring up mode_manager on its own.

Modes: IDLE, JOG, MOVE, AUTO, plus ESTOP and ALARM, which are not requested
through set_mode but through their own services.

Useful before the rest of the application exists: with no motion_controller and
no system_watchdog publishing, the node keeps its configured defaults and still
serves modes, so the authority logic can be exercised in isolation.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "require_link", default_value="false",
            description="Refuse motion modes until /link_ok is true. "
                        "Off by default so the node is usable before "
                        "system_watchdog exists."),
        Node(
            package="mode_manager",
            executable="mode_manager",
            name="mode_manager",
            output="screen",
            parameters=[{
                "require_link_for_motion": LaunchConfiguration("require_link"),
                "default_frame": "base_link",
                "available_frames": ["base_link", "end_efector"],
            }],
        ),
    ])
