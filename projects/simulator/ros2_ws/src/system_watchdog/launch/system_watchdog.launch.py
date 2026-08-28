"""system_watchdog.

Launched LAST on purpose: it judges whether the other nodes are alive, and
starting it first would mean judging a system that has not finished coming up.
The startup grace covers the rest.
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
                              description="segundos antes de empezar a juzgar"),
        DeclareLaunchArgument("simulated_estop_button", default_value="true",
                              description="false solo con un puente real al firmware"),
        Node(
            package="system_watchdog", executable="system_watchdog",
            name="system_watchdog",
            parameters=[{
                "startup_grace": grace,
                "simulated_estop_button": button,
            }],
        ),
    ])
