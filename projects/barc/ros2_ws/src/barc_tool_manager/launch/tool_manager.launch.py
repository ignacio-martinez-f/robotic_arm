"""Bring up tool_manager.

The library lives beside the routes, in the project's out-of-git external tree:
both are configuration of a particular arm rather than code. Where that tree is
is barc_utils.paths' business, the same answer route_manager gets. A starter
file is written on first run, so the node is usable before anyone has authored
one.

The clock is an argument, false by default. This node lives in the executor's
clock: simulated time when the simulator port is open, wall time otherwise.
With use_sim_time and nobody publishing /clock its timers never fire, so the
safe default is the wall clock and the caller that knows /clock exists (the
launcher with the simulator up, restart_clock_nodes.sh sim) asks for true.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from barc_utils.paths import external_path


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("library_file",
                              default_value=external_path("barc", "tools.yaml"),
                              description="YAML describing the available tools"),
        DeclareLaunchArgument("fitted_tool", default_value="",
                              description="Tool fitted at startup; empty for none"),
        DeclareLaunchArgument("use_sim_time", default_value="false",
                              description="true only while something publishes /clock"),
        Node(
            package="barc_tool_manager",
            executable="tool_manager",
            name="tool_manager",
            output="screen",
            parameters=[{
                "library_file": LaunchConfiguration("library_file"),
                "fitted_tool": LaunchConfiguration("fitted_tool"),
                "flange_frame": "end_efector",
                "tcp_frame": "tcp",
                "use_sim_time": LaunchConfiguration("use_sim_time"),
            }],
        ),
    ])
