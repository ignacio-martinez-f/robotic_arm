"""Bring up tool_manager.

The library lives beside the routes, in the project's out-of-git external tree:
both are configuration of a particular arm rather than code. Where that tree is
is sim_common.rutas' business, the same answer route_manager gets. A starter
file is written on first run, so the node is usable before anyone has authored
one.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from sim_common.rutas import external_path


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("library_file",
                              default_value=external_path("simulator", "tools.yaml"),
                              description="YAML describing the available tools"),
        DeclareLaunchArgument("fitted_tool", default_value="",
                              description="Tool fitted at startup; empty for none"),
        Node(
            package="tool_manager",
            executable="tool_manager",
            name="tool_manager",
            output="screen",
            parameters=[{
                "library_file": LaunchConfiguration("library_file"),
                "fitted_tool": LaunchConfiguration("fitted_tool"),
                "flange_frame": "end_efector",
                "tcp_frame": "tcp",
                "use_sim_time": True,
            }],
        ),
    ])
