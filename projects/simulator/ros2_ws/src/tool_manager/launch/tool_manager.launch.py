"""Bring up tool_manager.

The library lives beside the routes, in the project's out-of-git external tree:
both are configuration of a particular arm rather than code. A starter file is
written on first run, so the node is usable before anyone has authored one.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_library():
    try:
        share = get_package_share_directory("tool_manager")
        ws = os.path.abspath(os.path.join(share, "..", "..", ".."))
        repo = os.path.abspath(os.path.join(ws, "..", "..", ".."))
        external = os.path.join(os.path.dirname(repo), "robotic_arm_external")
        if os.path.isdir(external):
            return os.path.join(external, "simulator", "tools.yaml")
    except Exception:
        pass
    return os.path.expanduser("~/tesis_robotic_arm/robotic_arm_external/simulator/tools.yaml")


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("library_file", default_value=_default_library(),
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
