# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Bring up tool_manager.

The library is a folder of sheets, one YAML file per tool, in the data folder
beside the routines: both are this machine's, not code. Where that folder is is
barc_utils.paths' business, the same answer routine_manager gets. A missing
library is made from the examples in projects/barc/config/tools/ the first
time, or from a tools.yaml found beside it (the single-file format).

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

from barc_utils.paths import data_path


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("library_dir",
                              default_value=data_path("tools"),
                              description="Folder of tool sheets, one YAML per tool"),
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
                "library_dir": LaunchConfiguration("library_dir"),
                "fitted_tool": LaunchConfiguration("fitted_tool"),
                "flange_frame": "end_efector",
                "tcp_frame": "tcp",
                "use_sim_time": LaunchConfiguration("use_sim_time"),
            }],
        ),
    ])
