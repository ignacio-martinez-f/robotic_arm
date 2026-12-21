# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Bring up routine_manager.

The library lives in the project's out-of-git data folder: taught routines are
the operator's data, not code, so they sit there rather than in the repo. Where
that tree is is barc_utils.paths' business -- it is the same answer tool_manager
and the pad need, and one derivation kept in one place is the only version of it
that cannot drift. library_path overrides it for a job kept somewhere else.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from barc_utils.paths import data_path


def generate_launch_description():
    """One node, with the library folder as a launch argument."""
    return LaunchDescription([
        DeclareLaunchArgument(
            "library_path", default_value=data_path("routines"),
            description="Folder holding the routine YAML files"),
        Node(
            package="barc_routine_manager",
            executable="routine_manager",
            name="routine_manager",
            output="screen",
            # No use_sim_time here, on purpose: a node that does not deal with
            # the simulator directly has no reason to share its clock. This one
            # only stamps EventLog and RoutineCatalogue, and the points it stores
            # are positions with no time on them at all. Listening to /clock is
            # not free: measured at rest, arm standing still, this node on
            # simulated time burns about half a core on nothing else.
            parameters=[{
                "library_path": LaunchConfiguration("library_path"),
            }],
        ),
    ])
