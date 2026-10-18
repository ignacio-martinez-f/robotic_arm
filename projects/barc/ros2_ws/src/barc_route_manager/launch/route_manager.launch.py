"""Bring up route_manager.

The library lives in the project's out-of-git external tree: taught routes are
runtime data, not code, so they sit beside the repo rather than inside it. Where
that tree is is barc_utils.paths' business -- it is the same answer tool_manager
and the pad need, and one derivation kept in one place is the only version of it
that cannot drift. library_path overrides it for a job kept somewhere else.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from barc_utils.paths import external_path


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "library_path", default_value=external_path("barc", "routes"),
            description="Folder holding the route YAML files"),
        Node(
            package="barc_route_manager",
            executable="route_manager",
            name="route_manager",
            output="screen",
            # No use_sim_time here, on purpose: a node that does not deal with
            # the simulator directly has no reason to share its clock. This one
            # only stamps EventLog and RouteCatalogue, and the points it stores
            # are positions with no time on them at all. Listening to /clock is
            # not free: measured at rest, arm standing still, this node on
            # simulated time burns about half a core on nothing else.
            parameters=[{
                "library_path": LaunchConfiguration("library_path"),
            }],
        ),
    ])
