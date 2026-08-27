"""Bring up route_manager.

The library lives in the project's out-of-git external tree: taught routes are
runtime data, not code, so they sit beside the repo rather than inside it. The
path is derived from this file's own location so it survives the repo being
moved, and library_path overrides it for a job kept somewhere else.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_library():
    """<umbrella>/robotic_arm_external/simulator/routes

    Walk up from this package's share directory to the repo, then across to its
    external sibling, the same layout scripts/bootstrap.sh creates."""
    try:
        share = get_package_share_directory("route_manager")
        # .../projects/simulator/ros2_ws/install/route_manager/share/route_manager
        ws = os.path.abspath(os.path.join(share, "..", "..", ".."))
        repo = os.path.abspath(os.path.join(ws, "..", "..", ".."))
        external = os.path.join(os.path.dirname(repo), "robotic_arm_external")
        if os.path.isdir(external):
            return os.path.join(external, "simulator", "routes")
    except Exception:
        pass
    return os.path.expanduser("~/tesis_robotic_arm/robotic_arm_external/simulator/routes")


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "library_path", default_value=_default_library(),
            description="Folder holding the route YAML files"),
        Node(
            package="route_manager",
            executable="route_manager",
            name="route_manager",
            output="screen",
            parameters=[{
                "library_path": LaunchConfiguration("library_path"),
                "use_sim_time": True,
            }],
        ),
    ])
