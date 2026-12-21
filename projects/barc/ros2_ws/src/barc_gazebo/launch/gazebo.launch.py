# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Spawn the arm in Gazebo Harmonic with gz_ros2_control.

Brings up Gazebo (the world named by the `world` argument, arm_world.sdf by
default), robot_state_publisher (sim time), the arm entity with the fitted
tool, a /clock bridge, and the joint_state_broadcaster + arm_controller and
the tool's controllers (sim_arm.py: the spawn and the spawners, with the
reason for their long timeouts).
The robot_description is the simulation assembly (arm.gazebo.xacro), which
pulls the shared model from barc_description and adds the Gazebo layer.

The world is its own argument, not the tail of gz_args, so that whoever opens
the simulator port can pick one without having to rewrite the rest of the
Gazebo command line. Bare names are looked up in this package's worlds/ and in
~/.local/share/barc/worlds/, the operator's own worlds, outside git.

The simulated clock starts at `initial_sim_time` seconds (default 0, Gazebo's
own). sim_stack.sh passes the wall time of the moment it opens the port: every
Gazebo then stamps later than the one before it, so the tf buffers of the nodes
that outlive the port take the new session's transforms instead of discarding
them as older than what they already hold.
"""
import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

import sys

from barc_utils.base_correction import base_mappings, read_correction
from barc_utils.paths import data_path, gz_resource_dirs

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim_arm  # noqa: E402  (beside this file)


def generate_launch_description():
    sim_pkg = FindPackageShare("barc_gazebo")
    desc_pkg = FindPackageShare("barc_description")
    ros_gz_sim = FindPackageShare("ros_gz_sim")
    model = PathJoinSubstitution([sim_pkg, "urdf", "arm.gazebo.xacro"])

    start_rviz = LaunchConfiguration("gz_rviz")
    gz_args = LaunchConfiguration("gz_args")
    world = LaunchConfiguration("world")
    initial_sim_time = LaunchConfiguration("initial_sim_time")

    # The operator's own worlds live out of git, in the data folder, like the
    # routines and the tool library. Created here when missing, so the first
    # launch on a fresh clone leaves behind the folder where a world goes
    # instead of a path that points at nothing.
    # The same for models/, the objects those worlds include.
    for folder in ("worlds", "models"):
        os.makedirs(data_path(folder), exist_ok=True)

    # Gazebo resolves package:// (model://) mesh URIs via GZ_SIM_RESOURCE_PATH.
    # The meshes live in barc_description, so point it at that package's share parent.
    # The two models/ folders ride on the same variable, so a world includes
    # an object as model://NAME, and so do the two worlds/ folders, so `world`
    # can be a bare file name. This package's go first: the stock
    # arm_world.sdf is the one that answers to that name even if a copy sits
    # in the data folder. The list is barc_utils.paths.gz_resource_dirs, the
    # one link_manager finds a world's includes with.
    set_resource_path = SetEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH", os.pathsep.join(gz_resource_dirs()))

    # The arm's base as this installation measured it, the same args the Gazebo
    # body and move_group get (barc_utils.base_correction); none at zero.
    base = base_mappings(read_correction()[0])
    robot_description = {
        "robot_description": ParameterValue(
            Command(["xacro ", model] + [f" {k}:={v}" for k, v in base.items()]),
            value_type=str),
        "use_sim_time": True,
    }

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([ros_gz_sim, "launch", "gz_sim.launch.py"])),
        # The world goes last: gz sim takes its LAST positional argument as
        # the world, so a caller that also ends gz_args in a world name gets
        # this one instead, and with the default it is the same file.
        # --initial-sim-time is added here and not left to gz_args for the
        # same reason as the world: whoever opens the port sets the start of
        # the clock without rewriting, and so without copying, the rest of
        # the Gazebo command line.
        launch_arguments={"gz_args": [gz_args, " --initial-sim-time ",
                                      initial_sim_time, " ", world]}.items(),
    )
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher",
               output="screen", parameters=[robot_description])

    # The arm with the fitted tool, and its controllers (sim_arm.py, shared
    # with sim_respawn.launch.py, which spawns it again when the tool changes).
    arm = sim_arm.arm_actions()
    clock_bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", output="screen",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"])
    rviz = Node(package="rviz2", executable="rviz2", output="screen",
                condition=IfCondition(start_rviz),
                arguments=["-d", PathJoinSubstitution([desc_pkg, "rviz", "arm.rviz"])],
                parameters=[{"use_sim_time": True}])

    return LaunchDescription([
        set_resource_path,
        # Named gz_rviz, not rviz: an included launch file inherits the parent's
        # launch configurations, and sim_moveit.launch.py has its own "rviz".
        DeclareLaunchArgument("gz_rviz", default_value="false", description="Also open RViz"),
        # Our own world (barc_gazebo/worlds/arm_world.sdf), not the stock
        # empty.sdf: its lighting is controlled, so model colours keep their
        # saturation and the look does not depend on the installed Gazebo.
        # GZ_SIM_RESOURCE_PATH above already covers this package's share dir
        # and the data folder's worlds.
        DeclareLaunchArgument("world", default_value="arm_world.sdf",
                              description="World file: a bare name from barc_gazebo/worlds or "
                                          "~/.local/share/barc/worlds, or a path"),
        DeclareLaunchArgument("gz_args", default_value=[
                                  "-r -v4 --gui-config ",
                                  PathJoinSubstitution([sim_pkg, "config", "gui.config"])],
                              description="Gazebo args without the world; use '-s -r -v1' "
                                          "for headless"),
        DeclareLaunchArgument("initial_sim_time", default_value="0",
                              description="Simulated time the clock starts at, s; "
                                          "sim_stack.sh passes the wall time, so each Gazebo "
                                          "stamps later than the last and no buffer that "
                                          "outlives the port sees time go backwards"),
        gazebo, rsp, clock_bridge, *arm,
        rviz,
    ])
