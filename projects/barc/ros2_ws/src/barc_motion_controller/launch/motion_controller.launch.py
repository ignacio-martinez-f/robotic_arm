# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""Bring up motion_controller.

It needs move_group, the joint trajectory controller and /joint_states, so in
practice this runs after sim_moveit.launch.py. mode_manager should be up too:
without a SystemState the node refuses every request, since no authority means
no motion rather than free motion.

The clock is an argument, false by default. This node lives in the executor's
clock: simulated time when the simulator port is open, wall time otherwise.
With use_sim_time and nobody publishing /clock its timers never fire, so the
safe default is the wall clock and the caller that knows /clock exists asks
for true.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false",
                              description="true only while something publishes /clock"),
        Node(
            package="barc_motion_controller",
            executable="motion_controller",
            name="motion_controller",
            output="screen",
            parameters=[{
                "group_name": "arm",
                "base_frame": "base_link",
                "tip_frame": "tcp",
                "use_sim_time": LaunchConfiguration("use_sim_time"),
            }],
        ),
    ])
