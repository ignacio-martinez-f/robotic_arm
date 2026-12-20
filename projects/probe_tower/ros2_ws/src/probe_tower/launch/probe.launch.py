# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The probe tower's node with config/probe.yaml; the common choices as
arguments:

  ros2 launch probe_tower probe.launch.py port:=/dev/serial/by-id/usb-...
  ros2 launch probe_tower probe.launch.py mode:=simulated position:=I
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory("probe_tower"), "config", "probe.yaml")
    args = {
        "mode": "serial",
        "port": "",
        "position": "C",
        "active_level": "high",
    }
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in args.items()] + [
            Node(
                package="probe_tower",
                executable="probe_node",
                name="probe",
                output="screen",
                parameters=[params, {k: LaunchConfiguration(k) for k in args}],
            ),
        ])
