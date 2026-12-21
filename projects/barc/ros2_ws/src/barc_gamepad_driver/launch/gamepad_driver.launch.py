# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The gamepad, and the joy_node that feeds it.

They launch together because one without the other is useless, and because the
package to use is not obvious: `joy`, never `joy_linux`. joy_linux does not
reconnect over Bluetooth, so the pad dies silently the first time it sleeps.

Nothing else depends on this launching. The system runs without a pad, and
system_watchdog has gamepad_driver in its ON-DEMAND list for that reason: it
is switched on and off while the rest runs (projects/barc/scripts/gamepad.sh).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    joy = LaunchConfiguration("joy")
    profiles = LaunchConfiguration("profiles_file")
    state = LaunchConfiguration("state_file")

    return LaunchDescription([
        DeclareLaunchArgument("joy", default_value="true",
                              description="also launch joy_node"),
        DeclareLaunchArgument("profiles_file", default_value="",
                              description="pad profiles file; empty: "
                                          "BARC_CONTROLLER_PROFILES, then the data folder"),
        DeclareLaunchArgument("state_file", default_value="",
                              description="where the speed and the jog space are "
                                          "kept between starts; empty: not kept"),
        Node(
            package="joy", executable="joy_node", name="joy_node",
            condition=IfCondition(joy),
            # autorepeat_rate [Hz]: joy repeats its last message at this rate while
            # the pad is there, so the driver reads a silence of a second as a
            # pad that went away. deadzone: joy_node's own, as a fraction of full
            # travel and small; the driver applies its own on top.
            parameters=[{"autorepeat_rate": 20.0, "deadzone": 0.05}],
        ),
        Node(
            package="barc_gamepad_driver", executable="gamepad_driver",
            name="gamepad_driver",
            parameters=[{"profiles_file": profiles, "state_file": state}],
        ),
    ])
