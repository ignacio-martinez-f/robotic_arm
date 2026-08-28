"""input_router, and the joy_node that feeds it.

They launch together because one without the other is useless, and because the
package to use for the pad is not obvious: `joy`, never `joy_linux`. joy_linux
does not reconnect over Bluetooth, so the pendant dies silently the first time
it goes to sleep.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    joy = LaunchConfiguration("joy")
    profiles = LaunchConfiguration("profiles_file")
    teach_route = LaunchConfiguration("teach_route")

    return LaunchDescription([
        DeclareLaunchArgument("joy", default_value="true",
                              description="lanzar tambien joy_node"),
        DeclareLaunchArgument("profiles_file", default_value="",
                              description="perfiles del mando; vacio = arbol externo"),
        DeclareLaunchArgument("teach_route", default_value="ensenada",
                              description="ruta en la que el mando guarda puntos"),

        Node(
            package="joy", executable="joy_node", name="joy_node",
            condition=IfCondition(joy),
            # A pad reports at its own rate; this only bounds how often an
            # unchanged state is republished.
            parameters=[{"autorepeat_rate": 20.0, "deadzone": 0.05}],
        ),
        Node(
            package="input_router", executable="input_router", name="input_router",
            parameters=[{
                "profiles_file": profiles,
                "teach_route": teach_route,
            }],
        ),
    ])
