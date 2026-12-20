# SPDX-FileCopyrightText: 2026 Ignacio Martínez & Sebastián Weith
# SPDX-License-Identifier: PolyForm-Noncommercial-1.0.0

"""The translator of the system's messages.

It goes with the interfaces, not with the control: if it is not there,
interfaces show the English original and the arm works the same. That is why
it is launched on its own and why its absence alarms nothing.

El traductor de los mensajes del sistema.

Va con las interfaces, no con el control: si no esta, las interfaces muestran
el ingles original y el brazo funciona igual. Por eso se lanza aparte y por eso
su ausencia no alarma nada.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    report_unknown = LaunchConfiguration("report_unknown")

    return LaunchDescription([
        # One line in the log per text that arrives and is not in the catalog:
        # the list of what is left to translate, out of using the system.
        #
        # Una linea en el log por cada texto que llega y no esta en el
        # catalogo: la lista de lo que falta por traducir, sacada de usar el
        # sistema.
        DeclareLaunchArgument("report_unknown", default_value="true",
                              description="log each text that is not recognised"),
        Node(
            package="barc_translator", executable="barc_translator",
            name="barc_translator",
            parameters=[{"report_unknown": report_unknown}],
        ),
    ])
