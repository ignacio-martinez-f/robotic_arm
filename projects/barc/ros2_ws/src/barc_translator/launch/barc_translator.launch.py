"""El traductor de los mensajes del sistema.

Va con la interfaz, no con el control: si no esta, las interfaces enseñan el
texto original y el brazo funciona igual. Por eso se lanza aparte y por eso su
ausencia no es una alarma de nada.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    avisar = LaunchConfiguration("report_unknown")

    return LaunchDescription([
        # Deja en el log una linea por cada mensaje que llega y no esta en el
        # catalogo. Es la lista de lo que falta por traducir, y sale sola de
        # usar el sistema en vez de leer los siete nodos.
        DeclareLaunchArgument("report_unknown", default_value="true",
                              description="avisar de lo que no se reconoce"),
        Node(
            package="barc_translator", executable="barc_translator",
            name="barc_translator",
            parameters=[{"report_unknown": avisar}],
        ),
    ])
