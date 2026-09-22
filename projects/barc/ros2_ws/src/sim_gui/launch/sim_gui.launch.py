"""The operator interface.

Launched apart from the application layer on purpose: it is a peripheral, and
the system has to run without it. Closing this window stops nothing.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    restart = LaunchConfiguration("restart_command")
    idioma = LaunchConfiguration("language")
    despliegue = LaunchConfiguration("deployment")
    parar = LaunchConfiguration("stop_command")
    parar_gui = LaunchConfiguration("stop_gui_command")

    return LaunchDescription([
        # Lo que ejecuta el boton "reiniciar la capa" que ofrecen las alarmas de
        # nodo. Vacio por defecto: una instalacion que no ha dicho como se
        # reinicia a si misma no debe ser adivinada, y el boton no aparece.
        DeclareLaunchArgument("restart_command", default_value="",
                              description="orden para reiniciar la capa"),
        # Con cual de los dos idiomas ABRE la interfaz. Se cambia luego en
        # caliente desde el menu, asi que esto no la ata a nada.
        DeclareLaunchArgument("language", default_value="es",
                              description="idioma de la interfaz: es o en"),
        # Contra el simulador el programa se llama BARC Sim; contra el brazo
        # real, BARC. Lo dice quien lanza, no el codigo.
        DeclareLaunchArgument("deployment", default_value="sim",
                              description="sim, o vacio para el brazo real"),
        # Como se apaga esta instalacion. Vacios: la ventana entonces se cierra
        # sola y no ofrece apagar nada, por lo mismo que con restart_command.
        DeclareLaunchArgument("stop_command", default_value="",
                              description="orden para bajar el sistema entero"),
        DeclareLaunchArgument("stop_gui_command", default_value="",
                              description="orden para cerrar solo la interfaz"),
        Node(
            package="sim_gui", executable="sim_gui", name="sim_gui",
            parameters=[{"restart_command": restart, "language": idioma,
                         "deployment": despliegue, "stop_command": parar,
                         "stop_gui_command": parar_gui}],
        ),
    ])
