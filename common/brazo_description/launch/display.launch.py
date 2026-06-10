import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import Shutdown

def generate_launch_description():
    """Lanza la visualizacion del brazo en RViz2 con sliders por articulacion.

    joint_state_publisher_gui -> genera un slider por cada joint movil del URDF
    robot_state_publisher     -> publica las transformadas (TF) a partir del URDF
    rviz2                     -> visualizacion 3D
    """
    package_name = 'brazo_description'

    urdf_file = os.path.join(
        get_package_share_directory(package_name), 'urdf', 'brazo.urdf')
    rviz_config_file = os.path.join(
        get_package_share_directory(package_name), 'rviz', 'brazo.rviz')

    with open(urdf_file, 'r') as infp:
        robot_description_config = infp.read()

    # Publica las TF del modelo a partir de robot_description
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description_config}]
    )

    # Sliders automaticos por cada articulacion (para validar movimiento)
    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui'
    )

    # RViz2: al cerrarlo se apaga todo el launch
    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        on_exit=Shutdown()
    )

    return LaunchDescription([
        robot_state_publisher,
        joint_state_publisher_gui,
        rviz2
    ])
