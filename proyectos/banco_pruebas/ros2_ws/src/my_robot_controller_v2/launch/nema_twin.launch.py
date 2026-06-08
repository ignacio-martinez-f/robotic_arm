import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess, TimerAction, Shutdown, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


# ── Geometría del display Xephyr ──────────────────────────────────────────────
XEPHYR_DISPLAY = ':10'
XEPHYR_W       = 1920
XEPHYR_H       = 1080
GUI_W          = 420


def generate_launch_description():
    package_name = 'my_robot_controller_v2'

    # ── Argumento: transporte micro-ROS activo (lo setea lanzar_nema_v2.sh) ──
    # Se propaga al system_watchdog como parámetro para que sepa qué modo
    # pasarle a ~/ros2_scripts/reset_p4.sh cuando dispare el reset (boot
    # inicial y auto-recovery por link DOWN).
    transport_arg = DeclareLaunchArgument(
        'transport',
        default_value='usb',
        choices=['usb', 'wifi'],
        description='Transporte micro-ROS activo. Determina cómo el watchdog '
                    'resetea el firmware (DTR/RTS USB o UDP magic WiFi).')
    transport = LaunchConfiguration('transport')

    urdf_file = os.path.join(
        get_package_share_directory(package_name), 'urdf', 'nema.urdf'
    )
    rviz_file = os.path.join(
        get_package_share_directory(package_name), 'rviz', 'nema.rviz'
    )
    with open(urdf_file, 'r') as f:
        robot_description = f.read()

    gui_ratio = GUI_W / XEPHYR_W

    # QT_QPA_PLATFORM=xcb fuerza el backend X11 aunque el escritorio host use
    # Wayland (Ubuntu 24.04+). Sin esto Qt ignora DISPLAY=:10 y no aparece en Xephyr.
    xephyr_env = {
        'DISPLAY':         XEPHYR_DISPLAY,
        'QT_QPA_PLATFORM': 'xcb',
    }

    # ── 1. Display anidado Xephyr ─────────────────────────────────────────────
    xephyr = ExecuteProcess(
        cmd=['Xephyr', XEPHYR_DISPLAY,
             '-screen', f'{XEPHYR_W}x{XEPHYR_H}',
             '-no-host-grab', '-resizeable',
             '-title', 'Nema Digital Twin'],
        output='log'
    )

    # ── 2. Mando ──────────────────────────────────────────────────────────────
    # autorepeat_rate=20: publica cada 50ms aunque el stick no se mueva.
    # Necesario para que el check de frescura (JOY_STALE_S) en nema_gui_node
    # distinga "stick quieto sostenido" de "Bluetooth congelado".
    joy_node = Node(
        package='joy', executable='joy_node',
        name='joy_node', output='log',
        parameters=[{'autorepeat_rate': 20.0}]
    )

    # ── 3. Robot State Publisher ──────────────────────────────────────────────
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='log'
    )

    # ── 4. Panel de control (nema_gui) ────────────────────────────────────────
    nema_gui = Node(
        package=package_name, executable='nema_gui',
        name='nema_gui', output='screen',
        additional_env={
            **xephyr_env,
            'NEMA_GUI_X': '0',
            'NEMA_GUI_Y': '0',
            'NEMA_GUI_W': str(GUI_W),
            'NEMA_GUI_H': str(XEPHYR_H),
        },
        on_exit=Shutdown()
    )


    # ── 4a. System config (single source of truth) ───────────────────────────
    # Backend que sirve configs del sistema (joints, tools, system_tuning,
    # feature_flags) desde ~/.nema_v2/config.yaml. Servicios /system_config/get,
    # set, list, save y topic latched /system_config/changes para hot-reload.
    # Arranca PRIMERO porque motion_controller lo consulta al boot.
    system_config = Node(
        package=package_name, executable='system_config',
        name='system_config', output='log',
    )

    # ── 4b. Motion controller (cerebro) ───────────────────────────────────────
    # Nodo que centraliza state machine (ESTOP latch, PLAY pause, mutex vel/pos),
    # sirve los services (/ui/intent/safety, pos_abs, pos_incr) y publica el
    # estado consolidado en /controller_state. Sin él, la GUI no puede operar.
    # Cliente del config_server: lee tunables y limites al boot (timeout 2s,
    # cae a defaults si config_server no responde).
    motion_controller = Node(
        package=package_name, executable='motion_controller',
        name='motion_controller', output='log',
    )


    # ── 4c. Input router (joystick → intents) ────────────────────────────────
    # Adaptador hardware/semantica. Subscribe /joy y emite intents al controller
    # (mismos topics/services/action que la GUI usa para el slider y botones).
    # Sin este nodo el mando no controla el motor; con la GUI sola el motor
    # solo se opera via slider/botones de pantalla.
    input_router = Node(
        package=package_name, executable='input_router',
        name='input_router', output='log',
    )

    # ── 4d. System watchdog (supervisión + recovery) ─────────────────────────
    # Sync inicial, medición de convergencia, link ping, STATUS pipeline, y
    # auto-recovery de link DOWN >5s vía ~/ros2_scripts/reset_p4.sh.
    # El parámetro 'transport' indica qué modo del script invocar.
    system_watchdog = Node(
        package=package_name, executable='system_watchdog',
        name='system_watchdog', output='log',
        parameters=[{'transport': transport}],
    )

    # ── 5. Visualizador 3D (RViz2) ────────────────────────────────────────────
    # La posición inicial viene del config nema.rviz (X: 380, Width: 1540).
    # on_exit=Shutdown desactivado intencionalmente: si rviz2 falla cargando
    # el plugin xcb sobre Xephyr (problema observado intermitentemente), el
    # resto del sistema sigue operativo con la GUI 2D solamente.
    rviz2 = Node(
        package='rviz2', executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_file],
        additional_env=xephyr_env,
        output='log',
    )

    # ── 6. Gestor de layout (xephyr_resize) ───────────────────────────────────
    # Mantiene el ratio GUI/RViz al redimensionar Xephyr y hace snap-back
    # si alguien intenta mover las ventanas. Se lanza 5s después de la UI
    # para dar tiempo a que GUI y RViz abran y registren sus títulos en X11.
    xephyr_resize = Node(
        package=package_name, executable='xephyr_resize',
        name='xephyr_resize',
        additional_env={
            **xephyr_env,
            'NEMA_GUI_RATIO': f'{gui_ratio:.4f}',
        },
        output='screen'
    )

    delayed_ui     = TimerAction(period=0.5, actions=[nema_gui, rviz2])
    delayed_resize = TimerAction(period=1.5, actions=[xephyr_resize])

    return LaunchDescription([
        transport_arg,        # Argumento configurable, lo setea el launcher
        xephyr,
        joy_node,
        robot_state_publisher,
        system_config,        # Primero: backend de configs
        motion_controller,    # Luego clientes
        input_router,
        system_watchdog,
        delayed_ui,
        delayed_resize,
    ])
